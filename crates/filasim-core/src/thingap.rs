// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 Stefan Hermann (CNC Kitchen) <stefan@cnckitchen.com>

//! **Thin-gap scan** (DESIGN §28.6): where the analysis grid has fewer than
//! three cells across a gap in the part. Such a gap is not resolved by the
//! global voxel model. At most placements its two walls are joined by
//! partially filled cells (bridged), and even where the grid happens to
//! leave it open, the model around it is too coarse to drive a refine box
//! (stressbench §15: the U-notch reads down to −49 % bridged, −7.9 % open).
//! Bridging between separate BODIES is wanted (that is how an assembly
//! analyzes as one part), so the scan flags gaps inside a body and only
//! reports gaps between bodies. Display-only: nothing that solves reads it.
//!
//! The scan: the surface is sampled at ≤ h spacing. From every sample a
//! segment of 3h is cast both ways along the triangle normal. A first hit at
//! distance w is a gap site when the segment's midpoint is outside the solid
//! (generalized winding number < ½) and the hit wall faces the ray within 60°.
//! Casting both ways with the winding test makes it independent of facet
//! orientation.

use crate::bvh::WindingBvh;
use crate::mesh::TriMesh;
use crate::voxel::VoxelGrid;
use std::collections::HashMap;

/// A gap is NARROW below this many analysis cells across (dec. 15).
pub const GAP_CELLS: f64 = 3.0;
/// The hit wall must face the ray: |n_hit · d| ≥ this (walls within 60°).
pub const FACING_MIN: f64 = 0.5;
/// Flagged when the in-body sites carry at least this many h² of wall area.
pub const FLAG_AREA_CELLS: f64 = 1.0;

/// One sample whose normal segment crosses a narrow gap.
#[derive(Clone, Copy, Debug)]
pub struct GapSite {
    /// Midpoint of the open segment (in the gap).
    pub mid: [f64; 3],
    /// Unit direction of the segment (wall to wall); the walls sit at
    /// `mid ∓ dir · width / 2`.
    pub dir: [f64; 3],
    /// Wall-to-wall distance along the sample's normal (mm).
    pub width: f64,
    /// Wall area the sample stands for (mm²).
    pub area: f64,
    /// Both walls on the same shell: a notch, slot or hole in one body.
    pub in_body: bool,
    /// Every analysis-grid cell along the open segment is solid.
    pub bridged: bool,
}

/// All gap sites of one mesh against one analysis grid.
#[derive(Clone, Debug)]
pub struct GapScan {
    /// Analysis cell size the scan was made for.
    pub h: f64,
    pub sites: Vec<GapSite>,
}

/// What a region's sites add up to.
#[derive(Clone, Copy, Debug, Default)]
pub struct GapSummary {
    /// Wall area of narrow gaps inside one body (mm²).
    pub in_body_area: f64,
    /// … of which the grid bridges (mm²).
    pub in_body_bridged_area: f64,
    /// The narrowest in-body gap that carries at least h² of wall: (width,
    /// a midpoint at that width). Sorting by width and accumulating area until
    /// h² keeps one stray sample (a sliver, a sharp apex) from naming it.
    pub narrowest: Option<(f64, [f64; 3])>,
    /// Wall area of narrow gaps between bodies (mm²).
    pub between_area: f64,
    /// … of which the grid bridges, i.e. bonds the bodies (mm²).
    pub between_bridged_area: f64,
}

impl GapSummary {
    /// The flag (dec. 18 / 19).
    pub fn flagged(&self, h: f64) -> bool {
        self.in_body_area >= FLAG_AREA_CELLS * h * h
    }
    /// Cells across the narrowest flagged gap.
    pub fn cells_across(&self, h: f64) -> Option<f64> {
        self.narrowest.map(|(w, _)| w / h)
    }
    /// A voxel size that resolves the narrowest flagged gap (w / 3).
    pub fn resolving_h(&self) -> Option<f64> {
        self.narrowest.map(|(w, _)| w / GAP_CELLS)
    }
    /// Most of the flagged wall is bridged in this grid.
    pub fn mostly_bridged(&self) -> bool {
        self.in_body_area > 0.0 && self.in_body_bridged_area >= 0.5 * self.in_body_area
    }
}

impl GapScan {
    /// Summary over every site.
    pub fn summary(&self) -> GapSummary {
        summarize(self.h, self.sites.iter())
    }
    /// Summary over the sites whose midpoint lies in the box `lo … hi`.
    pub fn summary_in(&self, lo: [f64; 3], hi: [f64; 3]) -> GapSummary {
        summarize(self.h, self.sites.iter().filter(|s| (0..3).all(|d| s.mid[d] >= lo[d] && s.mid[d] <= hi[d])))
    }
}

fn summarize<'a>(h: f64, sites: impl Iterator<Item = &'a GapSite>) -> GapSummary {
    let mut out = GapSummary::default();
    let mut inb: Vec<&GapSite> = Vec::new();
    for s in sites {
        if s.in_body {
            out.in_body_area += s.area;
            if s.bridged {
                out.in_body_bridged_area += s.area;
            }
            inb.push(s);
        } else {
            out.between_area += s.area;
            if s.bridged {
                out.between_bridged_area += s.area;
            }
        }
    }
    inb.sort_by(|a, b| a.width.total_cmp(&b.width));
    let need = FLAG_AREA_CELLS * h * h;
    let mut acc = 0.0;
    for s in inb {
        acc += s.area;
        if acc >= need {
            out.narrowest = Some((s.width, s.mid));
            break;
        }
    }
    out
}

/// The analysis cells that make the in-body gaps unresolved — what the app
/// paints red: every SOLID cell met by an in-body site's segment, walls
/// included (sampled every h/4). On a bridged gap these are the cells that
/// fill it; on an open one, the partial wall cells either side. Sorted cell
/// indices, at most `cap`.
pub fn critical_cells(scan: &GapScan, grid: &VoxelGrid, cap: usize) -> Vec<usize> {
    let mut set = std::collections::BTreeSet::new();
    'sites: for s in scan.sites.iter().filter(|s| s.in_body) {
        let k = ((s.width / (0.25 * grid.h)).ceil() as usize).max(1);
        for i in 0..=k {
            let t = s.width * (i as f64 / k as f64 - 0.5);
            let p = [s.mid[0] + t * s.dir[0], s.mid[1] + t * s.dir[1], s.mid[2] + t * s.dir[2]];
            let c: [f64; 3] = std::array::from_fn(|d| ((p[d] - grid.origin[d]) / grid.h).floor());
            if c.iter().any(|&v| v < 0.0) {
                continue;
            }
            let (x, y, z) = (c[0] as usize, c[1] as usize, c[2] as usize);
            if x >= grid.nx || y >= grid.ny || z >= grid.nz {
                continue;
            }
            let ci = grid.cell_index(x, y, z);
            if grid.scale[ci] > 0.0 {
                set.insert(ci);
                if set.len() >= cap {
                    break 'sites;
                }
            }
        }
    }
    set.into_iter().collect()
}

/// Shell id per triangle: connected components over vertices welded at
/// 1e-6 of the bounding diagonal (any shared vertex joins, as
/// `segment::body_count`). Degenerate triangles keep their own corners' id.
pub fn shell_of_tri(mesh: &TriMesh) -> Vec<u32> {
    let Some((lo, hi)) = mesh.bounds() else { return Vec::new() };
    let diag = ((hi[0] - lo[0]).powi(2) + (hi[1] - lo[1]).powi(2) + (hi[2] - lo[2]).powi(2)).sqrt();
    let q = (diag * 1e-6).max(1e-9);
    let mut ids: HashMap<(i64, i64, i64), u32> = HashMap::new();
    let mut corner: Vec<[u32; 3]> = Vec::with_capacity(mesh.tris.len());
    for t in &mesh.tris {
        let mut c = [0u32; 3];
        for v in 0..3 {
            let key = ((t[3 * v] as f64 / q).round() as i64, (t[3 * v + 1] as f64 / q).round() as i64, (t[3 * v + 2] as f64 / q).round() as i64);
            let n = ids.len() as u32;
            c[v] = *ids.entry(key).or_insert(n);
        }
        corner.push(c);
    }
    fn find(parent: &mut [u32], mut x: u32) -> u32 {
        while parent[x as usize] != x {
            let g = parent[parent[x as usize] as usize];
            parent[x as usize] = g;
            x = g;
        }
        x
    }
    let mut parent: Vec<u32> = (0..ids.len() as u32).collect();
    for c in &corner {
        let a = find(&mut parent, c[0]);
        for &v in &c[1..] {
            let b = find(&mut parent, v);
            if a != b {
                parent[b as usize] = a;
            }
        }
    }
    corner.iter().map(|c| find(&mut parent, c[0])).collect()
}

fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}
fn norm(a: [f64; 3]) -> f64 {
    (a[0] * a[0] + a[1] * a[1] + a[2] * a[2]).sqrt()
}

/// Corners of triangle `i` in f64.
fn corners(mesh: &TriMesh, i: usize) -> [[f64; 3]; 3] {
    let t = &mesh.tris[i];
    std::array::from_fn(|v| [t[3 * v] as f64, t[3 * v + 1] as f64, t[3 * v + 2] as f64])
}

/// Every analysis cell along `a → b` (sampled every h/4) is solid.
fn bridged(grid: &VoxelGrid, a: [f64; 3], b: [f64; 3]) -> bool {
    let len = norm(sub(b, a));
    let k = ((len / (0.25 * grid.h)).ceil() as usize).max(1);
    (0..k).all(|i| {
        let t = (i as f64 + 0.5) / k as f64;
        let p = [a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]), a[2] + t * (b[2] - a[2])];
        let c: [f64; 3] = std::array::from_fn(|d| ((p[d] - grid.origin[d]) / grid.h).floor());
        if c.iter().any(|&v| v < 0.0) {
            return false;
        }
        let (x, y, z) = (c[0] as usize, c[1] as usize, c[2] as usize);
        x < grid.nx && y < grid.ny && z < grid.nz && grid.scale[grid.cell_index(x, y, z)] > 0.0
    })
}

/// The scan of `mesh` (the surface the grid was voxelized from) against
/// `grid`. `bvh` must be built on the same `mesh`.
pub fn scan(mesh: &TriMesh, bvh: &WindingBvh, grid: &VoxelGrid) -> GapScan {
    let h = grid.h;
    let reach = GAP_CELLS * h;
    let t_min = 1e-4 * h;
    let shell = shell_of_tri(mesh);
    let mut per_tri: Vec<Vec<GapSite>> = vec![Vec::new(); mesh.tris.len()];
    crate::par::map_indexed(&mut per_tri, |i| {
        // Corner `a` opposite the longest edge: e1, e2 are the two short edges.
        let v3 = corners(mesh, i);
        let el = [norm(sub(v3[2], v3[1])), norm(sub(v3[0], v3[2])), norm(sub(v3[1], v3[0]))];
        let o = (0..3).max_by(|&x, &y| el[x].total_cmp(&el[y])).unwrap_or(0);
        let (a, b, c) = (v3[o], v3[(o + 1) % 3], v3[(o + 2) % 3]);
        let (e1, e2) = (sub(b, a), sub(c, a));
        let nv = cross(e1, e2);
        let twice = norm(nv);
        if twice <= 0.0 {
            return Vec::new();
        }
        let n = [nv[0] / twice, nv[1] / twice, nv[2] / twice];
        let mut out = Vec::new();
        let mut sample = |u: f64, v: f64, area: f64| {
            let p = [a[0] + u * e1[0] + v * e2[0], a[1] + u * e1[1] + v * e2[1], a[2] + u * e1[2] + v * e2[2]];
            for sgn in [1.0, -1.0] {
                let d = [sgn * n[0], sgn * n[1], sgn * n[2]];
                let Some((j, w)) = bvh.first_hit(p, d, t_min, reach, i as u32) else { continue };
                let [ja, jb, jc] = corners(mesh, j as usize);
                let nj = cross(sub(jb, ja), sub(jc, ja));
                let lj = norm(nj);
                if lj <= 0.0 || ((nj[0] * d[0] + nj[1] * d[1] + nj[2] * d[2]) / lj).abs() < FACING_MIN {
                    continue;
                }
                let mid = [p[0] + 0.5 * w * d[0], p[1] + 0.5 * w * d[1], p[2] + 0.5 * w * d[2]];
                if bvh.winding_number(mid).abs() >= 0.5 {
                    continue; // the segment runs through material: a wall, not a gap
                }
                let q = [p[0] + w * d[0], p[1] + w * d[1], p[2] + w * d[2]];
                out.push(GapSite { mid, dir: d, width: w, area, in_body: shell[i] == shell[j as usize], bridged: bridged(grid, p, q) });
            }
        };
        // Rows across e1 at ≤ h, each row's span along e2 split at ≤ h; a
        // sample carries its share of the row's area (the part of the
        // triangle with u ≥ s has area (1 − s)²·A). Sliver facets get one
        // row of samples, not a quadratic count.
        let total = 0.5 * twice;
        let k1 = ((norm(e1) / h).ceil() as usize).max(1);
        for ii in 0..k1 {
            let (s0, s1) = (ii as f64 / k1 as f64, (ii + 1) as f64 / k1 as f64);
            let strip = total * ((1.0 - s0).powi(2) - (1.0 - s1).powi(2));
            let u = 0.5 * (s0 + s1);
            let span = 1.0 - u;
            let k2 = ((span * norm(e2) / h).ceil() as usize).max(1);
            for jj in 0..k2 {
                sample(u, span * (jj as f64 + 0.5) / k2 as f64, strip / k2 as f64);
            }
        }
        out
    });
    GapScan { h, sites: per_tri.into_iter().flatten().collect() }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::PI;

    /// Watertight block mesh of the filled cells of an `n` lattice of `b`-mm
    /// blocks (outward-wound quads on every filled/empty face).
    fn lego(n: [usize; 3], b: f64, fill: impl Fn(usize, usize, usize) -> bool) -> TriMesh {
        let at = |i: i64, j: i64, k: i64| -> bool {
            i >= 0 && j >= 0 && k >= 0 && (i as usize) < n[0] && (j as usize) < n[1] && (k as usize) < n[2] && fill(i as usize, j as usize, k as usize)
        };
        let mut tris = Vec::new();
        let mut quad = |p: [[f64; 3]; 4]| {
            for t in [[p[0], p[1], p[2]], [p[0], p[2], p[3]]] {
                tris.push(std::array::from_fn(|q| t[q / 3][q % 3] as f32));
            }
        };
        for i in 0..n[0] as i64 {
            for j in 0..n[1] as i64 {
                for k in 0..n[2] as i64 {
                    if !at(i, j, k) {
                        continue;
                    }
                    let (x0, y0, z0) = (i as f64 * b, j as f64 * b, k as f64 * b);
                    let (x1, y1, z1) = (x0 + b, y0 + b, z0 + b);
                    if !at(i - 1, j, k) {
                        quad([[x0, y0, z0], [x0, y0, z1], [x0, y1, z1], [x0, y1, z0]]);
                    }
                    if !at(i + 1, j, k) {
                        quad([[x1, y0, z0], [x1, y1, z0], [x1, y1, z1], [x1, y0, z1]]);
                    }
                    if !at(i, j - 1, k) {
                        quad([[x0, y0, z0], [x1, y0, z0], [x1, y0, z1], [x0, y0, z1]]);
                    }
                    if !at(i, j + 1, k) {
                        quad([[x0, y1, z0], [x0, y1, z1], [x1, y1, z1], [x1, y1, z0]]);
                    }
                    if !at(i, j, k - 1) {
                        quad([[x0, y0, z0], [x0, y1, z0], [x1, y1, z0], [x1, y0, z0]]);
                    }
                    if !at(i, j, k + 1) {
                        quad([[x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1]]);
                    }
                }
            }
        }
        TriMesh { tris }
    }

    /// A solid of revolution about +x from a profile (x, r), r > 0, closed by
    /// flat end caps at its first and last x.
    fn revolve(profile: &[[f64; 2]], seg: usize) -> TriMesh {
        let ring = |p: [f64; 2], a: f64| [p[0], p[1] * a.cos(), p[1] * a.sin()];
        let mut tris = Vec::new();
        let mut push = |t: [[f64; 3]; 3]| tris.push(std::array::from_fn(|q| t[q / 3][q % 3] as f32));
        for s in 0..seg {
            let (a0, a1) = (2.0 * PI * s as f64 / seg as f64, 2.0 * PI * (s + 1) as f64 / seg as f64);
            for w in profile.windows(2) {
                let (p00, p01, p10, p11) = (ring(w[0], a0), ring(w[0], a1), ring(w[1], a0), ring(w[1], a1));
                push([p00, p11, p10]);
                push([p00, p01, p11]);
            }
            let (f, l) = (profile[0], profile[profile.len() - 1]);
            push([[f[0], 0.0, 0.0], ring(f, a1), ring(f, a0)]);
            push([[l[0], 0.0, 0.0], ring(l, a0), ring(l, a1)]);
        }
        TriMesh { tris }
    }

    fn arc(c: [f64; 2], r: f64, a0: f64, a1: f64, n: usize) -> Vec<[f64; 2]> {
        (0..=n).map(|i| a0 + (a1 - a0) * i as f64 / n as f64).map(|a| [c[0] + r * a.cos(), c[1] + r * a.sin()]).collect()
    }

    fn run(mesh: &TriMesh, h: f64) -> (GapScan, GapSummary) {
        let grid = VoxelGrid::voxelize(mesh, h);
        let bvh = WindingBvh::build(mesh);
        let s = scan(mesh, &bvh, &grid);
        let sum = s.summary();
        (s, sum)
    }

    /// A 10 × 4 × 4 block with a 0.8-wide, 2-deep slot through y at x = 5.
    fn slotted() -> TriMesh {
        lego([50, 20, 20], 0.2, |i, _, k| !((23..27).contains(&i) && k >= 10))
    }

    #[test]
    fn a_slot_under_three_cells_is_flagged_in_body() {
        let (_, s) = run(&slotted(), 0.5);
        // Both walls, 4 mm × 2 mm each.
        assert!((s.in_body_area - 16.0).abs() < 0.8, "in-body area {}", s.in_body_area);
        assert!(s.flagged(0.5));
        assert_eq!(s.between_area, 0.0);
        let (w, _) = s.narrowest.unwrap();
        assert!((w - 0.8).abs() < 1e-6, "width {w}");
        assert!((s.resolving_h().unwrap() - 0.8 / 3.0).abs() < 1e-6);
    }

    #[test]
    fn the_same_slot_at_three_cells_or_more_is_not() {
        let (sc, s) = run(&slotted(), 0.25);
        assert!(sc.sites.is_empty(), "{} sites", sc.sites.len());
        assert!(!s.flagged(0.25));
    }

    #[test]
    fn a_gap_between_two_bodies_is_information_only() {
        let m = lego([42, 20, 20], 0.2, |i, _, _| i < 20 || i >= 22);
        let (_, s) = run(&m, 0.5);
        assert_eq!(s.in_body_area, 0.0);
        assert!(!s.flagged(0.5));
        assert!((s.between_area - 32.0).abs() < 1.6, "between area {}", s.between_area);
    }

    #[test]
    fn a_small_hole_is_flagged() {
        // 0.4 × 0.4 square hole through z.
        let m = lego([20, 20, 20], 0.2, |i, j, _| !((9..11).contains(&i) && (9..11).contains(&j)));
        let (_, s) = run(&m, 0.5);
        assert!(s.flagged(0.5), "in-body area {}", s.in_body_area);
    }

    #[test]
    fn a_round_groove_and_a_fillet_give_no_sites() {
        // Ø16 shaft, semicircular groove r 0.5 at x = 10 (the stressbench groove's shape).
        let mut p = vec![[0.0, 8.0]];
        p.extend(arc([10.0, 8.0], 0.5, PI, 2.0 * PI, 24));
        p.push([20.0, 8.0]);
        let (sc, _) = run(&revolve(&p, 256), 0.5);
        assert!(sc.sites.is_empty(), "groove: {} sites", sc.sites.len());
        // Shoulder Ø20 → Ø12 with a 1 mm fillet.
        let mut p = vec![[0.0, 10.0], [10.0, 10.0], [10.0, 7.0]];
        p.extend(arc([11.0, 7.0], 1.0, PI, 1.5 * PI, 24).into_iter().skip(1));
        p.push([25.0, 6.0]);
        let (sc, _) = run(&revolve(&p, 256), 0.5);
        assert!(sc.sites.is_empty(), "fillet: {} sites", sc.sites.len());
    }

    #[test]
    fn a_u_notch_is_flagged_at_one_point_six_cells_and_not_at_three_point_two() {
        // The stressbench U-notch: Ø16, depth 2, root r 0.4 (gap 0.8).
        let mut p = vec![[0.0, 8.0], [24.6, 8.0], [24.6, 6.4]];
        p.extend(arc([25.0, 6.4], 0.4, PI, 2.0 * PI, 24).into_iter().skip(1));
        p.extend([[25.4, 8.0], [50.0, 8.0]]);
        let m = revolve(&p, 256);
        let (_, s) = run(&m, 0.5);
        assert!(s.flagged(0.5));
        let w = s.narrowest.unwrap().0;
        assert!((w - 0.8).abs() < 0.02, "width {w}");
        let (_, s) = run(&m, 0.25);
        assert!(!s.flagged(0.25), "in-body area {}", s.in_body_area);
    }

    #[test]
    fn facet_orientation_does_not_matter() {
        let m = slotted();
        let flipped = TriMesh { tris: m.tris.iter().map(|t| [t[0], t[1], t[2], t[6], t[7], t[8], t[3], t[4], t[5]]).collect() };
        let (_, a) = run(&m, 0.5);
        let (_, b) = run(&flipped, 0.5);
        assert!((a.in_body_area - b.in_body_area).abs() < 1e-9);
        assert_eq!(a.narrowest.map(|n| n.0), b.narrowest.map(|n| n.0));
    }

    #[test]
    fn critical_cells_are_the_solid_cells_across_the_slot() {
        let m = slotted();
        let grid = VoxelGrid::voxelize(&m, 0.5);
        let s = scan(&m, &WindingBvh::build(&m), &grid);
        let cells = critical_cells(&s, &grid, usize::MAX);
        assert!(!cells.is_empty());
        for &ci in &cells {
            assert!(grid.scale[ci] > 0.0);
            let x = grid.origin[0] + ((ci % grid.nx) as f64 + 0.5) * grid.h;
            assert!((x - 5.0).abs() < 1.0, "cell at x {x} is not at the slot");
        }
        // Nothing to paint once the grid resolves the slot.
        let fine = VoxelGrid::voxelize(&m, 0.25);
        assert!(critical_cells(&scan(&m, &WindingBvh::build(&m), &fine), &fine, usize::MAX).is_empty());
    }

    #[test]
    fn bridging_is_read_from_the_grid() {
        // Slot 0.8 at x ∈ [4.6, 5.4]; a grid with a cell boundary at 4.75
        // has the cell [4.75, 5.25] wholly inside the slot, so it stays empty
        // and the gap is open (yet still narrow: 1.6 cells).
        let m = slotted();
        let bvh = WindingBvh::build(&m);
        let open = VoxelGrid::voxelize_in_box(&m, 0.5, [0.25, 0.0, 0.0], [10.25, 4.0, 4.0]);
        let s = scan(&m, &bvh, &open).summary();
        assert!(s.flagged(0.5));
        assert_eq!(s.in_body_bridged_area, 0.0, "a cell fully inside the slot is empty");
    }
}

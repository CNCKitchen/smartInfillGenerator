// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 Stefan Hermann (CNC Kitchen) <stefan@cnckitchen.com>

//! Triangle BVH with aggregated dipole data for fast winding numbers
//! (Barill et al. 2018, first-order approximation). Inside/outside queries are
//! robust to holes, self-intersections, duplicate and non-manifold geometry —
//! the property that lets us accept arbitrary user STLs without repair.

use crate::mesh::TriMesh;
use std::cell::RefCell;

thread_local! {
    /// Per-thread traversal stack, reused across `winding_number` calls.
    /// Voxelization queries the BVH once per cell plus 27× per boundary cell —
    /// millions of calls — and each previously allocated a fresh 64-slot Vec.
    /// One buffer per rayon worker (or the single wasm thread) removes that.
    static WN_STACK: RefCell<Vec<u32>> = const { RefCell::new(Vec::new()) };
    /// The same for `first_hit` (one call per thin-gap scan ray).
    static RAY_STACK: RefCell<Vec<u32>> = const { RefCell::new(Vec::new()) };
}

const LEAF_SIZE: usize = 8;
/// Far-field criterion: |q - c| > BETA * node_radius -> use dipole approximation.
const BETA: f64 = 2.0;

#[derive(Clone, Debug)]
struct Node {
    // Aggregate dipole of all triangles below this node.
    centroid: [f64; 3],     // area-weighted centroid
    area_normal: [f64; 3],  // sum of triangle area vectors
    radius: f64,            // max distance from centroid to any vertex below
    // Tree topology: leaf when count > 0.
    left: u32,
    right: u32,
    start: u32,
    count: u32,
}

pub struct WindingBvh {
    nodes: Vec<Node>,
    /// Triangles reordered for leaf locality, 9 f64 each (f64 for stable solid angles).
    tris: Vec<[f64; 9]>,
    /// Original mesh index of each reordered triangle.
    orig: Vec<u32>,
}

impl WindingBvh {
    pub fn build(mesh: &TriMesh) -> Self {
        let n = mesh.tris.len();
        assert!(n > 0, "empty mesh");
        let mut order: Vec<u32> = (0..n as u32).collect();
        let centroids: Vec<[f64; 3]> = mesh
            .tris
            .iter()
            .map(|t| {
                [
                    (t[0] as f64 + t[3] as f64 + t[6] as f64) / 3.0,
                    (t[1] as f64 + t[4] as f64 + t[7] as f64) / 3.0,
                    (t[2] as f64 + t[5] as f64 + t[8] as f64) / 3.0,
                ]
            })
            .collect();
        let mut nodes = Vec::with_capacity(2 * n / LEAF_SIZE + 4);
        build_recursive(&centroids, &mut order, 0, n, &mut nodes);
        // Reorder triangles, promote to f64.
        let tris: Vec<[f64; 9]> = order
            .iter()
            .map(|&i| {
                let t = &mesh.tris[i as usize];
                let mut o = [0f64; 9];
                for k in 0..9 {
                    o[k] = t[k] as f64;
                }
                o
            })
            .collect();
        let mut bvh = Self { nodes, tris, orig: order };
        bvh.compute_aggregates(0);
        bvh
    }

    /// Closest triangle to q: returns (original triangle index, squared distance).
    /// Best-first descent pruned by node bounding spheres.
    pub fn closest_triangle(&self, q: [f64; 3]) -> (u32, f64) {
        let mut best = (0u32, f64::INFINITY);
        self.closest_recurse(0, &q, &mut best);
        best
    }

    fn closest_recurse(&self, idx: u32, q: &[f64; 3], best: &mut (u32, f64)) {
        let node = &self.nodes[idx as usize];
        let lb = (dist(&node.centroid, q) - node.radius).max(0.0);
        if lb * lb >= best.1 {
            return;
        }
        if node.count > 0 {
            for ti in node.start..node.start + node.count {
                let d2 = point_tri_dist2(&self.tris[ti as usize], q);
                if d2 < best.1 {
                    *best = (self.orig[ti as usize], d2);
                }
            }
            return;
        }
        // Visit nearer child first for tighter pruning.
        let l = &self.nodes[node.left as usize];
        let r = &self.nodes[node.right as usize];
        let dl = dist(&l.centroid, q) - l.radius;
        let dr = dist(&r.centroid, q) - r.radius;
        let (first, second) = if dl <= dr { (node.left, node.right) } else { (node.right, node.left) };
        self.closest_recurse(first, q, best);
        self.closest_recurse(second, q, best);
    }

    /// First triangle crossed by the segment `o + t·d`, `t ∈ (t_min, t_max)`,
    /// other than ORIGINAL triangle `skip`: (original index, t). Two-sided
    /// Möller–Trumbore (1997); nodes pruned by their bounding spheres against
    /// the segment shortened to the best hit so far. `t` is in units of |d|.
    /// The thin-gap scan's ray (DESIGN §28.6).
    pub fn first_hit(&self, o: [f64; 3], d: [f64; 3], t_min: f64, t_max: f64, skip: u32) -> Option<(u32, f64)> {
        let dd = dot3(d, d);
        if dd <= 0.0 {
            return None;
        }
        RAY_STACK.with(|cell| {
        let mut stack = cell.borrow_mut();
        stack.clear();
        stack.push(0);
        let mut best: Option<(u32, f64)> = None;
        let mut t_hi = t_max;
        while let Some(idx) = stack.pop() {
            let node = &self.nodes[idx as usize];
            // Closest point of the live segment to the node's sphere centre.
            let s = (dot3(sub3(node.centroid, o), d) / dd).clamp(t_min, t_hi);
            let p = [o[0] + s * d[0], o[1] + s * d[1], o[2] + s * d[2]];
            if dist2(&p, &node.centroid) > node.radius * node.radius {
                continue;
            }
            if node.count == 0 {
                stack.push(node.left);
                stack.push(node.right);
                continue;
            }
            for ti in node.start..node.start + node.count {
                if self.orig[ti as usize] == skip {
                    continue;
                }
                if let Some(t) = ray_tri(&self.tris[ti as usize], o, d) {
                    if t > t_min && t < t_hi {
                        t_hi = t;
                        best = Some((self.orig[ti as usize], t));
                    }
                }
            }
        }
        best
        })
    }

    /// Aggregate dipole data bottom-up.
    fn compute_aggregates(&mut self, idx: usize) -> ([f64; 3], [f64; 3], f64, f64) {
        // returns (weighted centroid sum, area normal, total |area|, placeholder)
        let node = self.nodes[idx].clone();
        let (c_sum, a_normal, a_total) = if node.count > 0 {
            let mut c_sum = [0f64; 3];
            let mut a_n = [0f64; 3];
            let mut a_tot = 0f64;
            for ti in node.start..node.start + node.count {
                let t = &self.tris[ti as usize];
                let av = tri_area_vector_f64(t);
                let area = (av[0] * av[0] + av[1] * av[1] + av[2] * av[2]).sqrt();
                let c = [
                    (t[0] + t[3] + t[6]) / 3.0,
                    (t[1] + t[4] + t[7]) / 3.0,
                    (t[2] + t[5] + t[8]) / 3.0,
                ];
                for d in 0..3 {
                    c_sum[d] += area * c[d];
                    a_n[d] += av[d];
                }
                a_tot += area;
            }
            (c_sum, a_n, a_tot)
        } else {
            let (cl, al, tl, _) = self.compute_aggregates(node.left as usize);
            let (cr, ar, tr, _) = self.compute_aggregates(node.right as usize);
            (
                [cl[0] + cr[0], cl[1] + cr[1], cl[2] + cr[2]],
                [al[0] + ar[0], al[1] + ar[1], al[2] + ar[2]],
                tl + tr,
            )
        };
        let centroid = if a_total > 0.0 {
            [c_sum[0] / a_total, c_sum[1] / a_total, c_sum[2] / a_total]
        } else {
            [0.0, 0.0, 0.0]
        };
        // Radius: max distance from centroid to any vertex below this node.
        let node2 = self.nodes[idx].clone();
        let radius = if node2.count > 0 {
            let mut r2: f64 = 0.0;
            for ti in node2.start..node2.start + node2.count {
                let t = &self.tris[ti as usize];
                for v in 0..3 {
                    let dx = t[3 * v] - centroid[0];
                    let dy = t[3 * v + 1] - centroid[1];
                    let dz = t[3 * v + 2] - centroid[2];
                    r2 = r2.max(dx * dx + dy * dy + dz * dz);
                }
            }
            r2.sqrt()
        } else {
            // Children radii are around their own centroids; bound via triangle inequality.
            let l = &self.nodes[node2.left as usize];
            let r = &self.nodes[node2.right as usize];
            let dl = dist(&l.centroid, &centroid) + l.radius;
            let dr = dist(&r.centroid, &centroid) + r.radius;
            dl.max(dr)
        };
        let n = &mut self.nodes[idx];
        n.centroid = centroid;
        n.area_normal = a_normal;
        n.radius = radius;
        (c_sum, a_normal, a_total, 0.0)
    }

    /// Generalized winding number at point q (1 inside a closed CCW mesh, 0 outside).
    pub fn winding_number(&self, q: [f64; 3]) -> f64 {
        WN_STACK.with(|cell| {
            let mut stack = cell.borrow_mut();
            stack.clear();
            let mut acc = 0f64;
            stack.push(0);
            while let Some(idx) = stack.pop() {
                let node = &self.nodes[idx as usize];
                // Far-field test in SQUARED distance: internal near nodes (the
                // common case) just recurse and never need the sqrt. When a node
                // IS far we compute d = sqrt(d2) and r3 = d*d*d exactly as before,
                // so the dipole sum is bit-identical to the plain-distance form.
                let bt = BETA * node.radius;
                let d2 = dist2(&node.centroid, &q);
                let far = d2 > bt * bt;
                if node.count == 0 {
                    if far {
                        // Far field: dipole  w += A·(c - q) / (4π |c-q|³)
                        let d = d2.sqrt();
                        let r3 = d * d * d;
                        let dx = [
                            node.centroid[0] - q[0],
                            node.centroid[1] - q[1],
                            node.centroid[2] - q[2],
                        ];
                        acc += (node.area_normal[0] * dx[0]
                            + node.area_normal[1] * dx[1]
                            + node.area_normal[2] * dx[2])
                            / (4.0 * std::f64::consts::PI * r3);
                    } else {
                        stack.push(node.left);
                        stack.push(node.right);
                    }
                } else if far && node.radius > 0.0 {
                    let d = d2.sqrt();
                    let r3 = d * d * d;
                    let dx = [
                        node.centroid[0] - q[0],
                        node.centroid[1] - q[1],
                        node.centroid[2] - q[2],
                    ];
                    acc += (node.area_normal[0] * dx[0]
                        + node.area_normal[1] * dx[1]
                        + node.area_normal[2] * dx[2])
                        / (4.0 * std::f64::consts::PI * r3);
                } else {
                    for ti in node.start..node.start + node.count {
                        acc += solid_angle(&self.tris[ti as usize], &q);
                    }
                }
            }
            acc
        })
    }

    /// Winding numbers for a batch of nearby query points sharing ONE BVH
    /// descent. Used by voxelization's occupancy pass, where the 3×3×3 = 27
    /// subsample points of a boundary cell all lie within one cell and thus
    /// visit almost the same nodes. Each point still makes its own far/near
    /// decision per node (so the result matches `winding_number` up to float
    /// summation order), but the traversal — node fetches, stack work, and the
    /// far-subtree pruning — is done once for the whole batch instead of 27×.
    /// `out` is filled with one winding number per point (len must equal `pts`).
    pub fn winding_number_batch(&self, pts: &[[f64; 3]], out: &mut [f64]) {
        debug_assert_eq!(pts.len(), out.len());
        debug_assert!(pts.len() <= 64, "batch buffer holds 64 points");
        for o in out.iter_mut() {
            *o = 0.0;
        }
        let mut active = [0u8; 64];
        for (k, a) in active.iter_mut().enumerate().take(pts.len()) {
            *a = k as u8;
        }
        self.wn_batch(0, pts, out, &active[..pts.len()]);
    }

    fn wn_batch(&self, idx: u32, pts: &[[f64; 3]], out: &mut [f64], active: &[u8]) {
        let node = &self.nodes[idx as usize];
        let is_leaf = node.count > 0;
        let bt = BETA * node.radius;
        let bt2 = bt * bt;
        // Partition the active points: those for which this node is far take the
        // dipole here and drop out (they are far for the whole subtree too);
        // the rest stay active for the children / leaf triangles.
        let mut near = [0u8; 64];
        let mut nn = 0usize;
        for &pi in active {
            let p = &pts[pi as usize];
            let d2 = dist2(&node.centroid, p);
            if d2 > bt2 && (!is_leaf || node.radius > 0.0) {
                let d = d2.sqrt();
                let r3 = d * d * d;
                let dx = [node.centroid[0] - p[0], node.centroid[1] - p[1], node.centroid[2] - p[2]];
                out[pi as usize] += (node.area_normal[0] * dx[0]
                    + node.area_normal[1] * dx[1]
                    + node.area_normal[2] * dx[2])
                    / (4.0 * std::f64::consts::PI * r3);
            } else {
                near[nn] = pi;
                nn += 1;
            }
        }
        if nn == 0 {
            return;
        }
        let near = &near[..nn];
        if is_leaf {
            for ti in node.start..node.start + node.count {
                let t = &self.tris[ti as usize];
                for &pi in near {
                    out[pi as usize] += solid_angle(t, &pts[pi as usize]);
                }
            }
        } else {
            self.wn_batch(node.left, pts, out, near);
            self.wn_batch(node.right, pts, out, near);
        }
    }
}

fn build_recursive(
    centroids: &[[f64; 3]],
    order: &mut [u32],
    start: usize,
    count: usize,
    nodes: &mut Vec<Node>,
) -> u32 {
    let idx = nodes.len() as u32;
    nodes.push(Node {
        centroid: [0.0; 3],
        area_normal: [0.0; 3],
        radius: 0.0,
        left: 0,
        right: 0,
        start: start as u32,
        count: 0,
    });
    let slice = &mut order[start..start + count];
    if count <= LEAF_SIZE {
        nodes[idx as usize].count = count as u32;
        return idx;
    }
    // Median split along the longest centroid extent.
    let mut lo = [f64::INFINITY; 3];
    let mut hi = [f64::NEG_INFINITY; 3];
    for &t in slice.iter() {
        let c = &centroids[t as usize];
        for d in 0..3 {
            lo[d] = lo[d].min(c[d]);
            hi[d] = hi[d].max(c[d]);
        }
    }
    let mut axis = 0;
    for d in 1..3 {
        if hi[d] - lo[d] > hi[axis] - lo[axis] {
            axis = d;
        }
    }
    let mid = count / 2;
    slice.select_nth_unstable_by(mid, |&a, &b| {
        centroids[a as usize][axis]
            .partial_cmp(&centroids[b as usize][axis])
            .unwrap_or(std::cmp::Ordering::Equal)
    });
    let left = build_recursive(centroids, order, start, mid, nodes);
    let right = build_recursive(centroids, order, start + mid, count - mid, nodes);
    nodes[idx as usize].left = left;
    nodes[idx as usize].right = right;
    idx
}

fn tri_area_vector_f64(t: &[f64; 9]) -> [f64; 3] {
    let e1 = [t[3] - t[0], t[4] - t[1], t[5] - t[2]];
    let e2 = [t[6] - t[0], t[7] - t[1], t[8] - t[2]];
    [
        0.5 * (e1[1] * e2[2] - e1[2] * e2[1]),
        0.5 * (e1[2] * e2[0] - e1[0] * e2[2]),
        0.5 * (e1[0] * e2[1] - e1[1] * e2[0]),
    ]
}

fn dist(a: &[f64; 3], b: &[f64; 3]) -> f64 {
    dist2(a, b).sqrt()
}

#[inline]
fn dist2(a: &[f64; 3], b: &[f64; 3]) -> f64 {
    let dx = a[0] - b[0];
    let dy = a[1] - b[1];
    let dz = a[2] - b[2];
    dx * dx + dy * dy + dz * dz
}

fn sub3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn dot3(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn len2(a: [f64; 3]) -> f64 {
    dot3(a, a)
}

/// Ray parameter where `o + t·d` crosses triangle `t` (either side), if it does.
fn ray_tri(t: &[f64; 9], o: [f64; 3], d: [f64; 3]) -> Option<f64> {
    let a = [t[0], t[1], t[2]];
    let e1 = [t[3] - t[0], t[4] - t[1], t[5] - t[2]];
    let e2 = [t[6] - t[0], t[7] - t[1], t[8] - t[2]];
    let p = cross3(d, e2);
    let det = dot3(e1, p);
    let scale = (len2(e1) * len2(e2)).sqrt() * len2(d).sqrt();
    if det.abs() <= 1e-12 * scale {
        return None; // the ray runs parallel to the triangle
    }
    let inv = 1.0 / det;
    let tv = sub3(o, a);
    let u = dot3(tv, p) * inv;
    if !(0.0..=1.0).contains(&u) {
        return None;
    }
    let q = cross3(tv, e1);
    let v = dot3(d, q) * inv;
    if v < 0.0 || u + v > 1.0 {
        return None;
    }
    Some(dot3(e2, q) * inv)
}

fn cross3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}

/// Squared distance from p to triangle t (Ericson, Real-Time Collision Detection §5.1.5).
fn point_tri_dist2(t: &[f64; 9], p: &[f64; 3]) -> f64 {
    let a = [t[0], t[1], t[2]];
    let b = [t[3], t[4], t[5]];
    let c = [t[6], t[7], t[8]];
    let ab = sub3(b, a);
    let ac = sub3(c, a);
    let ap = sub3(*p, a);
    let d1 = dot3(ab, ap);
    let d2 = dot3(ac, ap);
    if d1 <= 0.0 && d2 <= 0.0 {
        return len2(ap);
    }
    let bp = sub3(*p, b);
    let d3 = dot3(ab, bp);
    let d4 = dot3(ac, bp);
    if d3 >= 0.0 && d4 <= d3 {
        return len2(bp);
    }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        let v = d1 / (d1 - d3);
        return len2(sub3(*p, [a[0] + v * ab[0], a[1] + v * ab[1], a[2] + v * ab[2]]));
    }
    let cp = sub3(*p, c);
    let d5 = dot3(ab, cp);
    let d6 = dot3(ac, cp);
    if d6 >= 0.0 && d5 <= d6 {
        return len2(cp);
    }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        let w = d2 / (d2 - d6);
        return len2(sub3(*p, [a[0] + w * ac[0], a[1] + w * ac[1], a[2] + w * ac[2]]));
    }
    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
        let w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        let bc = sub3(c, b);
        return len2(sub3(*p, [b[0] + w * bc[0], b[1] + w * bc[1], b[2] + w * bc[2]]));
    }
    let denom = 1.0 / (va + vb + vc);
    let v = vb * denom;
    let w = vc * denom;
    len2(sub3(
        *p,
        [
            a[0] + ab[0] * v + ac[0] * w,
            a[1] + ab[1] * v + ac[1] * w,
            a[2] + ab[2] * v + ac[2] * w,
        ],
    ))
}

/// Signed solid angle of triangle t seen from q, normalized by 4π
/// (Van Oosterom & Strackee 1983).
#[inline]
fn solid_angle(t: &[f64; 9], q: &[f64; 3]) -> f64 {
    let a = [t[0] - q[0], t[1] - q[1], t[2] - q[2]];
    let b = [t[3] - q[0], t[4] - q[1], t[5] - q[2]];
    let c = [t[6] - q[0], t[7] - q[1], t[8] - q[2]];
    let la = (a[0] * a[0] + a[1] * a[1] + a[2] * a[2]).sqrt();
    let lb = (b[0] * b[0] + b[1] * b[1] + b[2] * b[2]).sqrt();
    let lc = (c[0] * c[0] + c[1] * c[1] + c[2] * c[2]).sqrt();
    if la == 0.0 || lb == 0.0 || lc == 0.0 {
        return 0.0; // query point exactly on a vertex: contribution undefined, skip
    }
    let det = a[0] * (b[1] * c[2] - b[2] * c[1]) - a[1] * (b[0] * c[2] - b[2] * c[0])
        + a[2] * (b[0] * c[1] - b[1] * c[0]);
    let den = la * lb * lc
        + (a[0] * b[0] + a[1] * b[1] + a[2] * b[2]) * lc
        + (b[0] * c[0] + b[1] * c[1] + b[2] * c[2]) * la
        + (c[0] * a[0] + c[1] * a[1] + c[2] * a[2]) * lb;
    let omega = 2.0 * det.atan2(den);
    omega / (4.0 * std::f64::consts::PI)
}

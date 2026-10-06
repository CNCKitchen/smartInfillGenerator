// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 Stefan Hermann (CNC Kitchen) <stefan@cnckitchen.com>

//! Test geometry for stressbench: synthetic builders that carry CAD-face ids
//! BY CONSTRUCTION (so a synthetic mesh can be read by the face-gated shell
//! exactly like a STEP import), the KRSH loader for meshStep tessellations
//! (`web/scripts/tessellate-step.mjs`), rigid rotations for the orientation
//! sweep, and the analytic-volume guard that catches inside-out meshes.
//!
//! No HashMap anywhere: every pass here is order-deterministic.

use filasim_core::{TriMesh, VoxelGrid};
use std::f64::consts::PI;

/// A triangle mesh plus a dense face id per triangle.
#[derive(Clone)]
pub struct Part {
    pub mesh: TriMesh,
    pub face: Vec<u32>,
}

pub fn centroid(t: &[f32; 9]) -> [f64; 3] {
    [
        ((t[0] + t[3] + t[6]) / 3.0) as f64,
        ((t[1] + t[4] + t[7]) / 3.0) as f64,
        ((t[2] + t[5] + t[8]) / 3.0) as f64,
    ]
}

/// Unit outward normal as wound.
pub fn tri_normal(t: &[f32; 9]) -> [f64; 3] {
    let a = [(t[3] - t[0]) as f64, (t[4] - t[1]) as f64, (t[5] - t[2]) as f64];
    let b = [(t[6] - t[0]) as f64, (t[7] - t[1]) as f64, (t[8] - t[2]) as f64];
    let c = [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
    let n = (c[0] * c[0] + c[1] * c[1] + c[2] * c[2]).sqrt().max(1e-30);
    [c[0] / n, c[1] / n, c[2] / n]
}

pub fn tris_where(mesh: &TriMesh, pick: impl Fn([f64; 3]) -> bool) -> Vec<u32> {
    mesh.tris
        .iter()
        .enumerate()
        .filter(|(_, t)| pick(centroid(t)))
        .map(|(i, _)| i as u32)
        .collect()
}

/// Signed enclosed volume (divergence theorem) — positive for an outward
/// wound closed mesh.
pub fn signed_volume(mesh: &TriMesh) -> f64 {
    mesh.tris
        .iter()
        .map(|t| {
            let a = [t[0] as f64, t[1] as f64, t[2] as f64];
            let b = [t[3] as f64, t[4] as f64, t[5] as f64];
            let c = [t[6] as f64, t[7] as f64, t[8] as f64];
            (a[0] * (b[1] * c[2] - b[2] * c[1]) - a[1] * (b[0] * c[2] - b[2] * c[0])
                + a[2] * (b[0] * c[1] - b[1] * c[0]))
                / 6.0
        })
        .sum()
}

/// Surface of revolution about +X from an `(x, r)` profile with flat caps.
/// `seg_face[k]` is the face id of profile segment k; caps get `cap_faces`.
pub fn revolve(profile: &[(f64, f64)], seg_face: &[u32], cap_faces: (u32, u32), nt: usize) -> Part {
    assert_eq!(seg_face.len(), profile.len() - 1);
    let p = |x: f64, r: f64, i: usize| -> [f32; 3] {
        let th = 2.0 * PI * i as f64 / nt as f64;
        [x as f32, (r * th.cos()) as f32, (r * th.sin()) as f32]
    };
    let mut tris: Vec<[f32; 9]> = Vec::new();
    let mut face: Vec<u32> = Vec::new();
    let mut quad = |a: [f32; 3], b: [f32; 3], c: [f32; 3], d: [f32; 3], f: u32| {
        tris.push([a[0], a[1], a[2], b[0], b[1], b[2], c[0], c[1], c[2]]);
        tris.push([a[0], a[1], a[2], c[0], c[1], c[2], d[0], d[1], d[2]]);
        face.push(f);
        face.push(f);
    };
    for (k, w) in profile.windows(2).enumerate() {
        let ((x0, r0), (x1, r1)) = (w[0], w[1]);
        for i in 0..nt {
            let j = (i + 1) % nt;
            quad(p(x0, r0, i), p(x0, r0, j), p(x1, r1, j), p(x1, r1, i), seg_face[k]);
        }
    }
    for (x, r, flip, f) in [
        (profile[0].0, profile[0].1, true, cap_faces.0),
        (profile[profile.len() - 1].0, profile[profile.len() - 1].1, false, cap_faces.1),
    ] {
        let c = [x as f32, 0.0, 0.0];
        for i in 0..nt {
            let j = (i + 1) % nt;
            let (a, b) = (p(x, r, i), p(x, r, j));
            tris.push(if flip {
                [c[0], c[1], c[2], b[0], b[1], b[2], a[0], a[1], a[2]]
            } else {
                [c[0], c[1], c[2], a[0], a[1], a[2], b[0], b[1], b[2]]
            });
            face.push(f);
        }
    }
    Part { mesh: TriMesh::from_triangles(tris), face }
}

/// Stepped shaft along +X: big radius `rb` on [0, zs], shoulder plane at
/// x = zs, concave fillet `rf`, small radius `rs` to `len`. Faces: 0 cap x=0,
/// 1 big cylinder, 2 shoulder plane, 3 FILLET (torus), 4 small cylinder,
/// 5 cap x=len. `nt` around, `n_arc` across the fillet, `dx` max axial step
/// on the cylinders (the synthetic `revolve()` bar used 2 stations, i.e. huge
/// cylinder triangles; that is kept reproducible with `dx = 0`).
pub fn shaft(rb: f64, rs: f64, rf: f64, zs: f64, len: f64, nt: usize, n_arc: usize, dx: f64) -> Part {
    let mut prof: Vec<(f64, f64)> = Vec::new();
    let mut segf: Vec<u32> = Vec::new();
    let stations = |a: f64, b: f64| -> Vec<f64> {
        if dx <= 0.0 {
            vec![a, b]
        } else {
            let n = ((b - a) / dx).ceil().max(1.0) as usize;
            (0..=n).map(|k| a + (b - a) * k as f64 / n as f64).collect()
        }
    };
    for x in stations(0.0, zs) {
        if !prof.is_empty() {
            segf.push(1);
        }
        prof.push((x, rb));
    }
    // Shoulder plane from rb down to rs + rf (one segment).
    prof.push((zs, rs + rf));
    segf.push(2);
    for i in 1..=n_arc {
        let a = PI + 0.5 * PI * i as f64 / n_arc as f64;
        prof.push((zs + rf + a.cos() * rf, rs + rf + a.sin() * rf));
        segf.push(3);
    }
    let st = stations(zs + rf, len);
    for &x in &st[1..] {
        prof.push((x, rs));
        segf.push(4);
    }
    revolve(&prof, &segf, (0, 5), nt)
}

/// Reader for the `KRSH` dump `web/scripts/tessellate-step.mjs` writes.
/// Relative paths resolve against the workspace root first.
pub fn load_krsh(path: &str) -> Option<Part> {
    let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    let b = std::fs::read(root.join(path)).or_else(|_| std::fs::read(path)).ok()?;
    assert_eq!(&b[0..4], b"KRSH", "{path} is not a KRSH dump");
    let rd32 = |o: usize| u32::from_le_bytes([b[o], b[o + 1], b[o + 2], b[o + 3]]);
    let rdf = |o: usize| f32::from_le_bytes([b[o], b[o + 1], b[o + 2], b[o + 3]]);
    let ntri = rd32(4) as usize;
    let mut o = 12;
    let mut tris = Vec::with_capacity(ntri);
    for _ in 0..ntri {
        let mut t = [0f32; 9];
        for (k, v) in t.iter_mut().enumerate() {
            *v = rdf(o + 4 * k);
        }
        o += 36;
        tris.push(t);
    }
    let face: Vec<u32> = (0..ntri).map(|i| rd32(o + 4 * i)).collect();
    Some(Part { mesh: TriMesh::from_triangles(tris), face })
}

/// The face whose triangles lie (by centroid) inside `pick`, scored by the
/// fraction inside × min(count, 4000) — the `surfshell_validate` rule that
/// finds the fillet torus by GEOMETRY, never by a dense id.
pub fn face_by_geometry(part: &Part, pick: impl Fn([f64; 3]) -> bool) -> u32 {
    let nface = part.face.iter().copied().max().unwrap_or(0) + 1;
    let mut cnt = vec![0usize; nface as usize];
    let mut inside = vec![0usize; nface as usize];
    for (i, t) in part.mesh.tris.iter().enumerate() {
        let f = part.face[i] as usize;
        cnt[f] += 1;
        if pick(centroid(t)) {
            inside[f] += 1;
        }
    }
    (0..nface)
        .max_by(|&a, &b| {
            let s = |f: u32| -> f64 {
                let (c, n) = (cnt[f as usize], inside[f as usize]);
                if c == 0 {
                    f64::MIN
                } else {
                    n as f64 / c as f64 * c.min(4000) as f64
                }
            };
            s(a).partial_cmp(&s(b)).unwrap().then(b.cmp(&a))
        })
        .unwrap()
}

/// Rotate a point about the origin by `angle` (rad) about unit `axis`.
pub fn rotate_point(p: [f64; 3], axis: [f64; 3], angle: f64) -> [f64; 3] {
    let (s, c) = angle.sin_cos();
    let [kx, ky, kz] = axis;
    let dot = kx * p[0] + ky * p[1] + kz * p[2];
    let cr = [ky * p[2] - kz * p[1], kz * p[0] - kx * p[2], kx * p[1] - ky * p[0]];
    [
        p[0] * c + cr[0] * s + kx * dot * (1.0 - c),
        p[1] * c + cr[1] * s + ky * dot * (1.0 - c),
        p[2] * c + cr[2] * s + kz * dot * (1.0 - c),
    ]
}

pub fn rotate_part(part: &Part, axis: [f64; 3], angle: f64) -> Part {
    let tris = part
        .mesh
        .tris
        .iter()
        .map(|t| {
            let mut o = [0f32; 9];
            for v in 0..3 {
                let q = rotate_point([t[3 * v] as f64, t[3 * v + 1] as f64, t[3 * v + 2] as f64], axis, angle);
                o[3 * v] = q[0] as f32;
                o[3 * v + 1] = q[1] as f32;
                o[3 * v + 2] = q[2] as f32;
            }
            o
        })
        .collect();
    Part { mesh: TriMesh::from_triangles(tris), face: part.face.clone() }
}

/// Voxelize on a grid whose origin is EXACTLY `lo` (node planes through the
/// symmetry planes of a symmetric model). Same kernel as `voxelize` — only the
/// extent differs, via `voxelize_in_box`.
pub fn voxelize_aligned(mesh: &TriMesh, h: f64, lo: [f64; 3]) -> VoxelGrid {
    let (_, hi) = mesh.bounds().expect("empty mesh");
    let mut top = [0.0; 3];
    for d in 0..3 {
        let n = ((hi[d] - lo[d]) / h).ceil().max(1.0);
        top[d] = lo[d] + n * h;
    }
    VoxelGrid::voxelize_in_box(mesh, h, lo, top)
}

/// Cylinder radius of a point about the +X axis, and its angle.
pub fn cyl_x(p: [f64; 3]) -> (f64, f64) {
    ((p[1] * p[1] + p[2] * p[2]).sqrt(), p[2].atan2(p[1]))
}

/// Polyline profile of a body of revolution with cumulative arc length, for
/// the (meridional arc length, circumferential arc length) image chart.
pub struct Profile {
    pub pts: Vec<[f64; 2]>, // (x, r)
    pub s: Vec<f64>,
}

impl Profile {
    pub fn shaft(rb: f64, rs: f64, rf: f64, zs: f64, len: f64) -> Self {
        let mut pts = vec![[0.0, rb], [zs, rb], [zs, rs + rf]];
        for i in 1..=400 {
            let a = PI + 0.5 * PI * i as f64 / 400.0;
            pts.push([zs + rf + a.cos() * rf, rs + rf + a.sin() * rf]);
        }
        pts.push([len, rs]);
        let mut s = vec![0.0];
        for w in pts.windows(2) {
            let d = ((w[1][0] - w[0][0]).powi(2) + (w[1][1] - w[0][1]).powi(2)).sqrt();
            s.push(s.last().unwrap() + d);
        }
        Self { pts, s }
    }
    /// Cylinder radius `r` on [0, len] with a semicircular groove of radius
    /// `rg` centred on the surface at x = xg.
    pub fn groove(r: f64, rg: f64, xg: f64, len: f64) -> Self {
        let mut pts = vec![[0.0, r], [xg - rg, r]];
        for i in 1..400 {
            let a = 1.5 * PI - PI * i as f64 / 400.0;
            pts.push([xg + rg * a.sin(), r + rg * a.cos()]);
        }
        pts.push([xg + rg, r]);
        pts.push([len, r]);
        let mut s = vec![0.0];
        for w in pts.windows(2) {
            let d = ((w[1][0] - w[0][0]).powi(2) + (w[1][1] - w[0][1]).powi(2)).sqrt();
            s.push(s.last().unwrap() + d);
        }
        Self { pts, s }
    }
    /// Cylinder radius `r` on [0, len] with a U-notch at x = xg: parallel
    /// flanks 2·rg apart running `depth − rg` deep, closed by a semicircular
    /// root of radius `rg` (root at r − depth). DESIGN §28.3's held-out part.
    pub fn unotch(r: f64, rg: f64, depth: f64, xg: f64, len: f64) -> Self {
        let rc = r - depth + rg;
        let mut pts = vec![[0.0, r], [xg - rg, r], [xg - rg, rc]];
        for i in 1..400 {
            let a = 1.5 * PI - PI * i as f64 / 400.0;
            pts.push([xg + rg * a.sin(), rc + rg * a.cos()]);
        }
        pts.push([xg + rg, rc]);
        pts.push([xg + rg, r]);
        pts.push([len, r]);
        let mut s = vec![0.0];
        for w in pts.windows(2) {
            let d = ((w[1][0] - w[0][0]).powi(2) + (w[1][1] - w[0][1]).powi(2)).sqrt();
            s.push(s.last().unwrap() + d);
        }
        Self { pts, s }
    }
    /// [`Profile::unotch`] with each flank tilted `alpha` degrees off the
    /// radial plane (the notch opens outward): the root arc runs between the
    /// flanks' tangent points. DESIGN §28.7's held-out part.
    pub fn vnotch(r: f64, rg: f64, depth: f64, xg: f64, len: f64, alpha: f64) -> Self {
        let a = alpha.to_radians();
        let rc = r - depth + rg;
        let (rt, dt) = (rc - rg * a.sin(), rg * a.cos());
        let mouth = dt + (r - rt) * a.tan();
        let mut pts = vec![[0.0, r], [xg - mouth, r], [xg - dt, rt]];
        for i in 1..400 {
            let t = 1.5 * PI - a - (PI - 2.0 * a) * i as f64 / 400.0;
            pts.push([xg + rg * t.sin(), rc + rg * t.cos()]);
        }
        pts.push([xg + dt, rt]);
        pts.push([xg + mouth, r]);
        pts.push([len, r]);
        let mut s = vec![0.0];
        for w in pts.windows(2) {
            let d = ((w[1][0] - w[0][0]).powi(2) + (w[1][1] - w[0][1]).powi(2)).sqrt();
            s.push(s.last().unwrap() + d);
        }
        Self { pts, s }
    }
    /// Arc length of the closest profile point to (x, r).
    pub fn arclen(&self, x: f64, r: f64) -> f64 {
        let mut best = (f64::MAX, 0.0);
        for k in 0..self.pts.len() - 1 {
            let (a, b) = (self.pts[k], self.pts[k + 1]);
            let d = [b[0] - a[0], b[1] - a[1]];
            let l2 = d[0] * d[0] + d[1] * d[1];
            let t = if l2 > 0.0 { (((x - a[0]) * d[0] + (r - a[1]) * d[1]) / l2).clamp(0.0, 1.0) } else { 0.0 };
            let q = [a[0] + t * d[0], a[1] + t * d[1]];
            let dist = (q[0] - x).powi(2) + (q[1] - r).powi(2);
            if dist < best.0 {
                best = (dist, self.s[k] + t * l2.sqrt());
            }
        }
        best.1
    }
    /// Point at arc length `s`.
    pub fn at(&self, s: f64) -> [f64; 2] {
        let k = match self.s.binary_search_by(|v| v.partial_cmp(&s).unwrap()) {
            Ok(i) => i.min(self.pts.len() - 2),
            Err(i) => i.saturating_sub(1).min(self.pts.len() - 2),
        };
        let t = ((s - self.s[k]) / (self.s[k + 1] - self.s[k]).max(1e-300)).clamp(0.0, 1.0);
        [
            self.pts[k][0] + t * (self.pts[k + 1][0] - self.pts[k][0]),
            self.pts[k][1] + t * (self.pts[k + 1][1] - self.pts[k][1]),
        ]
    }
}

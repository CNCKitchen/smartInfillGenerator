// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 Stefan Hermann (CNC Kitchen) <stefan@cnckitchen.com>

//! **A1eq** — equilibrated surface recovery from nodal displacements
//! (DESIGN §28 dec. 2; measured in `docs/stressbench-results.md` §10–§14).
//!
//! The voxel solution's nodal VALUES are good where its in-cell gradients near
//! cut cells are not (stressbench E0.2). So the stress at a point on the CAD
//! surface is read from a smooth vector polynomial u(x) fitted to the nodal
//! displacements around it — values only, never the trilinear gradients:
//!
//! * cubic in u (quadratic stress), Navier's equation imposed EXACTLY through a
//!   constant null-space basis, so the fit is an elastic field;
//! * σ(u)·n = 0 collocated, least-squares, on the traction-free CAD triangles
//!   within a 30° normal cone of the evaluation normal (one boundary per
//!   patch);
//! * nodes weighted by (mean adjacent occupancy)⁴ and a Gaussian of distance;
//! * a curvature-adaptive patch: radius 0.3·ρ clamped to [2.5, 4.5] cells,
//!   ρ the local radius of curvature of the surface. The estimate is
//!   **edge-aware** — samples on a face that meets the evaluation face at a
//!   sharp CAD edge are not curvature, and counting them pins the patch at its
//!   floor (+19 % at a 90° edge, stressbench §12);
//! * a ¾-cell tangential ring average where ρ ≥ 6 cells (the reading carries a
//!   ~2 % per-cell staircase noise; the ring averages across it);
//! * **crease vertices** — two CAD faces whose corner normals differ by > 20° —
//!   are refitted with a quadratic (a cubic extrapolates into the wedge);
//! * the traction projected out exactly at the point.
//!
//! This is the configuration frozen in stressbench commit `a4f9781` and ported
//! verbatim: the benches must read the same numbers through this module as
//! through their own copy (§28.3 "port fidelity"). Do not retune it here.
//!
//! [`Recovery::rho_cells`] is also the §28 resolution GATE signal: the
//! feature radius at the peak, in cells of the grid that was read.

use crate::voxel::VoxelGrid;

/// The frozen A1eq configuration (stressbench `A1uParams::default()` plus the
/// Stage-1.5 crease rule).
#[derive(Clone, Copy, Debug)]
pub struct Params {
    /// Polynomial degree of u away from creases.
    pub deg: u8,
    /// Degree at crease vertices.
    pub crease_deg: u8,
    /// Largest patch radius (cells).
    pub radius: f64,
    /// Smallest patch radius (cells).
    pub r_min: f64,
    /// Patch radius = clamp(adapt · ρ, r_min, radius) cells.
    pub adapt: f64,
    /// Traction-collocation weight (total vs total); 0 = off.
    pub beta: f64,
    /// Collocation Gaussian width (cells).
    pub sigma_c: f64,
    /// Collocation normal cone (cos of the half-angle).
    pub colloc_cos: f64,
    /// Exact traction projection at the evaluation point.
    pub project: bool,
    /// Tangential ring radius (cells); 0 = off.
    pub tavg: f64,
    /// Ring only where ρ ≥ `tavg_rho` · `tavg` cells.
    pub tavg_rho: f64,
    /// A vertex is a crease where two CAD faces' corner normals are less
    /// parallel than this (cos 20°).
    pub crease_cos: f64,
}

impl Default for Params {
    fn default() -> Self {
        Self {
            deg: 3,
            crease_deg: 2,
            radius: 4.5,
            r_min: 2.5,
            adapt: 0.3,
            beta: 1.0,
            sigma_c: 1.0,
            colloc_cos: 30f64.to_radians().cos(),
            project: true,
            tavg: 0.75,
            tavg_rho: 8.0,
            crease_cos: 20f64.to_radians().cos(),
        }
    }
}

/// Margin (cells) around the evaluated triangles within which collocation
/// samples are kept. Every query reaches at most `radius` + `tavg` + 1 cells
/// (curvature: 3 cells), so 8 is generous; it is the bench's value.
const SAMPLE_MARGIN_CELLS: f64 = 8.0;

/// A uniform lattice for the sample index: a [`VoxelGrid`]'s, or a virtual one
/// (the box a re-tessellation request is priced for, before any grid exists).
#[derive(Clone, Copy, Debug)]
pub struct Lattice {
    pub origin: [f64; 3],
    pub h: f64,
    pub n: [usize; 3],
}

impl Lattice {
    pub fn of(g: &VoxelGrid) -> Self {
        Self { origin: g.origin, h: g.h, n: [g.nx, g.ny, g.nz] }
    }

    fn key(&self, q: [f64; 3]) -> Option<u64> {
        let f: [i64; 3] = std::array::from_fn(|d| ((q[d] - self.origin[d]) / self.h).floor() as i64);
        if (0..3).any(|d| f[d] < 0 || f[d] >= self.n[d] as i64) {
            return None;
        }
        Some(((f[2] as usize * self.n[1] + f[1] as usize) * self.n[0] + f[0] as usize) as u64)
    }
}

// ---------------------------------------------------------------- geometry

fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}
fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn norm(a: [f64; 3]) -> f64 {
    dot(a, a).sqrt()
}
fn vert(t: &[f32; 9], k: usize) -> [f64; 3] {
    [t[3 * k] as f64, t[3 * k + 1] as f64, t[3 * k + 2] as f64]
}

/// Welding key quantum: the soup's diagonal × 1e-7, keys relative to its
/// low corner. Deterministic (sorting, no hashing).
fn weld_frame(tris: &[[f32; 9]]) -> ([f64; 3], f64) {
    let (mut lo, mut hi) = ([f64::MAX; 3], [f64::MIN; 3]);
    for t in tris {
        for k in 0..3 {
            for d in 0..3 {
                lo[d] = lo[d].min(t[3 * k + d] as f64);
                hi[d] = hi[d].max(t[3 * k + d] as f64);
            }
        }
    }
    let diag = ((hi[0] - lo[0]).powi(2) + (hi[1] - lo[1]).powi(2) + (hi[2] - lo[2]).powi(2)).sqrt().max(1e-12);
    (lo, diag * 1e-7)
}

/// Per-corner normals: the angle-weighted mean of the incident triangle
/// normals of the SAME CAD face at the welded vertex (a face boundary is a
/// crease by definition).
pub fn corner_normals(tris: &[[f32; 9]], face: &[u32]) -> Vec<[f64; 3]> {
    let (lo, q) = weld_frame(tris);
    let key = |p: [f64; 3]| -> [i64; 3] { std::array::from_fn(|d| ((p[d] - lo[d]) / q).round() as i64) };
    let mut ent: Vec<([i64; 3], u32, usize)> = Vec::with_capacity(tris.len() * 3);
    let mut tn: Vec<[f64; 3]> = Vec::with_capacity(tris.len());
    let mut ang: Vec<[f64; 3]> = Vec::with_capacity(tris.len());
    for (ti, t) in tris.iter().enumerate() {
        let v: [[f64; 3]; 3] = std::array::from_fn(|k| vert(t, k));
        let e = |a: usize, b: usize| [v[b][0] - v[a][0], v[b][1] - v[a][1], v[b][2] - v[a][2]];
        let cr = cross(e(0, 1), e(0, 2));
        let l = norm(cr);
        tn.push(if l > 0.0 { [cr[0] / l, cr[1] / l, cr[2] / l] } else { [0.0; 3] });
        let angle = |a: usize, b: usize, c: usize| {
            let (x, y) = (e(a, b), e(a, c));
            let (lx, ly) = (norm(x), norm(y));
            if lx > 0.0 && ly > 0.0 {
                (dot(x, y) / (lx * ly)).clamp(-1.0, 1.0).acos()
            } else {
                0.0
            }
        };
        ang.push([angle(0, 1, 2), angle(1, 2, 0), angle(2, 0, 1)]);
        for k in 0..3 {
            ent.push((key(v[k]), face[ti], 3 * ti + k));
        }
    }
    ent.sort_unstable();
    let mut out = vec![[0.0; 3]; tris.len() * 3];
    let mut i = 0;
    while i < ent.len() {
        let mut j = i;
        let mut s = [0.0; 3];
        while j < ent.len() && ent[j].0 == ent[i].0 && ent[j].1 == ent[i].1 {
            let c = ent[j].2;
            let w = ang[c / 3][c % 3];
            for d in 0..3 {
                s[d] += w * tn[c / 3][d];
            }
            j += 1;
        }
        let l = norm(s);
        let n = if l > 0.0 { [s[0] / l, s[1] / l, s[2] / l] } else { [0.0; 3] };
        for e in &ent[i..j] {
            out[e.2] = n;
        }
        i = j;
    }
    out
}

/// Sharp CAD edges: the face pairs whose corner normals differ by more than
/// `acos(crease_cos)` at a shared vertex (a tangent fillet joint is not one),
/// sorted and deduplicated, and per corner whether it sits on such an edge.
pub fn sharp_edges(tris: &[[f32; 9]], face: &[u32], cn: &[[f64; 3]], crease_cos: f64) -> (Vec<(u32, u32)>, Vec<bool>) {
    let (lo, q) = weld_frame(tris);
    let mut ent: Vec<([i64; 3], usize)> = Vec::with_capacity(3 * tris.len());
    for (ti, t) in tris.iter().enumerate() {
        for k in 0..3 {
            let key = std::array::from_fn(|d| ((t[3 * k + d] as f64 - lo[d]) / q).round() as i64);
            ent.push((key, 3 * ti + k));
        }
    }
    ent.sort_unstable();
    let mut pairs = Vec::new();
    let mut crease = vec![false; 3 * tris.len()];
    let mut i = 0;
    while i < ent.len() {
        let mut j = i;
        while j < ent.len() && ent[j].0 == ent[i].0 {
            j += 1;
        }
        for a in i..j {
            for b in (a + 1)..j {
                let (ca, cb) = (ent[a].1, ent[b].1);
                let (fa, fb) = (face[ca / 3], face[cb / 3]);
                if fa != fb && dot(cn[ca], cn[cb]) < crease_cos {
                    pairs.push((fa.min(fb), fa.max(fb)));
                    crease[ca] = true;
                    crease[cb] = true;
                }
            }
        }
        i = j;
    }
    pairs.sort_unstable();
    pairs.dedup();
    (pairs, crease)
}

// ------------------------------------------------------------ the samples

/// Collocation samples on a set of triangles: each cut into m² sub-triangles
/// of edge ≤ h/2, one point per sub-triangle at its centroid, normal blended
/// from the corner normals, weight = sub-area / h². Sorted by the lattice
/// cell holding them, then by position, so every query is deterministic.
struct Samples {
    lat: Lattice,
    key: Vec<u64>,
    p: Vec<[f64; 3]>,
    n: Vec<[f64; 3]>,
    w: Vec<f64>,
    face: Vec<u32>,
}

impl Samples {
    /// `take[i]` selects which local triangles are sampled.
    fn build(lat: Lattice, tris: &[[f32; 9]], face: &[u32], cn: &[[f64; 3]], take: &[bool]) -> Self {
        let h = lat.h;
        let mut samp: Vec<(u64, [f64; 3], [f64; 3], f64, u32)> = Vec::new();
        for (ti, t) in tris.iter().enumerate() {
            if !take[ti] {
                continue;
            }
            let v: [[f64; 3]; 3] = std::array::from_fn(|k| vert(t, k));
            let e = |a: usize, b: usize| [v[b][0] - v[a][0], v[b][1] - v[a][1], v[b][2] - v[a][2]];
            let area = 0.5 * norm(cross(e(0, 1), e(0, 2)));
            if area <= 0.0 {
                continue;
            }
            let emax = norm(e(0, 1)).max(norm(e(1, 2))).max(norm(e(2, 0)));
            let m = ((emax / (0.5 * h)).ceil() as usize).max(1);
            let w = area / (m * m) as f64 / (h * h);
            let mut push = |u: f64, vv: f64| {
                let a = 1.0 - u - vv;
                let q = [
                    a * v[0][0] + u * v[1][0] + vv * v[2][0],
                    a * v[0][1] + u * v[1][1] + vv * v[2][1],
                    a * v[0][2] + u * v[1][2] + vv * v[2][2],
                ];
                let (n0, n1, n2) = (cn[3 * ti], cn[3 * ti + 1], cn[3 * ti + 2]);
                let nb = [
                    a * n0[0] + u * n1[0] + vv * n2[0],
                    a * n0[1] + u * n1[1] + vv * n2[1],
                    a * n0[2] + u * n1[2] + vv * n2[2],
                ];
                let l = norm(nb);
                if l <= 0.0 {
                    return;
                }
                if let Some(k) = lat.key(q) {
                    samp.push((k, q, [nb[0] / l, nb[1] / l, nb[2] / l], w, face[ti]));
                }
            };
            let mf = m as f64;
            for i in 0..m {
                for j in 0..(m - i) {
                    push((i as f64 + 1.0 / 3.0) / mf, (j as f64 + 1.0 / 3.0) / mf);
                    if i + j + 1 < m {
                        push((i as f64 + 2.0 / 3.0) / mf, (j as f64 + 2.0 / 3.0) / mf);
                    }
                }
            }
        }
        samp.sort_by(|a, b| a.0.cmp(&b.0).then(a.1.partial_cmp(&b.1).unwrap()));
        Self {
            lat,
            key: samp.iter().map(|s| s.0).collect(),
            p: samp.iter().map(|s| s.1).collect(),
            n: samp.iter().map(|s| s.2).collect(),
            w: samp.iter().map(|s| s.3).collect(),
            face: samp.iter().map(|s| s.4).collect(),
        }
    }

    /// Samples within `radius` cells of `p` whose normal is within the cone
    /// `cos` of `n`: (sample index, distance in cells), in a fixed order.
    fn near(&self, p: [f64; 3], n: [f64; 3], radius: f64, cos: f64) -> Vec<(usize, f64)> {
        let lat = &self.lat;
        let h = lat.h;
        let fc: [i64; 3] = std::array::from_fn(|d| ((p[d] - lat.origin[d]) / h).floor() as i64);
        let rc = radius.ceil() as i64 + 1;
        let mut out = Vec::new();
        for dz in -rc..=rc {
            for dy in -rc..=rc {
                for dx in -rc..=rc {
                    let (x, y, z) = (fc[0] + dx, fc[1] + dy, fc[2] + dz);
                    if x < 0 || y < 0 || z < 0 || x >= lat.n[0] as i64 || y >= lat.n[1] as i64 || z >= lat.n[2] as i64 {
                        continue;
                    }
                    let k = ((z as usize * lat.n[1] + y as usize) * lat.n[0] + x as usize) as u64;
                    let lo = self.key.partition_point(|&s| s < k);
                    let hi = self.key.partition_point(|&s| s <= k);
                    for s in lo..hi {
                        let q = self.p[s];
                        let d = ((q[0] - p[0]).powi(2) + (q[1] - p[1]).powi(2) + (q[2] - p[2]).powi(2)).sqrt() / h;
                        if d <= radius && dot(self.n[s], n) >= cos {
                            out.push((s, d));
                        }
                    }
                }
            }
        }
        out
    }

    /// Radius of curvature at `p` in cells: the inverse of the largest normal
    /// turn per distance among the samples within 3 cells (≥ ½ cell away).
    /// `skip(face_of_sample)` drops samples (sharp-edge neighbours, or every
    /// other face for a per-face radius). Infinite on a flat neighbourhood.
    fn rho_cells(&self, p: [f64; 3], n: [f64; 3], skip: impl Fn(u32) -> bool) -> f64 {
        let mut kappa: f64 = 0.0;
        for (s, d) in self.near(p, n, 3.0, -1.0) {
            if d < 0.5 || skip(self.face[s]) {
                continue;
            }
            let nq = self.n[s];
            let dn = ((nq[0] - n[0]).powi(2) + (nq[1] - n[1]).powi(2) + (nq[2] - n[2]).powi(2)).sqrt();
            kappa = kappa.max(dn / d);
        }
        if kappa > 0.0 {
            1.0 / kappa
        } else {
            f64::INFINITY
        }
    }
}

// ------------------------------------------------------- the Navier basis

/// Monomials x^a y^b z^c with a+b+c ≤ deg; index 0 = 1, 1..=3 = x, y, z.
fn monomials(deg: u8) -> Vec<[u8; 3]> {
    let mut m = Vec::new();
    for d in 0..=deg {
        for a in (0..=d).rev() {
            for b in (0..=(d - a)).rev() {
                m.push([a, b, d - a - b]);
            }
        }
    }
    m
}

#[inline]
fn mono_eval(e: [u8; 3], x: [f64; 3]) -> f64 {
    x[0].powi(e[0] as i32) * x[1].powi(e[1] as i32) * x[2].powi(e[2] as i32)
}

fn deriv(e: [u8; 3], d: usize) -> Option<(f64, [u8; 3])> {
    if e[d] == 0 {
        return None;
    }
    let mut o = e;
    o[d] -= 1;
    Some((e[d] as f64, o))
}

/// Constant null-space basis of Navier's equation μ∇²u + (λ+μ)∇(∇·u) = 0 for
/// one degree and ν: `z` is row-major (3·nm) × m.
struct UBasis {
    mon: Vec<[u8; 3]>,
    m: usize,
    z: Vec<f64>,
}

impl UBasis {
    fn new(deg: u8, nu: f64) -> Self {
        let mon = monomials(deg);
        let nm = mon.len();
        let nf = 3 * nm;
        let mut rows: Vec<Vec<f64>> = Vec::new();
        if deg >= 2 {
            // μ = 1, λ + μ = 1/(1 − 2ν).
            let lm = 1.0 / (1.0 - 2.0 * nu);
            let out = monomials(deg - 2);
            for i in 0..3 {
                for t in &out {
                    let mut r = vec![0.0; nf];
                    for j in 0..3 {
                        for (k, &e) in mon.iter().enumerate() {
                            let mut c = 0.0;
                            if i == j {
                                for d in 0..3 {
                                    if let Some((c1, e1)) = deriv(e, d) {
                                        if let Some((c2, e2)) = deriv(e1, d) {
                                            if e2 == *t {
                                                c += c1 * c2;
                                            }
                                        }
                                    }
                                }
                            }
                            if let Some((c1, e1)) = deriv(e, j) {
                                if let Some((c2, e2)) = deriv(e1, i) {
                                    if e2 == *t {
                                        c += lm * c1 * c2;
                                    }
                                }
                            }
                            if c != 0.0 {
                                r[j * nm + k] += c;
                            }
                        }
                    }
                    rows.push(r);
                }
            }
        }
        let dotv = |a: &[f64], b: &[f64]| a.iter().zip(b).map(|(x, y)| x * y).sum::<f64>();
        let mut q: Vec<Vec<f64>> = Vec::new();
        for r in rows {
            let mut v = r;
            for _ in 0..2 {
                for b in &q {
                    let d = dotv(&v, b);
                    for (x, y) in v.iter_mut().zip(b) {
                        *x -= d * y;
                    }
                }
            }
            let n = dotv(&v, &v).sqrt();
            if n > 1e-10 {
                q.push(v.into_iter().map(|x| x / n).collect());
            }
        }
        let mut zc: Vec<Vec<f64>> = Vec::new();
        for j in 0..nf {
            let mut v = vec![0.0; nf];
            v[j] = 1.0;
            for _ in 0..2 {
                for b in q.iter().chain(zc.iter()) {
                    let d = dotv(&v, b);
                    for (x, y) in v.iter_mut().zip(b) {
                        *x -= d * y;
                    }
                }
            }
            let n = dotv(&v, &v).sqrt();
            if n > 1e-6 {
                zc.push(v.into_iter().map(|x| x / n).collect());
            }
        }
        let m = zc.len();
        debug_assert_eq!(m + q.len(), nf);
        let mut z = vec![0.0; nf * m];
        for (col, v) in zc.iter().enumerate() {
            for row in 0..nf {
                z[row * m + col] = v[row];
            }
        }
        Self { mon, m, z }
    }
}

fn cholesky(a: &mut [f64], n: usize) -> bool {
    for i in 0..n {
        for j in 0..=i {
            let mut s = a[i * n + j];
            for k in 0..j {
                s -= a[i * n + k] * a[j * n + k];
            }
            if i == j {
                if s <= 1e-300 {
                    return false;
                }
                a[i * n + i] = s.sqrt();
            } else {
                a[i * n + j] = s / a[j * n + j];
            }
        }
    }
    true
}

fn chol_solve(l: &[f64], n: usize, b: &mut [f64]) {
    for i in 0..n {
        let mut s = b[i];
        for k in 0..i {
            s -= l[i * n + k] * b[k];
        }
        b[i] = s / l[i * n + i];
    }
    for i in (0..n).rev() {
        let mut s = b[i];
        for k in (i + 1)..n {
            s -= l[k * n + i] * b[k];
        }
        b[i] = s / l[i * n + i];
    }
}

// ------------------------------------------------------------- the reader

/// The surface a reading is taken on: a triangle soup, a CAD face (or
/// segmentation patch) per triangle, and which triangles are traction-free
/// (no load, no support) — only those are collocated.
#[derive(Clone, Copy)]
pub struct Surface<'a> {
    pub tris: &'a [[f32; 9]],
    pub face: &'a [u32],
    pub free: &'a [bool],
}

/// A1eq over one solve, built for one set of triangles to evaluate.
pub struct Recovery<'a> {
    g: &'a VoxelGrid,
    u: &'a [f32],
    /// (mean adjacent occupancy)⁴ on active nodes, 0 elsewhere.
    node_w: Vec<f32>,
    e: f64,
    nu: f64,
    p: Params,
    cubic: UBasis,
    quad: UBasis,
    samples: Samples,
    sharp: Vec<(u32, u32)>,
    /// The local surface (context triangles) and its per-corner data.
    loc_tris: Vec<[f32; 9]>,
    loc_face: Vec<u32>,
    loc_free: Vec<bool>,
    cn: Vec<[f64; 3]>,
    crease: Vec<bool>,
    /// Global triangle index → local index, for the triangles to evaluate.
    eval_local: Vec<usize>,
}

/// One recovered corner.
#[derive(Clone, Copy, Debug)]
pub struct Corner {
    /// The recovered stress tensor `[xx, yy, zz, xy, yz, zx]`.
    pub sigma: [f64; 6],
    /// Did the crease rule (quadratic refit) read this corner?
    pub crease: bool,
}

impl<'a> Recovery<'a> {
    /// `eval` lists the triangles of `surf` that will be read. The context
    /// (collocation samples, corner normals, crease detection) is built from
    /// the triangles near them only, so the cost follows the box, not the
    /// part.
    pub fn new(g: &'a VoxelGrid, u: &'a [f32], active: &[bool], e: f64, nu: f64, surf: Surface, eval: &[usize], p: Params) -> Self {
        let h = g.h;
        // Region: the evaluated triangles' bounds ± the sample margin.
        let (mut lo, mut hi) = ([f64::MAX; 3], [f64::MIN; 3]);
        for &i in eval {
            let t = &surf.tris[i];
            for k in 0..3 {
                for d in 0..3 {
                    lo[d] = lo[d].min(t[3 * k + d] as f64);
                    hi[d] = hi[d].max(t[3 * k + d] as f64);
                }
            }
        }
        let margin = SAMPLE_MARGIN_CELLS * h;
        let centroid = |t: &[f32; 9]| -> [f64; 3] {
            std::array::from_fn(|d| (t[d] as f64 + t[3 + d] as f64 + t[6 + d] as f64) / 3.0)
        };
        let in_r1 = |c: [f64; 3]| (0..3).all(|d| c[d] >= lo[d] - margin && c[d] <= hi[d] + margin);
        // Sampled triangles: centroid within R1 (the bench's rule). Their
        // corner normals need every triangle incident to their vertices, so
        // the context reaches one longest edge further.
        let mut lmax = 0f64;
        for t in surf.tris.iter().filter(|t| in_r1(centroid(t))) {
            for (a, b) in [(0, 1), (1, 2), (2, 0)] {
                let (pa, pb) = (vert(t, a), vert(t, b));
                lmax = lmax.max(norm([pb[0] - pa[0], pb[1] - pa[1], pb[2] - pa[2]]));
            }
        }
        let pad = margin + lmax + 1e-9;
        let touches_r2 = |t: &[f32; 9]| {
            (0..3).all(|d| {
                let (a, b, c) = (t[d] as f64, t[3 + d] as f64, t[6 + d] as f64);
                a.max(b).max(c) >= lo[d] - pad && a.min(b).min(c) <= hi[d] + pad
            })
        };
        let mut local_of = vec![usize::MAX; surf.tris.len()];
        let (mut loc_tris, mut loc_face, mut loc_free) = (Vec::new(), Vec::new(), Vec::new());
        if !eval.is_empty() {
            for (i, t) in surf.tris.iter().enumerate() {
                if touches_r2(t) {
                    local_of[i] = loc_tris.len();
                    loc_tris.push(*t);
                    loc_face.push(surf.face[i]);
                    loc_free.push(surf.free[i]);
                }
            }
        }
        let cn = corner_normals(&loc_tris, &loc_face);
        let (sharp, crease) = sharp_edges(&loc_tris, &loc_face, &cn, p.crease_cos);
        let take: Vec<bool> = loc_tris.iter().zip(&loc_free).map(|(t, &f)| f && in_r1(centroid(t))).collect();
        let samples = Samples::build(Lattice::of(g), &loc_tris, &loc_face, &cn, &take);
        // Data weights: every active node, weighted by (mean occupancy of its
        // 8 adjacent cells)⁴ — the cut nodes carry the staircase, so they
        // count, but less.
        let (mx, my, mz) = (g.nx + 1, g.ny + 1, g.nz + 1);
        let mut node_w = vec![0f32; mx * my * mz];
        for k in 0..mz {
            for j in 0..my {
                for i in 0..mx {
                    let n = (k * my + j) * mx + i;
                    if !active[n] {
                        continue;
                    }
                    let mut sum = 0f32;
                    for l in 0..8 {
                        let (cx, cy, cz) = (i as i64 + (l & 1) as i64 - 1, j as i64 + ((l >> 1) & 1) as i64 - 1, k as i64 + ((l >> 2) & 1) as i64 - 1);
                        if cx >= 0 && cy >= 0 && cz >= 0 && cx < g.nx as i64 && cy < g.ny as i64 && cz < g.nz as i64 {
                            sum += g.scale[(cz as usize * g.ny + cy as usize) * g.nx + cx as usize];
                        }
                    }
                    node_w[n] = (sum / 8.0).powi(4);
                }
            }
        }
        Self {
            g,
            u,
            node_w,
            e,
            nu,
            p,
            cubic: UBasis::new(p.deg, nu),
            quad: UBasis::new(p.crease_deg, nu),
            samples,
            sharp,
            loc_tris,
            loc_face,
            loc_free,
            cn,
            crease,
            eval_local: eval.iter().map(|&i| local_of[i]).collect(),
        }
    }

    fn sharp_pair(&self, a: u32, b: u32) -> bool {
        a != b && self.sharp.binary_search(&(a.min(b), a.max(b))).is_ok()
    }

    /// Edge-aware radius of curvature (cells of the read grid) at a point on
    /// CAD face `face`: samples on faces that meet `face` at a sharp edge are
    /// skipped — a crease is not curvature. The §28 gate signal.
    pub fn rho_cells(&self, p: [f64; 3], n: [f64; 3], face: u32) -> f64 {
        self.samples.rho_cells(p, n, |f| self.sharp_pair(face, f))
    }

    /// Corner `k` of evaluated triangle `j` (index into the `eval` list):
    /// (position, corner normal, CAD face, crease flag).
    pub fn corner(&self, j: usize, k: usize) -> ([f64; 3], [f64; 3], u32, bool) {
        let l = self.eval_local[j];
        (vert(&self.loc_tris[l], k), self.cn[3 * l + k], self.loc_face[l], self.crease[3 * l + k])
    }

    /// Recover every corner of the evaluated triangles, in `eval` order.
    /// Each distinct (position, normal, free, face) corner is evaluated once;
    /// `None` where the fit has too little data.
    pub fn read(&self) -> Vec<[Option<Corner>; 3]> {
        self.read_where(|_, _| true)
    }

    /// [`read`] for the corners `want(j, k)` selects only (corner `k` of
    /// evaluated triangle `j`); every other corner comes back `None` unless it
    /// is the same welded corner as a selected one. A selected corner reads
    /// exactly what [`read`] would.
    pub fn read_where(&self, want: impl Fn(usize, usize) -> bool) -> Vec<[Option<Corner>; 3]> {
        type Key = ([u64; 3], [u64; 3], bool, u32);
        let mut pts: Vec<(Key, [f64; 3], [f64; 3], bool, u32, bool)> = Vec::with_capacity(3 * self.eval_local.len());
        for &l in &self.eval_local {
            let t = &self.loc_tris[l];
            for k in 0..3 {
                let p = vert(t, k);
                let n = self.cn[3 * l + k];
                let free = self.loc_free[l];
                let f = self.loc_face[l];
                pts.push(((p.map(f64::to_bits), n.map(f64::to_bits), free, f), p, n, free, f, self.crease[3 * l + k]));
            }
        }
        let mut order: Vec<usize> = (0..pts.len()).collect();
        order.sort_by(|&a, &b| pts[a].0.cmp(&pts[b].0).then(a.cmp(&b)));
        let mut slot = vec![0usize; pts.len()];
        let mut uniq: Vec<usize> = Vec::new();
        for (j, &i) in order.iter().enumerate() {
            if j == 0 || pts[i].0 != pts[order[j - 1]].0 {
                uniq.push(i);
            }
            slot[i] = uniq.len() - 1;
        }
        let mut wanted = vec![false; uniq.len()];
        for (i, &u) in slot.iter().enumerate() {
            if want(i / 3, i % 3) {
                wanted[u] = true;
            }
        }
        let mut vals: Vec<Option<Corner>> = vec![None; uniq.len()];
        crate::par::map_indexed(&mut vals, |u| {
            if !wanted[u] {
                return None;
            }
            let q = &pts[uniq[u]];
            let basis = if q.5 { &self.quad } else { &self.cubic };
            self.eval_face(basis, q.1, q.2, q.3, q.4).map(|sigma| Corner { sigma, crease: q.5 })
        });
        (0..self.eval_local.len()).map(|j| std::array::from_fn(|k| vals[slot[3 * j + k]])).collect()
    }

    /// The reading at one surface point (ring-averaged where the feature is
    /// resolved).
    fn eval_face(&self, b: &UBasis, p: [f64; 3], n: [f64; 3], free: bool, face: u32) -> Option<[f64; 6]> {
        let prm = &self.p;
        if prm.tavg <= 0.0 || (prm.tavg_rho > 0.0 && self.rho_cells(p, n, face) < prm.tavg_rho * prm.tavg) {
            return self.eval_at(b, p, n, free, face);
        }
        let a = if n[0].abs() < 0.9 { [1.0, 0.0, 0.0] } else { [0.0, 1.0, 0.0] };
        let t1 = {
            let d = dot(a, n);
            let v = [a[0] - d * n[0], a[1] - d * n[1], a[2] - d * n[2]];
            let l = norm(v);
            [v[0] / l, v[1] / l, v[2] / l]
        };
        let t2 = cross(n, t1);
        let r = prm.tavg * self.g.h;
        let mut acc = [0.0f64; 6];
        let mut cnt = 0usize;
        for k in 0..7 {
            let q = if k == 0 {
                p
            } else {
                let th = std::f64::consts::PI / 3.0 * (k - 1) as f64;
                let (c, s) = (th.cos() * r, th.sin() * r);
                [p[0] + c * t1[0] + s * t2[0], p[1] + c * t1[1] + s * t2[1], p[2] + c * t1[2] + s * t2[2]]
            };
            if let Some(v) = self.eval_at(b, q, n, free, face) {
                for c in 0..6 {
                    acc[c] += v[c];
                }
                cnt += 1;
            }
        }
        if cnt == 0 {
            return None;
        }
        Some(acc.map(|x| x / cnt as f64))
    }

    fn eval_at(&self, basis: &UBasis, p: [f64; 3], n: [f64; 3], free: bool, face: u32) -> Option<[f64; 6]> {
        let g = self.g;
        let h = g.h;
        let prm = &self.p;
        let (mx, my, mz) = (g.nx + 1, g.ny + 1, g.nz + 1);
        let mon = &basis.mon;
        let nm = mon.len();
        let m = basis.m;
        let z = &basis.z;
        let f: [f64; 3] = std::array::from_fn(|d| (p[d] - g.origin[d]) / h);
        let rho = self.rho_cells(p, n, face);
        let radius = if rho.is_finite() { (prm.adapt * rho).clamp(prm.r_min, prm.radius) } else { prm.radius };
        let sigma = radius / 1.75;
        let r = radius.ceil() as i64 + 1;
        let mut mm = vec![0.0f64; nm * nm];
        let mut bb = vec![0.0f64; 3 * nm];
        let mut wd = 0.0;
        let mut count = 0usize;
        let base: [i64; 3] = std::array::from_fn(|d| f[d].round() as i64);
        let mut pk = vec![0.0f64; nm];
        for dz in -r..=r {
            for dy in -r..=r {
                for dx in -r..=r {
                    let (i, j, k) = (base[0] + dx, base[1] + dy, base[2] + dz);
                    if i < 0 || j < 0 || k < 0 || i >= mx as i64 || j >= my as i64 || k >= mz as i64 {
                        continue;
                    }
                    let nidx = (k as usize * my + j as usize) * mx + i as usize;
                    let x = [i as f64 - f[0], j as f64 - f[1], k as f64 - f[2]];
                    let d = (x[0] * x[0] + x[1] * x[1] + x[2] * x[2]).sqrt();
                    if d > radius {
                        continue;
                    }
                    let w = (-(d / sigma).powi(2)).exp() * self.node_w[nidx] as f64;
                    if w <= 0.0 {
                        continue;
                    }
                    for (q, &e) in mon.iter().enumerate() {
                        pk[q] = mono_eval(e, x);
                    }
                    for a in 0..nm {
                        let wa = w * pk[a];
                        for bq in 0..nm {
                            mm[a * nm + bq] += wa * pk[bq];
                        }
                        for c in 0..3 {
                            bb[c * nm + a] += wa * self.u[3 * nidx + c] as f64;
                        }
                    }
                    wd += w;
                    count += 1;
                }
            }
        }
        if count < m / 3 + 8 {
            return None;
        }
        // Reduced normal equations over the three displacement components.
        let mut hh = vec![0.0f64; m * m];
        let mut gg = vec![0.0f64; m];
        let mut t = vec![0.0f64; nm * m];
        for c in 0..3 {
            for a in 0..nm {
                for col in 0..m {
                    let mut s = 0.0;
                    for bq in 0..nm {
                        s += mm[a * nm + bq] * z[(c * nm + bq) * m + col];
                    }
                    t[a * m + col] = s;
                }
            }
            for i in 0..m {
                for j in 0..m {
                    let mut s = 0.0;
                    for a in 0..nm {
                        s += z[(c * nm + a) * m + i] * t[a * m + j];
                    }
                    hh[i * m + j] += s;
                }
                let mut s = 0.0;
                for a in 0..nm {
                    s += z[(c * nm + a) * m + i] * bb[c * nm + a];
                }
                gg[i] += s;
            }
        }
        // Traction rows: t_i = λ' n_i g_c + δ_ic (g·n) + g_i n_c over (c, k),
        // g = ∂P_k/∂ξ at the sample (μ = 1, λ' = 2ν/(1−2ν)). In ξ units the
        // 1/h of the gradient cancels against the data's length units.
        if prm.beta > 0.0 {
            let lp = 2.0 * self.nu / (1.0 - 2.0 * self.nu);
            let sel = self.samples.near(p, n, radius, prm.colloc_cos);
            let cw = |d: f64| if prm.sigma_c > 0.0 { (-(d / prm.sigma_c).powi(2)).exp() } else { 1.0 };
            let wsum: f64 = sel.iter().map(|&(s, d)| self.samples.w[s] * cw(d)).sum();
            if wsum > 0.0 {
                let scale = prm.beta * wd / wsum;
                let mut gk = vec![[0.0f64; 3]; nm];
                let mut row = vec![0.0f64; m];
                for &(s, d) in &sel {
                    let (q, nq) = (self.samples.p[s], self.samples.n[s]);
                    let x = [(q[0] - p[0]) / h, (q[1] - p[1]) / h, (q[2] - p[2]) / h];
                    for (kk, &e) in mon.iter().enumerate() {
                        gk[kk] = std::array::from_fn(|dd| deriv(e, dd).map_or(0.0, |(c, e1)| c * mono_eval(e1, x)));
                    }
                    let w = scale * self.samples.w[s] * cw(d);
                    for i in 0..3 {
                        row.iter_mut().for_each(|v| *v = 0.0);
                        for c in 0..3 {
                            for kk in 0..nm {
                                let gv = gk[kk];
                                let gn = gv[0] * nq[0] + gv[1] * nq[1] + gv[2] * nq[2];
                                let coef = lp * nq[i] * gv[c] + if i == c { gn } else { 0.0 } + gv[i] * nq[c];
                                if coef == 0.0 {
                                    continue;
                                }
                                let zr = &z[(c * nm + kk) * m..(c * nm + kk + 1) * m];
                                for col in 0..m {
                                    row[col] += coef * zr[col];
                                }
                            }
                        }
                        for a in 0..m {
                            let ra = w * row[a];
                            if ra == 0.0 {
                                continue;
                            }
                            for bq in 0..m {
                                hh[a * m + bq] += ra * row[bq];
                            }
                        }
                    }
                }
            }
        }
        let tr: f64 = (0..m).map(|i| hh[i * m + i]).sum::<f64>() / m as f64;
        for i in 0..m {
            hh[i * m + i] += 1e-10 * tr;
        }
        if !cholesky(&mut hh, m) {
            return None;
        }
        chol_solve(&hh, m, &mut gg);
        // ∂u_c/∂x_d at the point = coefficient of the linear monomial d / h.
        let mut grad = [[0.0f64; 3]; 3];
        for c in 0..3 {
            for d in 0..3 {
                let k = 1 + d;
                let zr = &z[(c * nm + k) * m..(c * nm + k + 1) * m];
                grad[c][d] = zr.iter().zip(&gg).map(|(a, b)| a * b).sum::<f64>() / h;
            }
        }
        let (e, nu) = (self.e, self.nu);
        let lam = e * nu / ((1.0 + nu) * (1.0 - 2.0 * nu));
        let mu = e / (2.0 * (1.0 + nu));
        let tr_e = grad[0][0] + grad[1][1] + grad[2][2];
        let eps = |a: usize, b: usize| 0.5 * (grad[a][b] + grad[b][a]);
        let mut s = [
            lam * tr_e + 2.0 * mu * eps(0, 0),
            lam * tr_e + 2.0 * mu * eps(1, 1),
            lam * tr_e + 2.0 * mu * eps(2, 2),
            2.0 * mu * eps(0, 1),
            2.0 * mu * eps(1, 2),
            2.0 * mu * eps(2, 0),
        ];
        if prm.project && free {
            crate::spr::project_traction(&mut s, n, [0.0; 3]);
        }
        Some(s)
    }
}

/// Smallest radius of curvature (mm) of each CAD face over the triangles
/// `sel`, from the surface alone — no solve (DESIGN §28 dec. 8: the
/// per-face re-tessellation request is priced from this BEFORE the box is
/// solved). Only samples of the SAME face count: this is the face's own
/// curvature, not the turn into a neighbour. `lat` is the lattice the
/// estimate is measured on (the planned box: radius search 3 of its cells).
/// Returns (face, ρ mm) sorted by face; ∞ for a flat face.
pub fn face_radii(tris: &[[f32; 9]], face: &[u32], sel: &[usize], lat: Lattice) -> Vec<(u32, f64)> {
    if sel.is_empty() {
        return Vec::new();
    }
    // Context: the selected triangles plus every triangle sharing a vertex
    // region with them (one longest edge), for complete corner normals.
    let (mut lo, mut hi) = ([f64::MAX; 3], [f64::MIN; 3]);
    let mut lmax = 0f64;
    for &i in sel {
        let t = &tris[i];
        for k in 0..3 {
            for d in 0..3 {
                lo[d] = lo[d].min(t[3 * k + d] as f64);
                hi[d] = hi[d].max(t[3 * k + d] as f64);
            }
        }
        for (a, b) in [(0, 1), (1, 2), (2, 0)] {
            let (pa, pb) = (vert(t, a), vert(t, b));
            lmax = lmax.max(norm([pb[0] - pa[0], pb[1] - pa[1], pb[2] - pa[2]]));
        }
    }
    let pad = 3.0 * lat.h + lmax + 1e-9;
    let mut in_sel = vec![false; tris.len()];
    for &i in sel {
        in_sel[i] = true;
    }
    let (mut lt, mut lf, mut take, mut is_sel) = (Vec::new(), Vec::new(), Vec::new(), Vec::new());
    for (i, t) in tris.iter().enumerate() {
        let near = (0..3).all(|d| {
            let (a, b, c) = (t[d] as f64, t[3 + d] as f64, t[6 + d] as f64);
            a.max(b).max(c) >= lo[d] - pad && a.min(b).min(c) <= hi[d] + pad
        });
        if near {
            lt.push(*t);
            lf.push(face[i]);
            take.push(true);
            is_sel.push(in_sel[i]);
        }
    }
    let cn = corner_normals(&lt, &lf);
    let samples = Samples::build(lat, &lt, &lf, &cn, &take);
    let mut best: std::collections::BTreeMap<u32, f64> = Default::default();
    for (l, t) in lt.iter().enumerate() {
        if !is_sel[l] {
            continue;
        }
        let f = lf[l];
        let e = best.entry(f).or_insert(f64::INFINITY);
        for k in 0..3 {
            let rho = samples.rho_cells(vert(t, k), cn[3 * l + k], |g| g != f) * lat.h;
            *e = e.min(rho);
        }
    }
    best.into_iter().collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Uniform tension + pure bending about z (an exact elastic field,
    /// quadratic in u): σ_xx = E(a + κy), everything else zero. Read on the
    /// free face y = 0 it must come back exactly.
    #[test]
    fn reproduces_tension_plus_bending() {
        let (e, nu, a, k) = (2400.0, 0.3, 1e-3, 2e-4);
        let n = 12;
        let g = VoxelGrid::solid_box(n, n, n, 1.0);
        let (mx, my, mz) = (n + 1, n + 1, n + 1);
        let mut u = vec![0f32; 3 * mx * my * mz];
        for kk in 0..mz {
            for j in 0..my {
                for i in 0..mx {
                    let (x, y, z) = (i as f64, j as f64, kk as f64);
                    let idx = (kk * my + j) * mx + i;
                    u[3 * idx] = (a * x + k * x * y) as f32;
                    u[3 * idx + 1] = (-nu * a * y - 0.5 * k * (x * x + nu * y * y - nu * z * z)) as f32;
                    u[3 * idx + 2] = (-nu * a * z - nu * k * y * z) as f32;
                }
            }
        }
        let active = vec![true; mx * my * mz];
        // The y = 0 face as a fan of small triangles (one CAD face).
        let mut tris = Vec::new();
        for i in 0..12 {
            for j in 0..12 {
                let (x0, x1, z0, z1) = (i as f32, (i + 1) as f32, j as f32, (j + 1) as f32);
                tris.push([x0, 0.0, z0, x1, 0.0, z0, x0, 0.0, z1]);
                tris.push([x1, 0.0, z0, x1, 0.0, z1, x0, 0.0, z1]);
            }
        }
        let face = vec![0u32; tris.len()];
        let free = vec![true; tris.len()];
        let surf = Surface { tris: &tris, face: &face, free: &free };
        let mid: Vec<usize> = (0..tris.len())
            .filter(|&i| {
                let t = &tris[i];
                (0..3).all(|v| t[3 * v] >= 4.0 && t[3 * v] <= 8.0 && t[3 * v + 2] >= 4.0 && t[3 * v + 2] <= 8.0)
            })
            .collect();
        let rec = Recovery::new(&g, &u, &active, e, nu, surf, &mid, Params::default());
        let out = rec.read();
        let mut n_read = 0;
        for c in out.iter().flatten().flatten() {
            n_read += 1;
            let s = c.sigma;
            assert!((s[0] - e * a).abs() < 1e-3 * e * a, "σxx {} vs {}", s[0], e * a);
            for comp in 1..6 {
                assert!(s[comp].abs() < 1e-3 * e * a, "component {comp} = {}", s[comp]);
            }
            assert!(!c.crease);
        }
        assert!(n_read > 20);
        // A flat face has no curvature: the gate signal is infinite.
        let (p, nrm, f, _) = rec.corner(0, 0);
        assert!(rec.rho_cells(p, nrm, f).is_infinite());
    }

    #[test]
    fn navier_null_space_dimension() {
        // Cubic: 60 coefficients, Navier gives 3 × 4 = 12 independent rows.
        assert_eq!(UBasis::new(3, 0.3).m, 48);
        // Quadratic: 30 coefficients, 3 × 1 rows.
        assert_eq!(UBasis::new(2, 0.3).m, 27);
    }

    /// A cube's 90° edges are creases between distinct faces; a tangent
    /// split of one face is not.
    #[test]
    fn creases_are_sharp_face_pairs_only() {
        // Two faces of a cube (x = 0 and y = 0) meeting at the z axis, plus
        // the y = 0 face split into two "CAD faces" along x = 1 (tangent).
        let tris = vec![
            [0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0f32], // x = 0, face 0
            [0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 0.0, 0.0f32], // y = 0, face 1
            [1.0, 0.0, 0.0, 1.0, 0.0, 1.0, 2.0, 0.0, 0.0f32], // y = 0, face 2
        ];
        let face = vec![0u32, 1, 2];
        let cn = corner_normals(&tris, &face);
        let (pairs, crease) = sharp_edges(&tris, &face, &cn, 20f64.to_radians().cos());
        assert_eq!(pairs, vec![(0, 1)]);
        // Origin and (0,0,1) corners of faces 0 and 1 are creases.
        assert!(crease[0] && crease[3]);
        // Face 2 is tangent to face 1: none of its corners is a crease.
        assert!(!crease[6] && !crease[7] && !crease[8]);
    }

    /// The face radius estimator reads a cylinder's radius from a coarse
    /// faceted cylinder (15° facets, like the app's import), and a plane as
    /// flat.
    #[test]
    fn face_radius_of_a_faceted_cylinder() {
        let (r, len, nseg) = (6.0f64, 10.0f64, 24usize);
        let mut tris = Vec::new();
        let mut face = Vec::new();
        let pt = |a: f64, x: f64| [x as f32, (r * a.cos()) as f32, (r * a.sin()) as f32];
        for s in 0..nseg {
            let (a0, a1) = (2.0 * std::f64::consts::PI * s as f64 / nseg as f64, 2.0 * std::f64::consts::PI * (s + 1) as f64 / nseg as f64);
            let (p0, p1, p2, p3) = (pt(a0, 0.0), pt(a1, 0.0), pt(a1, len), pt(a0, len));
            tris.push([p0[0], p0[1], p0[2], p1[0], p1[1], p1[2], p2[0], p2[1], p2[2]]);
            tris.push([p0[0], p0[1], p0[2], p2[0], p2[1], p2[2], p3[0], p3[1], p3[2]]);
            face.push(0);
            face.push(0);
        }
        // A flat cap at x = 0 (face 1), as a fan.
        for s in 0..nseg {
            let (a0, a1) = (2.0 * std::f64::consts::PI * s as f64 / nseg as f64, 2.0 * std::f64::consts::PI * (s + 1) as f64 / nseg as f64);
            let (p0, p1) = (pt(a0, 0.0), pt(a1, 0.0));
            tris.push([0.0, 0.0, 0.0, p1[0], p1[1], p1[2], p0[0], p0[1], p0[2]]);
            face.push(1);
        }
        let sel: Vec<usize> = (0..tris.len()).collect();
        let lat = Lattice { origin: [-1.0, -7.0, -7.0], h: 0.125, n: [100, 112, 112] };
        let radii = face_radii(&tris, &face, &sel, lat);
        assert_eq!(radii.len(), 2);
        let (f0, r0) = radii[0];
        assert_eq!(f0, 0);
        assert!((r0 - r).abs() < 0.05 * r, "cylinder radius {r0}");
        assert!(radii[1].1.is_infinite(), "the cap is flat: {}", radii[1].1);
    }
}

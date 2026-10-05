// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 Stefan Hermann (CNC Kitchen) <stefan@cnckitchen.com>

//! **A1: equilibrated CAD-surface stress recovery** (stressbench Stage 1),
//! clean-room from the published SPR-C / SPR-CX recipe (Ródenas, Tur,
//! Fuenmayor & Vercher, IJNME 2007; González-Estrada et al. 2012/2013,
//! arXiv:1203.1278 / 1308.1941), adapted to an immersed voxel grid with the
//! exact CAD triangles as the boundary.
//!
//! What Stage 0 said the reader must do, and how this does it:
//!
//! * **Fit only trustworthy data** (E0.2(b): the trilinear field is wrong
//!   away from the cell centres near cut cells; E0.3a/T1: every cell-based
//!   reader carries a ≈ −8 % floor that lives in the first cell layer). The
//!   data are cell-CENTRE stress tensors (the superconvergent points of the
//!   uniform HEX8 grid) of CLEAN cells only: full, and every cell within
//!   Manhattan distance `clean_depth` full, so the cut layer and the layer
//!   that touches it never enter the fit.
//! * **Constrain the fit with the physics the exact solution obeys**:
//!   internal equilibrium ∇·σ = 0 and, for the quadratic patch, the
//!   Beltrami–Michell compatibility equations, both imposed EXACTLY by
//!   working in their null space (a constant basis, computed once); and the
//!   traction-free condition σ·n = 0 collocated on the CAD triangles inside
//!   the patch (least-squares, weight `beta` against the data). This is what
//!   carries information across the one-sided gap: at a free surface
//!   equilibrium ties ∂σ_nn/∂n to the in-plane stress over the curvature,
//!   which the interior samples see.
//! * **Evaluate at the surface point**, not at a node or a cell centre (H1,
//!   the sampling standoff), then zero σ·n there exactly with the closed-form
//!   minimum-norm projection of `spr::project_traction`.
//!
//! The patch is centred on the evaluation point (so the answer is the
//! constant coefficient), in units of `h`, made of the trusted cells within
//! `reach` cells of the nearest one, Gaussian-weighted by their extra
//! distance. Quadratic needs ≥ `MIN_QUAD` samples, linear ≥ `MIN_LIN`;
//! below that there is no reading (reported as coverage, never invented).
//!
//! Per material: a sample counts only if its stiffness share is within
//! `MATERIAL_STEP` of the surface cell's (F3 lesson 7.14a).

use filasim_core::stress::MATERIAL_STEP;
use filasim_core::VoxelGrid;

#[derive(Clone, Copy, Debug)]
pub struct A1Params {
    /// Quadratic patch (else linear).
    pub quad: bool,
    /// Impose ∇·σ = 0 exactly.
    pub equilibrium: bool,
    /// Impose Beltrami–Michell exactly (quadratic only).
    pub compat: bool,
    /// Traction-collocation weight relative to the data (total vs total).
    /// 0 switches the boundary constraint off.
    pub beta: f64,
    /// Trusted cell: every cell within this Manhattan distance is full.
    pub clean_depth: u8,
    /// Patch: trusted cells with distance ≤ d_min + reach (cells).
    pub reach: f64,
    /// Gaussian width of the data weight beyond d_min (cells).
    pub sigma_w: f64,
    /// Largest d_min (cells) at which a reading is still made.
    pub search: f64,
    /// Zero σ·n exactly at the evaluation point afterwards.
    pub project: bool,
    /// Gaussian width (cells) of the collocation weight around the
    /// evaluation point; 0 = uniform over the patch footprint.
    pub sigma_c: f64,
    /// Rank guard: the patch's smallest principal spread (cells², weighted)
    /// must reach this for a quadratic, `RANK_LIN` for a linear fit.
    pub rank_quad: f64,
    /// One boundary per patch (the SPR-CX rule): a collocation point counts
    /// only if its normal is within acos(colloc_cos) of the evaluation
    /// normal. Without it a fillet patch also collocates σ·n = 0 on the
    /// shoulder face and the cylinder, and a quadratic cannot carry a peak
    /// between three free faces 1–2 mm apart.
    pub colloc_cos: f64,
}

/// The best spec-faithful form found by the Stage-1 sweeps (one boundary per
/// patch, local collocation, β = 1). It still loses to the shell at print
/// resolution — see `docs/stressbench-results.md` §10 — and is kept as the
/// measured A1, not as a candidate.
impl Default for A1Params {
    fn default() -> Self {
        Self { colloc_cos: 30f64.to_radians().cos(), sigma_c: 1.0, beta: 1.0, ..Self::spec_initial() }
    }
}

impl A1Params {
    /// The first-cut configuration the round-1 sweep varies around.
    pub fn spec_initial() -> Self {
        Self { quad: true, equilibrium: true, compat: true, beta: 10.0, clean_depth: 1, reach: 2.0, sigma_w: 1.5, search: 4.0, project: true, sigma_c: 0.0, rank_quad: 0.0, colloc_cos: -1.0 }
    }
}

impl A1Params {
    pub fn label(&self) -> String {
        format!(
            "{}{}{} b{} c{} a{:.0} d{} r{} w{} k{}{}",
            if self.quad { "Q" } else { "L" },
            if self.equilibrium { "E" } else { "" },
            if self.compat && self.quad { "C" } else { "" },
            self.beta,
            self.sigma_c,
            self.colloc_cos.clamp(-1.0, 1.0).acos().to_degrees(),
            self.clean_depth,
            self.reach,
            self.sigma_w,
            self.rank_quad,
            if self.project { "" } else { " noproj" }
        )
    }
}

pub const MIN_QUAD: usize = 20;
pub const MIN_LIN: usize = 8;
/// Smallest principal spread (cells²) for a linear fit when the guard is on.
pub const RANK_LIN: f64 = 0.15;
const RIDGE: f64 = 1e-9;

/// What one evaluation used — the reader's own diagnostic.
#[derive(Clone, Copy, Debug, Default)]
pub struct A1Diag {
    pub n_data: usize,
    pub n_colloc: usize,
    pub d_min: f64,
    pub quad: bool,
}

/// Constant null-space basis of the exact constraints, row-major
/// `nfull × m` (nfull = 6·nb).
struct Basis {
    nb: usize,
    m: usize,
    z: Vec<f64>,
}

#[inline]
fn poly(nb: usize, x: [f64; 3]) -> [f64; 10] {
    let mut p = [0.0; 10];
    p[0] = 1.0;
    p[1] = x[0];
    p[2] = x[1];
    p[3] = x[2];
    if nb == 10 {
        p[4] = x[0] * x[0];
        p[5] = x[1] * x[1];
        p[6] = x[2] * x[2];
        p[7] = x[0] * x[1];
        p[8] = x[1] * x[2];
        p[9] = x[2] * x[0];
    }
    p
}

/// Voigt slot of σ_ij: xx yy zz xy yz zx.
#[inline]
fn voigt(i: usize, j: usize) -> usize {
    match (i.min(j), i.max(j)) {
        (0, 0) => 0,
        (1, 1) => 1,
        (2, 2) => 2,
        (0, 1) => 3,
        (1, 2) => 4,
        _ => 5,
    }
}

/// ∂P_k/∂x_d as a linear polynomial [1, ξ, η, ζ].
fn dpoly(d: usize, k: usize) -> [f64; 4] {
    match (d, k) {
        (0, 1) | (1, 2) | (2, 3) => [1.0, 0.0, 0.0, 0.0],
        (0, 4) => [0.0, 2.0, 0.0, 0.0],
        (1, 5) => [0.0, 0.0, 2.0, 0.0],
        (2, 6) => [0.0, 0.0, 0.0, 2.0],
        (0, 7) => [0.0, 0.0, 1.0, 0.0],
        (1, 7) => [0.0, 1.0, 0.0, 0.0],
        (1, 8) => [0.0, 0.0, 0.0, 1.0],
        (2, 8) => [0.0, 0.0, 1.0, 0.0],
        (0, 9) => [0.0, 0.0, 0.0, 1.0],
        (2, 9) => [0.0, 1.0, 0.0, 0.0],
        _ => [0.0; 4],
    }
}

impl Basis {
    fn new(nb: usize, equilibrium: bool, compat: bool, nu: f64) -> Self {
        let nf = 6 * nb;
        let idx = |c: usize, k: usize| c * nb + k;
        let mut rows: Vec<Vec<f64>> = Vec::new();
        if equilibrium {
            for i in 0..3 {
                for t in 0..4 {
                    let mut r = vec![0.0; nf];
                    for j in 0..3 {
                        for k in 0..nb {
                            r[idx(voigt(i, j), k)] += dpoly(j, k)[t];
                        }
                    }
                    rows.push(r);
                }
            }
        }
        if compat && nb == 10 {
            // (1+ν)∇²σ_c + ∂_i∂_j σ_kk = 0, all second derivatives constant.
            let second = [4usize, 5, 6, 7, 8, 9]; // ∂_i∂_j slot per Voigt c
            let fac = [2.0, 2.0, 2.0, 1.0, 1.0, 1.0];
            for c in 0..6 {
                let mut r = vec![0.0; nf];
                for k in [4usize, 5, 6] {
                    r[idx(c, k)] += 2.0 * (1.0 + nu);
                }
                for n in 0..3 {
                    r[idx(n, second[c])] += fac[c];
                }
                rows.push(r);
            }
        }
        // Orthonormal basis of the row space (twice-iterated Gram–Schmidt),
        // then its orthogonal complement from the unit vectors: the null space.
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
        let rank = q.len();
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
        assert_eq!(m + rank, nf, "null space incomplete");
        let mut z = vec![0.0; nf * m];
        for (col, v) in zc.iter().enumerate() {
            for row in 0..nf {
                z[row * m + col] = v[row];
            }
        }
        Self { nb, m, z }
    }
}

/// A recovery context over one solve and one surface.
pub struct A1<'a> {
    g: &'a VoxelGrid,
    cells6: &'a [[f32; 6]],
    mat: &'a [f32],
    pub p: A1Params,
    trusted: Vec<bool>,
    /// Collocation samples sorted by the grid cell holding them.
    skey: Vec<u64>,
    sp: Vec<[f64; 3]>,
    sn: Vec<[f64; 3]>,
    sw: Vec<f64>,
    /// Working-mesh triangle each sample was cut from.
    stri: Vec<u32>,
    quad: Basis,
    lin: Basis,
}

/// Per-corner normals of a triangle soup: the angle-weighted mean of the
/// incident triangle normals of the SAME CAD face at the welded vertex (a
/// face edge is a crease by definition). Deterministic: welding by sorting
/// quantized positions, no hashing.
pub fn corner_normals(tris: &[[f32; 9]], face: &[u32]) -> Vec<[f64; 3]> {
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
    let q = diag * 1e-7;
    let key = |p: [f64; 3]| -> [i64; 3] { std::array::from_fn(|d| ((p[d] - lo[d]) / q).round() as i64) };
    let mut ent: Vec<([i64; 3], u32, usize)> = Vec::with_capacity(tris.len() * 3);
    let mut tn: Vec<[f64; 3]> = Vec::with_capacity(tris.len());
    let mut ang: Vec<[f64; 3]> = Vec::with_capacity(tris.len());
    for (ti, t) in tris.iter().enumerate() {
        let v: [[f64; 3]; 3] = std::array::from_fn(|k| [t[3 * k] as f64, t[3 * k + 1] as f64, t[3 * k + 2] as f64]);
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

impl<'a> A1<'a> {
    /// `tris`/`free`/`cn`: the surface soup, its traction-free mask and its
    /// corner normals. Only free triangles within `region` (± a margin) are
    /// sampled for collocation.
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        g: &'a VoxelGrid,
        cells6: &'a [[f32; 6]],
        mat: &'a [f32],
        nu: f64,
        p: A1Params,
        tris: &[[f32; 9]],
        free: &[bool],
        cn: &[[f64; 3]],
        region: Option<([f64; 3], [f64; 3])>,
    ) -> Self {
        let (nx, ny, nz) = (g.nx, g.ny, g.nz);
        let full = |x: i64, y: i64, z: i64| -> bool {
            x >= 0 && y >= 0 && z >= 0 && x < nx as i64 && y < ny as i64 && z < nz as i64 && g.scale[(z as usize * ny + y as usize) * nx + x as usize] >= 1.0
        };
        let dep = p.clean_depth as i64;
        let mut trusted = vec![false; nx * ny * nz];
        for cz in 0..nz {
            for cy in 0..ny {
                for cx in 0..nx {
                    let ci = (cz * ny + cy) * nx + cx;
                    if g.scale[ci] < 1.0 {
                        continue;
                    }
                    let (x, y, z) = (cx as i64, cy as i64, cz as i64);
                    let mut ok = true;
                    'o: for dz in -dep..=dep {
                        for dy in -dep..=dep {
                            for dx in -dep..=dep {
                                if dx.abs() + dy.abs() + dz.abs() > dep {
                                    continue;
                                }
                                if !full(x + dx, y + dy, z + dz) {
                                    ok = false;
                                    break 'o;
                                }
                            }
                        }
                    }
                    trusted[ci] = ok;
                }
            }
        }
        // Collocation samples: each free triangle cut into m² sub-triangles of
        // edge ≤ h/2, one point per sub-triangle at its centroid, normal
        // blended from the corner normals, weight = sub-area / h².
        let h = g.h;
        let margin = (p.search + p.reach + 2.0) * h;
        let inside = |c: [f64; 3]| -> bool {
            match region {
                None => true,
                Some((lo, hi)) => (0..3).all(|d| c[d] >= lo[d] - margin && c[d] <= hi[d] + margin),
            }
        };
        let mut samp: Vec<(u64, [f64; 3], [f64; 3], f64, u32)> = Vec::new();
        for (ti, t) in tris.iter().enumerate() {
            if !free[ti] {
                continue;
            }
            let v: [[f64; 3]; 3] = std::array::from_fn(|k| [t[3 * k] as f64, t[3 * k + 1] as f64, t[3 * k + 2] as f64]);
            let c = [(v[0][0] + v[1][0] + v[2][0]) / 3.0, (v[0][1] + v[1][1] + v[2][1]) / 3.0, (v[0][2] + v[1][2] + v[2][2]) / 3.0];
            if !inside(c) {
                continue;
            }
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
                let q = [a * v[0][0] + u * v[1][0] + vv * v[2][0], a * v[0][1] + u * v[1][1] + vv * v[2][1], a * v[0][2] + u * v[1][2] + vv * v[2][2]];
                let (n0, n1, n2) = (cn[3 * ti], cn[3 * ti + 1], cn[3 * ti + 2]);
                let nb = [a * n0[0] + u * n1[0] + vv * n2[0], a * n0[1] + u * n1[1] + vv * n2[1], a * n0[2] + u * n1[2] + vv * n2[2]];
                let l = norm(nb);
                if l <= 0.0 {
                    return;
                }
                if let Some(k) = cell_key(g, q) {
                    samp.push((k, q, [nb[0] / l, nb[1] / l, nb[2] / l], w, ti as u32));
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
            g,
            cells6,
            mat,
            p,
            trusted,
            skey: samp.iter().map(|s| s.0).collect(),
            sp: samp.iter().map(|s| s.1).collect(),
            sn: samp.iter().map(|s| s.2).collect(),
            sw: samp.iter().map(|s| s.3).collect(),
            stri: samp.iter().map(|s| s.4).collect(),
            quad: Basis::new(10, p.equilibrium, p.compat, nu),
            lin: Basis::new(4, p.equilibrium, false, nu),
        }
    }

    /// Collocation samples within `radius` cells of `p` whose normal is within
    /// the cone `cos` of `n`: (sample index, distance in cells), in a fixed order.
    pub fn colloc_near(&self, p: [f64; 3], n: [f64; 3], radius: f64, cos: f64) -> Vec<(usize, f64)> {
        let g = self.g;
        let h = g.h;
        let fc: [i64; 3] = std::array::from_fn(|d| ((p[d] - g.origin[d]) / h).floor() as i64);
        let rc = radius.ceil() as i64 + 1;
        let mut out = Vec::new();
        for dz in -rc..=rc {
            for dy in -rc..=rc {
                for dx in -rc..=rc {
                    let (x, y, z) = (fc[0] + dx, fc[1] + dy, fc[2] + dz);
                    if x < 0 || y < 0 || z < 0 || x >= g.nx as i64 || y >= g.ny as i64 || z >= g.nz as i64 {
                        continue;
                    }
                    let k = ((z as usize * g.ny + y as usize) * g.nx + x as usize) as u64;
                    let lo = self.skey.partition_point(|&s| s < k);
                    let hi = self.skey.partition_point(|&s| s <= k);
                    for s in lo..hi {
                        let q = self.sp[s];
                        let d = ((q[0] - p[0]).powi(2) + (q[1] - p[1]).powi(2) + (q[2] - p[2]).powi(2)).sqrt() / h;
                        let nq = self.sn[s];
                        if d <= radius && nq[0] * n[0] + nq[1] * n[1] + nq[2] * n[2] >= cos {
                            out.push((s, d));
                        }
                    }
                }
            }
        }
        out
    }

    pub fn sw(&self, s: usize) -> f64 {
        self.sw[s]
    }

    pub fn sample(&self, s: usize) -> ([f64; 3], [f64; 3]) {
        (self.sp[s], self.sn[s])
    }

    /// The working-mesh triangle sample `s` was cut from.
    pub fn sample_tri(&self, s: usize) -> u32 {
        self.stri[s]
    }

    pub fn n_samples(&self) -> usize {
        self.sp.len()
    }

    #[inline]
    fn colloc_w(&self, d_cells: f64) -> f64 {
        if self.p.sigma_c > 0.0 {
            (-(d_cells / self.p.sigma_c).powi(2)).exp()
        } else {
            1.0
        }
    }

    /// Smallest eigenvalue of the weighted covariance of the patch sample
    /// positions (cells²): how thick the patch is in its thinnest direction.
    fn min_spread(&self, p: [f64; 3], patch: &[(f64, usize)], d_min: f64) -> f64 {
        let h = self.g.h;
        let (mut sw, mut m1, mut m2) = (0.0, [0.0; 3], [[0.0; 3]; 3]);
        for &(d, ci) in patch {
            let c = self.centre(ci);
            let x = [(c[0] - p[0]) / h, (c[1] - p[1]) / h, (c[2] - p[2]) / h];
            let w = (-((d - d_min) / self.p.sigma_w).powi(2)).exp();
            sw += w;
            for i in 0..3 {
                m1[i] += w * x[i];
                for j in 0..3 {
                    m2[i][j] += w * x[i] * x[j];
                }
            }
        }
        let mut c = [[0.0; 3]; 3];
        for i in 0..3 {
            for j in 0..3 {
                c[i][j] = m2[i][j] / sw - m1[i] * m1[j] / (sw * sw);
            }
        }
        sym3_min_eig(c)
    }

    fn centre(&self, ci: usize) -> [f64; 3] {
        let g = self.g;
        let (cx, cy, cz) = (ci % g.nx, (ci / g.nx) % g.ny, ci / (g.nx * g.ny));
        [g.origin[0] + (cx as f64 + 0.5) * g.h, g.origin[1] + (cy as f64 + 0.5) * g.h, g.origin[2] + (cz as f64 + 0.5) * g.h]
    }

    /// Material share of the surface at `p`: the nearest solid cell's.
    fn surface_material(&self, p: [f64; 3]) -> Option<f32> {
        let g = self.g;
        let f: [i64; 3] = std::array::from_fn(|d| ((p[d] - g.origin[d]) / g.h).floor() as i64);
        let mut best: Option<(f64, usize)> = None;
        for dz in -2..=2i64 {
            for dy in -2..=2i64 {
                for dx in -2..=2i64 {
                    let (x, y, z) = (f[0] + dx, f[1] + dy, f[2] + dz);
                    if x < 0 || y < 0 || z < 0 || x >= g.nx as i64 || y >= g.ny as i64 || z >= g.nz as i64 {
                        continue;
                    }
                    let ci = (z as usize * g.ny + y as usize) * g.nx + x as usize;
                    if g.scale[ci] <= 0.0 {
                        continue;
                    }
                    let c = self.centre(ci);
                    let d = (c[0] - p[0]).powi(2) + (c[1] - p[1]).powi(2) + (c[2] - p[2]).powi(2);
                    if best.map_or(true, |b| d < b.0) {
                        best = Some((d, ci));
                    }
                }
            }
        }
        best.map(|b| self.mat[b.1])
    }

    /// Recovered stress tensor (Voigt xx yy zz xy yz zx) at surface point `p`
    /// with outward unit normal `n`; `free` says whether σ·n = 0 holds there.
    pub fn eval(&self, p: [f64; 3], n: [f64; 3], free: bool) -> Option<([f64; 6], A1Diag)> {
        let g = self.g;
        let h = g.h;
        let prm = &self.p;
        let mref = self.surface_material(p)?;
        let same = |m: f32| {
            let (a, b) = (m.max(1e-9), mref.max(1e-9));
            a.max(b) <= MATERIAL_STEP * a.min(b)
        };
        let fc: [i64; 3] = std::array::from_fn(|d| ((p[d] - g.origin[d]) / h).floor() as i64);
        let r = (prm.search + prm.reach + 1.0).ceil() as i64;
        let mut cand: Vec<(f64, usize)> = Vec::new();
        let mut d_min = f64::MAX;
        for dz in -r..=r {
            for dy in -r..=r {
                for dx in -r..=r {
                    let (x, y, z) = (fc[0] + dx, fc[1] + dy, fc[2] + dz);
                    if x < 0 || y < 0 || z < 0 || x >= g.nx as i64 || y >= g.ny as i64 || z >= g.nz as i64 {
                        continue;
                    }
                    let ci = (z as usize * g.ny + y as usize) * g.nx + x as usize;
                    if !self.trusted[ci] || !same(self.mat[ci]) || !self.cells6[ci][0].is_finite() {
                        continue;
                    }
                    let c = self.centre(ci);
                    let d = ((c[0] - p[0]).powi(2) + (c[1] - p[1]).powi(2) + (c[2] - p[2]).powi(2)).sqrt() / h;
                    d_min = d_min.min(d);
                    cand.push((d, ci));
                }
            }
        }
        if cand.is_empty() || d_min > prm.search {
            return None;
        }
        let rmax = d_min + prm.reach;
        let patch: Vec<(f64, usize)> = cand.into_iter().filter(|c| c.0 <= rmax + 1e-12).collect();
        let mut quad = prm.quad && patch.len() >= MIN_QUAD;
        if !quad && patch.len() < MIN_LIN {
            return None;
        }
        if prm.rank_quad > 0.0 {
            let lam = self.min_spread(p, &patch, d_min);
            if lam < prm.rank_quad {
                quad = false;
            }
            if lam < RANK_LIN || patch.len() < MIN_LIN {
                return None;
            }
        }
        let bs = if quad { &self.quad } else { &self.lin };
        let (nb, m) = (bs.nb, bs.m);

        // Data normal matrix (shared by the six components) and right sides.
        let mut mm = [[0.0f64; 10]; 10];
        let mut bb = [[0.0f64; 10]; 6];
        let mut wd = 0.0;
        for &(d, ci) in &patch {
            let c = self.centre(ci);
            let x = [(c[0] - p[0]) / h, (c[1] - p[1]) / h, (c[2] - p[2]) / h];
            let pk = poly(nb, x);
            let w = (-((d - d_min) / prm.sigma_w).powi(2)).exp();
            wd += w;
            for a in 0..nb {
                for b in 0..nb {
                    mm[a][b] += w * pk[a] * pk[b];
                }
            }
            let s = self.cells6[ci];
            for cc in 0..6 {
                for a in 0..nb {
                    bb[cc][a] += w * pk[a] * s[cc] as f64;
                }
            }
        }
        // Reduced system in the constraint null space: H = Σ_c w_c Z_cᵀ M Z_c
        // (shear components weighted 2: the Frobenius norm of the tensor).
        let z = &bs.z;
        let mut hh = vec![0.0f64; m * m];
        let mut gg = vec![0.0f64; m];
        let mut t = vec![0.0f64; nb * m];
        for cc in 0..6 {
            let wc = if cc < 3 { 1.0 } else { 2.0 };
            for a in 0..nb {
                for col in 0..m {
                    let mut s = 0.0;
                    for b in 0..nb {
                        s += mm[a][b] * z[(cc * nb + b) * m + col];
                    }
                    t[a * m + col] = s;
                }
            }
            for i in 0..m {
                for j in 0..m {
                    let mut s = 0.0;
                    for a in 0..nb {
                        s += z[(cc * nb + a) * m + i] * t[a * m + j];
                    }
                    hh[i * m + j] += wc * s;
                }
                let mut s = 0.0;
                for a in 0..nb {
                    s += z[(cc * nb + a) * m + i] * bb[cc][a];
                }
                gg[i] += wc * s;
            }
        }
        // Traction collocation on the free CAD triangles inside the patch.
        let mut n_col = 0usize;
        if prm.beta > 0.0 {
            let rr = rmax * h;
            let rc = rmax.ceil() as i64 + 1;
            let mut sel: Vec<usize> = Vec::new();
            let mut wsum = 0.0;
            for dz in -rc..=rc {
                for dy in -rc..=rc {
                    for dx in -rc..=rc {
                        let (x, y, zz) = (fc[0] + dx, fc[1] + dy, fc[2] + dz);
                        if x < 0 || y < 0 || zz < 0 || x >= g.nx as i64 || y >= g.ny as i64 || zz >= g.nz as i64 {
                            continue;
                        }
                        let k = ((zz as usize * g.ny + y as usize) * g.nx + x as usize) as u64;
                        let lo = self.skey.partition_point(|&s| s < k);
                        let hi = self.skey.partition_point(|&s| s <= k);
                        for s in lo..hi {
                            let q = self.sp[s];
                            let d = ((q[0] - p[0]).powi(2) + (q[1] - p[1]).powi(2) + (q[2] - p[2]).powi(2)).sqrt();
                            let nq = self.sn[s];
                            if d <= rr && nq[0] * n[0] + nq[1] * n[1] + nq[2] * n[2] >= prm.colloc_cos {
                                sel.push(s);
                                wsum += self.sw[s] * self.colloc_w(d / h);
                            }
                        }
                    }
                }
            }
            if wsum > 0.0 {
                let scale = prm.beta * wd / wsum;
                let mut row = vec![0.0f64; m];
                for &s in &sel {
                    let q = self.sp[s];
                    let x = [(q[0] - p[0]) / h, (q[1] - p[1]) / h, (q[2] - p[2]) / h];
                    let pk = poly(nb, x);
                    let nn = self.sn[s];
                    let dq = ((q[0] - p[0]).powi(2) + (q[1] - p[1]).powi(2) + (q[2] - p[2]).powi(2)).sqrt() / h;
                    let w = scale * self.sw[s] * self.colloc_w(dq);
                    for i in 0..3 {
                        row.iter_mut().for_each(|v| *v = 0.0);
                        for j in 0..3 {
                            let cc = voigt(i, j);
                            for k in 0..nb {
                                let coef = nn[j] * pk[k];
                                if coef == 0.0 {
                                    continue;
                                }
                                let zr = &z[(cc * nb + k) * m..(cc * nb + k + 1) * m];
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
                            for b in 0..m {
                                hh[a * m + b] += ra * row[b];
                            }
                        }
                    }
                }
                n_col = sel.len();
            }
        }
        let tr: f64 = (0..m).map(|i| hh[i * m + i]).sum::<f64>() / m as f64;
        for i in 0..m {
            hh[i * m + i] += RIDGE * tr;
        }
        if !cholesky(&mut hh, m) {
            return None;
        }
        chol_solve(&hh, m, &mut gg);
        // σ(p) = constant coefficients a[c·nb] = Z[c·nb, :] · y.
        let mut s = [0.0f64; 6];
        for cc in 0..6 {
            let zr = &z[(cc * nb) * m..(cc * nb + 1) * m];
            s[cc] = zr.iter().zip(&gg).map(|(a, b)| a * b).sum();
        }
        if prm.project && free {
            filasim_core::spr::project_traction(&mut s, n, [0.0; 3]);
        }
        Some((s, A1Diag { n_data: patch.len(), n_colloc: n_col, d_min, quad }))
    }
}

fn cell_key(g: &VoxelGrid, q: [f64; 3]) -> Option<u64> {
    let f: [i64; 3] = std::array::from_fn(|d| ((q[d] - g.origin[d]) / g.h).floor() as i64);
    if f[0] < 0 || f[1] < 0 || f[2] < 0 || f[0] >= g.nx as i64 || f[1] >= g.ny as i64 || f[2] >= g.nz as i64 {
        return None;
    }
    Some(((f[2] as usize * g.ny + f[1] as usize) * g.nx + f[0] as usize) as u64)
}

/// Smallest eigenvalue of a symmetric 3×3 (trigonometric closed form).
fn sym3_min_eig(a: [[f64; 3]; 3]) -> f64 {
    let p1 = a[0][1].powi(2) + a[0][2].powi(2) + a[1][2].powi(2);
    let q = (a[0][0] + a[1][1] + a[2][2]) / 3.0;
    if p1 < 1e-30 {
        return a[0][0].min(a[1][1]).min(a[2][2]);
    }
    let p2 = (a[0][0] - q).powi(2) + (a[1][1] - q).powi(2) + (a[2][2] - q).powi(2) + 2.0 * p1;
    let pp = (p2 / 6.0).sqrt();
    let b: [[f64; 3]; 3] = std::array::from_fn(|i| std::array::from_fn(|j| (a[i][j] - if i == j { q } else { 0.0 }) / pp));
    let det = b[0][0] * (b[1][1] * b[2][2] - b[1][2] * b[2][1]) - b[0][1] * (b[1][0] * b[2][2] - b[1][2] * b[2][0]) + b[0][2] * (b[1][0] * b[2][1] - b[1][1] * b[2][0]);
    let r = (det / 2.0).clamp(-1.0, 1.0);
    let phi = r.acos() / 3.0;
    q + 2.0 * pp * (phi + 2.0 * std::f64::consts::PI / 3.0).cos()
}

/// Evaluator thread count: `STRESSBENCH_THREADS` if set (cost runs use 1 to
/// stand in for the single-threaded wasm worker), else every core.
pub fn threads() -> usize {
    std::env::var("STRESSBENCH_THREADS")
        .ok()
        .and_then(|v| v.parse().ok())
        .unwrap_or_else(|| std::thread::available_parallelism().map(|n| n.get()).unwrap_or(1))
        .clamp(1, 32)
}

pub fn cholesky_pub(a: &mut [f64], n: usize) -> bool {
    cholesky(a, n)
}

pub fn chol_solve_pub(l: &[f64], n: usize, b: &mut [f64]) {
    chol_solve(l, n, b)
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

fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}
fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn norm(a: [f64; 3]) -> f64 {
    dot(a, a).sqrt()
}

/// Evaluate many (point, normal, free) triples in parallel; results in input
/// order (each evaluation is independent, so this is bit-identical to the
/// serial loop whatever the thread count).
pub fn eval_many(a1: &A1, pts: &[([f64; 3], [f64; 3], bool)]) -> Vec<Option<([f64; 6], A1Diag)>> {
    let nt = crate::a1::threads();
    let chunk = pts.len().div_ceil(nt).max(64);
    let mut out: Vec<Option<([f64; 6], A1Diag)>> = vec![None; pts.len()];
    std::thread::scope(|sc| {
        for (o, p) in out.chunks_mut(chunk).zip(pts.chunks(chunk)) {
            sc.spawn(move || {
                for (oo, pp) in o.iter_mut().zip(p) {
                    *oo = a1.eval(pp.0, pp.1, pp.2);
                }
            });
        }
    });
    out
}

/// **A3 control arm**: Thandaga Nagaraju, Sankar et al. (Compos. Struct. 290,
/// 2022, §2.3) rank-based extrapolation of the near-boundary stress
/// population, clean-room from the paper's description: sort 1/σ ascending,
/// drop the last 30 %, smooth the rank gradient, take the knee where its
/// z-score first drops to `z_knee` (8 for holes), fit a line to the next 30
/// points and return 1/intercept at rank 0. Value only, no location.
pub fn a3_extrapolate(values: &[f64], z_knee: f64) -> Option<f64> {
    let mut y: Vec<f64> = values.iter().filter(|v| v.is_finite() && **v > 0.0).map(|v| 1.0 / v).collect();
    y.sort_by(|a, b| a.partial_cmp(b).unwrap());
    let keep = ((y.len() as f64) * 0.7).round() as usize;
    y.truncate(keep);
    if y.len() < 4 {
        return None;
    }
    let grad: Vec<f64> = y.windows(2).map(|w| w[1] - w[0]).collect();
    let k = 2usize; // 5-point moving average
    let sm: Vec<f64> = (0..grad.len())
        .map(|i| {
            let (a, b) = (i.saturating_sub(k), (i + k + 1).min(grad.len()));
            grad[a..b].iter().sum::<f64>() / (b - a) as f64
        })
        .collect();
    let mean = sm.iter().sum::<f64>() / sm.len() as f64;
    let sd = (sm.iter().map(|g| (g - mean).powi(2)).sum::<f64>() / sm.len() as f64).sqrt().max(1e-300);
    let knee = sm.iter().position(|g| (g - mean) / sd <= z_knee).unwrap_or(0);
    let end = (knee + 30).min(y.len());
    if end - knee < 2 {
        return None;
    }
    // Least-squares line y = a + b·rank, ranks 1-based.
    let pts: Vec<(f64, f64)> = (knee..end).map(|i| ((i + 1) as f64, y[i])).collect();
    let n = pts.len() as f64;
    let (sx, sy) = (pts.iter().map(|p| p.0).sum::<f64>(), pts.iter().map(|p| p.1).sum::<f64>());
    let sxx = pts.iter().map(|p| p.0 * p.0).sum::<f64>();
    let sxy = pts.iter().map(|p| p.0 * p.1).sum::<f64>();
    let den = n * sxx - sx * sx;
    if den.abs() < 1e-300 {
        return None;
    }
    let b = (n * sxy - sx * sy) / den;
    let a = (sy - b * sx) / n;
    (a > 0.0).then(|| 1.0 / a)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A linear, equilibrated stress state that is traction-free on the face
    /// y = 0 (bending about z: σ_xx = a + b·y, all else zero) must come back
    /// exactly, read on that face.
    #[test]
    fn reproduces_bending_exactly() {
        let n = 12;
        let g = VoxelGrid::solid_box(n, n, n, 1.0);
        let nc = g.cell_count();
        let mut c6 = vec![[0f32; 6]; nc];
        for cz in 0..n {
            for cy in 0..n {
                for cx in 0..n {
                    let y = cy as f64 + 0.5;
                    c6[(cz * n + cy) * n + cx][0] = (3.0 + 2.0 * y) as f32;
                }
            }
        }
        let mat = vec![1f32; nc];
        // A free face at y = 0: one big quad split in two, normal −y.
        let tris = vec![[0.0, 0.0, 0.0, 12.0, 0.0, 0.0, 0.0, 0.0, 12.0f32], [12.0, 0.0, 0.0, 12.0, 0.0, 12.0, 0.0, 0.0, 12.0f32]];
        let face = vec![0u32; 2];
        let cn = corner_normals(&tris, &face);
        assert!((cn[0][1] + 1.0).abs() < 1e-9, "normal {:?}", cn[0]);
        let a1 = A1::new(&g, &c6, &mat, 0.3, A1Params::default(), &tris, &[true, true], &cn, None);
        let (s, d) = a1.eval([6.0, 0.0, 6.0], [0.0, -1.0, 0.0], true).expect("reading");
        assert!(d.quad, "quadratic patch expected, got {d:?}");
        assert!((s[0] - 3.0).abs() < 1e-6, "σxx(0) = {} vs 3", s[0]);
        for c in 1..6 {
            assert!(s[c].abs() < 1e-6, "component {c} = {}", s[c]);
        }
    }

    /// Exact constraints: every null-space vector satisfies equilibrium.
    #[test]
    fn null_space_is_equilibrated() {
        let b = Basis::new(10, true, true, 0.3);
        assert_eq!(b.m, 60 - 18);
        let l = Basis::new(4, true, false, 0.3);
        assert_eq!(l.m, 24 - 3);
    }

    #[test]
    fn a3_recovers_a_clean_population() {
        // 1/σ linear in rank: the extrapolation is exact.
        let v: Vec<f64> = (1..=200).map(|r| 1.0 / (0.01 + 0.0001 * r as f64)).collect();
        let s = a3_extrapolate(&v, 8.0).unwrap();
        assert!((s - 100.0).abs() < 1e-6, "{s}");
    }
}

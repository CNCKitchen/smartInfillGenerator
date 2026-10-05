// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 Stefan Hermann (CNC Kitchen) <stefan@cnckitchen.com>

//! **A1u: displacement-based equilibrated CAD-surface recovery** — the
//! polynomial-preserving-recovery (PPR, Zhang & Naga 2005) variant of A1.
//!
//! Why a second variant. The stress-based A1 fits CELL-CENTRE stresses, and
//! only clean ones; Stage 1 measured that this data sits ≥ 1.5 cells inside
//! the surface, which at print resolution (2–5 cells per fillet radius) is
//! a whole radius away — no low-order extrapolation from there sees the peak
//! (T8 r/d 0.2: −31 / −19 / −5 % at 2.5 / 5 / 10 c/r). The surface shell does
//! better because it reads DISPLACEMENTS near the surface, and E0.2 measured
//! why that is legitimate: the voxel solution's nodal VALUES are good where
//! its in-cell GRADIENTS near cut cells are not.
//!
//! So this fits a smooth vector polynomial u(x) (degree `deg`, default
//! cubic → quadratic stress) to the nodal displacements around the surface
//! point — values only, never the trilinear in-cell gradients — with
//!
//! * Navier's equation μ∇²u + (λ+μ)∇(∇·u) = 0 imposed EXACTLY (null-space
//!   basis, constant per degree and ν), so the fit is an elastic field;
//! * σ(u)·n = 0 collocated on the free CAD triangles of one boundary (the
//!   normal-cone rule), least-squares with weight `beta` against the data;
//!
//! and differentiates it AT the surface point. Rigid-body modes are in the
//! polynomial space and carry no stress; the data fix them.

use crate::a1::A1;
use filasim_core::VoxelGrid;

#[derive(Clone, Copy, Debug)]
pub struct A1uParams {
    /// Polynomial degree of u (2 or 3).
    pub deg: u8,
    /// Data nodes: 0 = every active node, 1 = all 8 adjacent cells solid,
    /// 2 = all 8 adjacent cells full, 3 = active weighted by (mean adjacent
    /// occupancy)⁴, 4 = touches ≥ 1 full cell, 5 = touches ≥ 1 cell ≥ ½.
    pub nodes: u8,
    /// Patch radius around the evaluation point (cells).
    pub radius: f64,
    /// Gaussian width of the data weight (cells).
    pub sigma: f64,
    /// Impose Navier exactly.
    pub navier: bool,
    /// Traction-collocation weight (total vs total); 0 = off.
    pub beta: f64,
    /// Collocation Gaussian width (cells), 0 = uniform.
    pub sigma_c: f64,
    /// Normal cone for collocation (cos of the half-angle).
    pub colloc_cos: f64,
    /// Exact traction projection at the evaluation point.
    pub project: bool,
    /// Curvature-adaptive patch: radius = clamp(adapt · ρ / h, r_min,
    /// `radius`) cells, ρ the local radius of curvature of the free surface
    /// (largest normal turn per distance among the collocation samples
    /// within 3 cells), Gaussian width radius / 1.75. 0 = fixed `radius`.
    pub adapt: f64,
    pub r_min: f64,
    /// Tangential average: the reading is the mean of the fit at the point
    /// and at 6 points on a ring of this radius (cells) in the tangent plane.
    /// The recovered field carries a per-cell noise of ~2 % (the staircase
    /// pattern of the near-surface nodes); one cell is its correlation
    /// length, so a ring of ¾ cell averages across about two cells. 0 = off.
    pub tavg: f64,
    /// Average only where the ring is small against the feature: local
    /// radius of curvature ≥ `tavg_rho` · ring radius (cells). A ring is a
    /// smoothing kernel; on an under-resolved feature it shaves the peak
    /// (T8 r/d 0.2: −4.7 → −8.3 % at 5 c/r with a fixed ¾-cell ring).
    pub tavg_rho: f64,
}

/// The Stage-1 configuration: locked by the tuning (T1 + T8 r/d 0.2 tension
/// only; every other case held out) — cubic u, nodes weighted by (mean
/// adjacent occupancy)⁴, curvature-adaptive radius 0.3·ρ in [2.5, 4.5]
/// cells, the finalist that never under-reads on the tuning set at ≥ 10
/// cells per feature radius (the unsafe sign) — plus the gated tangential
/// average (see [`A1uParams::locked`]).
impl Default for A1uParams {
    fn default() -> Self {
        Self { tavg: 0.75, tavg_rho: 8.0, ..Self::locked() }
    }
}

impl A1uParams {
    /// The configuration as locked before the held-out runs (no tangential
    /// average). The default adds the post-lock amendment: the ¾-cell
    /// tangential average, gated to features resolved by ≥ 8 rings (ρ ≥ 6
    /// cells), which halves the max-over-noise drift on finely tessellated
    /// surfaces (T7syn +8.5 → +5.1 % at 8 c/r) without shaving
    /// under-resolved peaks.
    pub fn locked() -> Self {
        Self { nodes: 3, adapt: 0.3, radius: 4.5, ..Self::initial() }
    }

    /// The first-cut configuration the tuning rounds vary around.
    pub fn initial() -> Self {
        Self { deg: 3, nodes: 0, radius: 2.5, sigma: 1.5, navier: true, beta: 1.0, sigma_c: 1.0, colloc_cos: 30f64.to_radians().cos(), project: true, adapt: 0.0, r_min: 2.5, tavg: 0.0, tavg_rho: 0.0 }
    }
}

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

/// Constant null-space basis of Navier's equation for one degree and ν,
/// row-major (3·nm) × m.
pub struct UBasis {
    mon: Vec<[u8; 3]>,
    m: usize,
    z: Vec<f64>,
}

impl UBasis {
    pub fn new(deg: u8, navier: bool, nu: f64) -> Self {
        let mon = monomials(deg);
        let nm = mon.len();
        let nf = 3 * nm;
        let idx_of = |e: [u8; 3]| mon.iter().position(|&x| x == e);
        let mut rows: Vec<Vec<f64>> = Vec::new();
        if navier && deg >= 2 {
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
                    let _ = idx_of;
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
        assert_eq!(m + q.len(), nf);
        let mut z = vec![0.0; nf * m];
        for (col, v) in zc.iter().enumerate() {
            for row in 0..nf {
                z[row * m + col] = v[row];
            }
        }
        Self { mon, m, z }
    }
}

/// Sharp-edge knowledge for the edge-aware curvature estimate (Stage 1.5):
/// the CAD face of every collocation sample and the face pairs that meet at
/// a sharp edge (corner normals > 20° apart at a shared vertex), sorted.
pub struct EdgeInfo {
    pub sample_face: Vec<u32>,
    pub sharp: Vec<(u32, u32)>,
}

impl EdgeInfo {
    fn sharp_pair(&self, a: u32, b: u32) -> bool {
        a != b && self.sharp.binary_search(&(a.min(b), a.max(b))).is_ok()
    }
}

/// The displacement-based evaluator over one solve.
pub struct A1u<'a> {
    pub ctx: &'a A1<'a>,
    g: &'a VoxelGrid,
    u: &'a [f32],
    ok_node: Vec<bool>,
    node_w: Vec<f32>,
    basis: UBasis,
    e: f64,
    nu: f64,
    pub p: A1uParams,
    /// `Some` = edge-aware curvature (samples across a sharp edge are not
    /// curvature); `None` = the Stage-1 estimate.
    pub edges: Option<EdgeInfo>,
}

impl<'a> A1u<'a> {
    pub fn new(ctx: &'a A1<'a>, g: &'a VoxelGrid, u: &'a [f32], active: &[bool], e: f64, nu: f64, p: A1uParams) -> Self {
        let (mx, my, mz) = (g.nx + 1, g.ny + 1, g.nz + 1);
        let mut ok_node = vec![false; mx * my * mz];
        let mut node_w = vec![1f32; mx * my * mz];
        for k in 0..mz {
            for j in 0..my {
                for i in 0..mx {
                    let n = (k * my + j) * mx + i;
                    if !active[n] {
                        continue;
                    }
                    let occ = |dx: i64, dy: i64, dz: i64| -> f32 {
                        let (cx, cy, cz) = (i as i64 + dx - 1, j as i64 + dy - 1, k as i64 + dz - 1);
                        if cx < 0 || cy < 0 || cz < 0 || cx >= g.nx as i64 || cy >= g.ny as i64 || cz >= g.nz as i64 {
                            0.0
                        } else {
                            g.scale[(cz as usize * g.ny + cy as usize) * g.nx + cx as usize]
                        }
                    };
                    let all8: Vec<f32> = (0..8).map(|l| occ(l & 1, (l >> 1) & 1, (l >> 2) & 1)).collect();
                    ok_node[n] = match p.nodes {
                        0 => true,
                        3 => {
                            let mean = all8.iter().sum::<f32>() / 8.0;
                            node_w[n] = mean.powi(4);
                            true
                        }
                        4 => all8.iter().any(|&s| s >= 1.0),
                        5 => all8.iter().any(|&s| s >= 0.5),
                        mode => {
                            let mut all = true;
                            for dz in 0..2 {
                                for dy in 0..2 {
                                    for dx in 0..2 {
                                        let (cx, cy, cz) = (i as i64 + dx - 1, j as i64 + dy - 1, k as i64 + dz - 1);
                                        let s = if cx < 0 || cy < 0 || cz < 0 || cx >= g.nx as i64 || cy >= g.ny as i64 || cz >= g.nz as i64 {
                                            0.0
                                        } else {
                                            g.scale[(cz as usize * g.ny + cy as usize) * g.nx + cx as usize]
                                        };
                                        if (mode == 1 && s <= 0.0) || (mode >= 2 && s < 1.0) {
                                            all = false;
                                        }
                                    }
                                }
                            }
                            all
                        }
                    };
                }
            }
        }
        Self { ctx, g, u, ok_node, node_w, basis: UBasis::new(p.deg, p.navier, nu), e, nu, p, edges: None }
    }

    /// Local radius of curvature of the free surface at `p`, in cells: the
    /// inverse of the largest normal turn per distance among the collocation
    /// samples within 3 cells (any face — a nearby crease counts as tight).
    /// Infinite on a flat neighbourhood.
    pub fn rho_cells(&self, p: [f64; 3], n: [f64; 3]) -> f64 {
        self.rho_cells_face(p, n, None)
    }

    /// [`rho_cells`] for a point on CAD face `face`: with [`EdgeInfo`], the
    /// samples on faces meeting `face` at a sharp edge are skipped — a crease
    /// is not curvature, and counting it pins the patch at `r_min`.
    pub fn rho_cells_face(&self, p: [f64; 3], n: [f64; 3], face: Option<u32>) -> f64 {
        let mut kappa: f64 = 0.0;
        for (s, d) in self.ctx.colloc_near(p, n, 3.0, -1.0) {
            if d < 0.5 {
                continue;
            }
            if let (Some(f), Some(e)) = (face, &self.edges) {
                if e.sharp_pair(f, e.sample_face[s]) {
                    continue;
                }
            }
            let (_, nq) = self.ctx.sample(s);
            let dn = ((nq[0] - n[0]).powi(2) + (nq[1] - n[1]).powi(2) + (nq[2] - n[2]).powi(2)).sqrt();
            kappa = kappa.max(dn / d);
        }
        if kappa > 0.0 {
            1.0 / kappa
        } else {
            f64::INFINITY
        }
    }

    pub fn eval(&self, p: [f64; 3], n: [f64; 3], free: bool) -> Option<[f64; 6]> {
        self.eval_face(p, n, free, None)
    }

    /// [`eval`] at a point on CAD face `face` (used by the edge-aware
    /// curvature estimate; `None` = the Stage-1 behaviour).
    pub fn eval_face(&self, p: [f64; 3], n: [f64; 3], free: bool, face: Option<u32>) -> Option<[f64; 6]> {
        if self.p.tavg <= 0.0 || (self.p.tavg_rho > 0.0 && self.rho_cells_face(p, n, face) < self.p.tavg_rho * self.p.tavg) {
            return self.eval_at(p, n, free, face);
        }
        // Tangent basis of n.
        let a = if n[0].abs() < 0.9 { [1.0, 0.0, 0.0] } else { [0.0, 1.0, 0.0] };
        let t1 = {
            let d = a[0] * n[0] + a[1] * n[1] + a[2] * n[2];
            let v = [a[0] - d * n[0], a[1] - d * n[1], a[2] - d * n[2]];
            let l = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
            [v[0] / l, v[1] / l, v[2] / l]
        };
        let t2 = [n[1] * t1[2] - n[2] * t1[1], n[2] * t1[0] - n[0] * t1[2], n[0] * t1[1] - n[1] * t1[0]];
        let r = self.p.tavg * self.g.h;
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
            if let Some(v) = self.eval_at(q, n, free, face) {
                for c in 0..6 {
                    acc[c] += v[c];
                }
                cnt += 1;
            }
        }
        // The centre must read; a ring point that cannot is simply skipped.
        if cnt == 0 {
            return None;
        }
        Some(acc.map(|x| x / cnt as f64))
    }

    fn eval_at(&self, p: [f64; 3], n: [f64; 3], free: bool, face: Option<u32>) -> Option<[f64; 6]> {
        let g = self.g;
        let h = g.h;
        let prm = &self.p;
        let (mx, my, mz) = (g.nx + 1, g.ny + 1, g.nz + 1);
        let mon = &self.basis.mon;
        let nm = mon.len();
        let m = self.basis.m;
        let z = &self.basis.z;
        let f: [f64; 3] = std::array::from_fn(|d| (p[d] - g.origin[d]) / h);
        let rho = self.rho_cells_face(p, n, face);
        let (radius, sigma) = if prm.adapt > 0.0 {
            let rad = if rho.is_finite() { (prm.adapt * rho).clamp(prm.r_min, prm.radius) } else { prm.radius };
            (rad, rad / 1.75)
        } else {
            (prm.radius, prm.sigma)
        };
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
                    if !self.ok_node[nidx] {
                        continue;
                    }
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
                        for b in 0..nm {
                            mm[a * nm + b] += wa * pk[b];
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
        let need = m / 3 + 8;
        if count < need {
            return None;
        }
        // Reduced normal equations, three displacement components.
        let mut hh = vec![0.0f64; m * m];
        let mut gg = vec![0.0f64; m];
        let mut t = vec![0.0f64; nm * m];
        for c in 0..3 {
            for a in 0..nm {
                for col in 0..m {
                    let mut s = 0.0;
                    for b in 0..nm {
                        s += mm[a * nm + b] * z[(c * nm + b) * m + col];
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
        // g = ∂P_k/∂ξ at the point (μ = 1, λ' = λ/μ = 2ν/(1−2ν)). In ξ units
        // the 1/h of the gradient cancels against the data's length units.
        if prm.beta > 0.0 {
            let lp = 2.0 * self.nu / (1.0 - 2.0 * self.nu);
            let sel = self.ctx.colloc_near(p, n, radius, prm.colloc_cos);
            let cw = |d: f64| if prm.sigma_c > 0.0 { (-(d / prm.sigma_c).powi(2)).exp() } else { 1.0 };
            let wsum: f64 = sel.iter().map(|&(s, d)| self.ctx.sw(s) * cw(d)).sum();
            if wsum > 0.0 {
                let scale = prm.beta * wd / wsum;
                let mut gk = vec![[0.0f64; 3]; nm];
                let mut row = vec![0.0f64; m];
                for &(s, d) in &sel {
                    let (q, nq) = self.ctx.sample(s);
                    let x = [(q[0] - p[0]) / h, (q[1] - p[1]) / h, (q[2] - p[2]) / h];
                    for (kk, &e) in mon.iter().enumerate() {
                        gk[kk] = std::array::from_fn(|dd| deriv(e, dd).map_or(0.0, |(c, e1)| c * mono_eval(e1, x)));
                    }
                    let w = scale * self.ctx.sw(s) * cw(d);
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
                            for b in 0..m {
                                hh[a * m + b] += ra * row[b];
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
        if !crate::a1::cholesky_pub(&mut hh, m) {
            return None;
        }
        crate::a1::chol_solve_pub(&hh, m, &mut gg);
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
            filasim_core::spr::project_traction(&mut s, n, [0.0; 3]);
        }
        Some(s)
    }
}

/// Parallel evaluation, input order kept (bit-identical to the serial loop).
/// [`eval_many`] with the CAD face of every point (edge-aware evaluators).
pub fn eval_many_face(a: &A1u, pts: &[([f64; 3], [f64; 3], bool)], faces: &[u32]) -> Vec<Option<[f64; 6]>> {
    let nt = crate::a1::threads();
    let chunk = pts.len().div_ceil(nt).max(64);
    let mut out: Vec<Option<[f64; 6]>> = vec![None; pts.len()];
    std::thread::scope(|sc| {
        for ((o, p), fc) in out.chunks_mut(chunk).zip(pts.chunks(chunk)).zip(faces.chunks(chunk)) {
            sc.spawn(move || {
                for ((oo, pp), &ff) in o.iter_mut().zip(p).zip(fc) {
                    *oo = a.eval_face(pp.0, pp.1, pp.2, Some(ff));
                }
            });
        }
    });
    out
}

pub fn eval_many(a: &A1u, pts: &[([f64; 3], [f64; 3], bool)]) -> Vec<Option<[f64; 6]>> {
    let nt = crate::a1::threads();
    let chunk = pts.len().div_ceil(nt).max(64);
    let mut out: Vec<Option<[f64; 6]>> = vec![None; pts.len()];
    std::thread::scope(|sc| {
        for (o, p) in out.chunks_mut(chunk).zip(pts.chunks(chunk)) {
            sc.spawn(move || {
                for (oo, pp) in o.iter_mut().zip(p) {
                    *oo = a.eval(pp.0, pp.1, pp.2);
                }
            });
        }
    });
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Uniform tension + pure bending about z (an exact 3-D elastic field,
    /// quadratic in u): σ_xx = E(a + κy), everything else zero. Read on the
    /// free face y = 0 it must come back exactly, and the parallel evaluator
    /// must match the serial loop bit for bit.
    #[test]
    fn reproduces_tension_plus_bending_and_is_deterministic() {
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
        let c6 = vec![[0f32; 6]; g.cell_count()];
        let mat = vec![1f32; g.cell_count()];
        let tris = vec![[0.0, 0.0, 0.0, 12.0, 0.0, 0.0, 0.0, 0.0, 12.0f32], [12.0, 0.0, 0.0, 12.0, 0.0, 12.0, 0.0, 0.0, 12.0f32]];
        let cn = crate::a1::corner_normals(&tris, &[0, 0]);
        let ctx = A1::new(&g, &c6, &mat, nu, crate::a1::A1Params::default(), &tris, &[true, true], &cn, None);
        let au = A1u::new(&ctx, &g, &u, &active, e, nu, A1uParams::default());
        let s = au.eval([6.0, 0.0, 6.0], [0.0, -1.0, 0.0], true).expect("reading");
        // f32 nodal data: relative tolerance ~1e-4 of the stress scale.
        assert!((s[0] - e * a).abs() < 1e-3 * e * a, "σxx {} vs {}", s[0], e * a);
        for c in 1..6 {
            assert!(s[c].abs() < 1e-3 * e * a, "component {c} = {}", s[c]);
        }
        let pts: Vec<([f64; 3], [f64; 3], bool)> = (0..200).map(|i| ([1.0 + 0.05 * i as f64, 0.0, 6.0], [0.0, -1.0, 0.0], true)).collect();
        let par = eval_many(&au, &pts);
        for (p, r) in pts.iter().zip(&par) {
            let ser = au.eval(p.0, p.1, p.2);
            assert_eq!(ser.map(|s| s.map(f64::to_bits)), r.map(|s| s.map(f64::to_bits)), "parallel ≠ serial");
        }
    }

    #[test]
    fn navier_null_space_dimension() {
        // Cubic: 60 coefficients, Navier gives 3 × 4 = 12 independent rows.
        assert_eq!(UBasis::new(3, true, 0.3).m, 48);
        // Quadratic: 30 coefficients, 3 × 1 rows.
        assert_eq!(UBasis::new(2, true, 0.3).m, 27);
    }
}

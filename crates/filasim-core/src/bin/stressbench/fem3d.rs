// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 Stefan Hermann (CNC Kitchen) <stefan@cnckitchen.com>

//! 3-D hexahedral prototype solver for stressbench: HEX8 / HEX20
//! (serendipity) / HEX27 (Lagrange Q2) on either
//!
//! * a VOXEL lattice (the production grid, with the cut cells treated either
//!   by the ersatz `occupancy × K_full` rule or by FCM sub-cell quadrature of
//!   an exact inside-indicator) — the E0.7 order-arm check and the Stage-2 B5
//!   prototype; or
//! * a BODY-FITTED extruded block mesh (nodes on the true hole surface) — the
//!   3-D references for T2/T3/T4.
//!
//! Linear solve: PCG preconditioned by a symmetric two-level p-multigrid —
//! Chebyshev(3)–Jacobi(3×3 block) smoothing on the quadratic level, exact
//! skyline Cholesky of the Q1 operator on the element corner nodes (the
//! "p-multigrid level onto the HEX8 hierarchy" the report proposes for B5,
//! with a direct coarse solve standing in for the production MG). The
//! element-to-node transfer is trilinear in reference coordinates, which
//! embeds Q1 exactly in Q2 on every element. Everything is deterministic:
//! element products run in parallel into private buffers and are scattered
//! serially.

use crate::fem2d::{gauss, Skyline};

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Kind {
    Hex8,
    Hex20,
    Hex27,
}

/// Lattice positions (i, j, k) ∈ {0,1,2}³ of an element's nodes.
pub fn positions(kind: Kind) -> Vec<[u8; 3]> {
    let mut v = Vec::new();
    for k in 0..3u8 {
        for j in 0..3u8 {
            for i in 0..3u8 {
                let ones = (i == 1) as u8 + (j == 1) as u8 + (k == 1) as u8;
                let keep = match kind {
                    Kind::Hex8 => ones == 0 && i != 1 && j != 1 && k != 1,
                    Kind::Hex20 => ones <= 1,
                    Kind::Hex27 => true,
                };
                if keep {
                    v.push([i, j, k]);
                }
            }
        }
    }
    v
}

fn l2(c: u8, x: f64) -> (f64, f64) {
    match c {
        0 => (0.5 * x * (x - 1.0), x - 0.5),
        1 => (1.0 - x * x, -2.0 * x),
        _ => (0.5 * x * (x + 1.0), x + 0.5),
    }
}

/// Shape functions and reference derivatives at ξ for the given positions.
pub fn shape(kind: Kind, pos: &[[u8; 3]], xi: [f64; 3]) -> (Vec<f64>, Vec<[f64; 3]>) {
    let n = pos.len();
    let mut nv = vec![0.0; n];
    let mut d = vec![[0.0; 3]; n];
    for (a, p) in pos.iter().enumerate() {
        let c = [p[0] as f64 - 1.0, p[1] as f64 - 1.0, p[2] as f64 - 1.0];
        match kind {
            Kind::Hex8 => {
                let f = |k: usize| 0.5 * (1.0 + c[k] * xi[k]);
                nv[a] = f(0) * f(1) * f(2);
                d[a] = [0.5 * c[0] * f(1) * f(2), f(0) * 0.5 * c[1] * f(2), f(0) * f(1) * 0.5 * c[2]];
            }
            Kind::Hex27 => {
                let (fx, dx) = l2(p[0], xi[0]);
                let (fy, dy) = l2(p[1], xi[1]);
                let (fz, dz) = l2(p[2], xi[2]);
                nv[a] = fx * fy * fz;
                d[a] = [dx * fy * fz, fx * dy * fz, fx * fy * dz];
            }
            Kind::Hex20 => {
                let zero = (0..3).find(|&k| c[k] == 0.0);
                match zero {
                    None => {
                        let (a0, a1, a2) = (1.0 + c[0] * xi[0], 1.0 + c[1] * xi[1], 1.0 + c[2] * xi[2]);
                        let s = c[0] * xi[0] + c[1] * xi[1] + c[2] * xi[2] - 2.0;
                        nv[a] = 0.125 * a0 * a1 * a2 * s;
                        d[a] = [
                            0.125 * c[0] * a1 * a2 * (s + a0),
                            0.125 * c[1] * a0 * a2 * (s + a1),
                            0.125 * c[2] * a0 * a1 * (s + a2),
                        ];
                    }
                    Some(k0) => {
                        let (k1, k2) = ((k0 + 1) % 3, (k0 + 2) % 3);
                        let q = 1.0 - xi[k0] * xi[k0];
                        let b1 = 1.0 + c[k1] * xi[k1];
                        let b2 = 1.0 + c[k2] * xi[k2];
                        nv[a] = 0.25 * q * b1 * b2;
                        let mut g = [0.0; 3];
                        g[k0] = 0.25 * (-2.0 * xi[k0]) * b1 * b2;
                        g[k1] = 0.25 * q * c[k1] * b2;
                        g[k2] = 0.25 * q * b1 * c[k2];
                        d[a] = g;
                    }
                }
            }
        }
    }
    (nv, d)
}

pub fn d_iso(e: f64, nu: f64) -> [[f64; 6]; 6] {
    let lam = e * nu / ((1.0 + nu) * (1.0 - 2.0 * nu));
    let mu = e / (2.0 * (1.0 + nu));
    let mut d = [[0.0; 6]; 6];
    for i in 0..3 {
        for j in 0..3 {
            d[i][j] = lam;
        }
        d[i][i] = lam + 2.0 * mu;
    }
    for i in 3..6 {
        d[i][i] = mu;
    }
    d
}

/// Jacobian, its determinant, physical derivatives and point at ξ.
fn jac(x: &[[f64; 3]], dn: &[[f64; 3]], nv: &[f64]) -> ([[f64; 3]; 3], f64, [f64; 3]) {
    let mut j = [[0.0; 3]; 3];
    let mut p = [0.0; 3];
    for a in 0..x.len() {
        for r in 0..3 {
            p[r] += nv[a] * x[a][r];
            for c in 0..3 {
                j[r][c] += x[a][r] * dn[a][c];
            }
        }
    }
    let det = j[0][0] * (j[1][1] * j[2][2] - j[1][2] * j[2][1]) - j[0][1] * (j[1][0] * j[2][2] - j[1][2] * j[2][0])
        + j[0][2] * (j[1][0] * j[2][1] - j[1][1] * j[2][0]);
    let inv = [
        [
            (j[1][1] * j[2][2] - j[1][2] * j[2][1]) / det,
            (j[0][2] * j[2][1] - j[0][1] * j[2][2]) / det,
            (j[0][1] * j[1][2] - j[0][2] * j[1][1]) / det,
        ],
        [
            (j[1][2] * j[2][0] - j[1][0] * j[2][2]) / det,
            (j[0][0] * j[2][2] - j[0][2] * j[2][0]) / det,
            (j[0][2] * j[1][0] - j[0][0] * j[1][2]) / det,
        ],
        [
            (j[1][0] * j[2][1] - j[1][1] * j[2][0]) / det,
            (j[0][1] * j[2][0] - j[0][0] * j[2][1]) / det,
            (j[0][0] * j[1][1] - j[0][1] * j[1][0]) / det,
        ],
    ];
    (inv, det, p)
}

/// Quadrature for one element: `Full` = n³ Gauss, scaled by `s` (the ersatz
/// rule `s = occupancy`); `Fcm` = m³ sub-boxes × n³ Gauss, weighted by the
/// indicator (α outside the solid).
#[derive(Clone, Copy, Debug)]
pub enum Quad {
    Full(f64),
    Fcm,
}

pub struct ElemSpec<'a> {
    pub gauss_n: usize,
    pub sub_m: usize,
    pub alpha: f64,
    pub inside: &'a (dyn Fn([f64; 3]) -> bool + Sync),
}

/// Element stiffness (row-major nd×nd, nd = 3·nodes) for nodes `x`.
pub fn element_k(kind: Kind, pos: &[[u8; 3]], x: &[[f64; 3]], d: &[[f64; 6]; 6], q: Quad, spec: &ElemSpec) -> Vec<f64> {
    let nn = pos.len();
    let nd = 3 * nn;
    let mut k = vec![0.0; nd * nd];
    let g = gauss(spec.gauss_n);
    let (m, scale_all) = match q {
        Quad::Full(s) => (1usize, s),
        Quad::Fcm => (spec.sub_m, 1.0),
    };
    let mut b = vec![[0.0f64; 6]; nd];
    for sx in 0..m {
        for sy in 0..m {
            for sz in 0..m {
                for &(gx, wx) in &g {
                    for &(gy, wy) in &g {
                        for &(gz, wz) in &g {
                            // Sub-box mapping [−1,1] → sub-interval.
                            let sub = |s: usize, t: f64| -1.0 + (2.0 * s as f64 + 1.0 + t) / m as f64;
                            let xi = [sub(sx, gx), sub(sy, gy), sub(sz, gz)];
                            let w0 = wx * wy * wz / (m * m * m) as f64;
                            let (nv, dn) = shape(kind, pos, xi);
                            let (inv, det, p) = jac(x, &dn, &nv);
                            let mut w = w0 * det.abs() * scale_all;
                            if let Quad::Fcm = q {
                                if !(spec.inside)(p) {
                                    w *= spec.alpha;
                                }
                            }
                            for a in 0..nn {
                                let gr = [
                                    dn[a][0] * inv[0][0] + dn[a][1] * inv[1][0] + dn[a][2] * inv[2][0],
                                    dn[a][0] * inv[0][1] + dn[a][1] * inv[1][1] + dn[a][2] * inv[2][1],
                                    dn[a][0] * inv[0][2] + dn[a][1] * inv[1][2] + dn[a][2] * inv[2][2],
                                ];
                                b[3 * a] = [gr[0], 0.0, 0.0, gr[1], 0.0, gr[2]];
                                b[3 * a + 1] = [0.0, gr[1], 0.0, gr[0], gr[2], 0.0];
                                b[3 * a + 2] = [0.0, 0.0, gr[2], 0.0, gr[1], gr[0]];
                            }
                            for i in 0..nd {
                                let mut db = [0.0; 6];
                                for r in 0..6 {
                                    let mut s = 0.0;
                                    for c in 0..6 {
                                        s += d[r][c] * b[i][c];
                                    }
                                    db[r] = s * w;
                                }
                                for j in i..nd {
                                    let bj = &b[j];
                                    let v = db[0] * bj[0] + db[1] * bj[1] + db[2] * bj[2] + db[3] * bj[3] + db[4] * bj[4] + db[5] * bj[5];
                                    k[i * nd + j] += v;
                                }
                            }
                        }
                    }
                }
            }
        }
    }
    for i in 0..nd {
        for j in 0..i {
            k[i * nd + j] = k[j * nd + i];
        }
    }
    k
}

/// A hex mesh with per-element stiffness references.
pub struct Mesh3 {
    pub kind: Kind,
    pub pos: Vec<[u8; 3]>,
    pub nodes: Vec<[f64; 3]>,
    /// Node ids per element, in `pos` order.
    pub elems: Vec<Vec<u32>>,
    pub quad: Vec<Quad>,
    /// Indices into `pos` of the 8 corners, ordered as `positions(Hex8)`.
    pub corners: [usize; 8],
}

impl Mesh3 {
    pub fn new(kind: Kind) -> Self {
        let pos = positions(kind);
        let c8 = positions(Kind::Hex8);
        let corners = std::array::from_fn(|k| pos.iter().position(|p| *p == c8[k]).unwrap());
        Self { kind, pos, nodes: Vec::new(), elems: Vec::new(), quad: Vec::new(), corners }
    }
}

/// The assembled-by-element operator with Dirichlet masking.
pub struct Operator {
    pub ndof: usize,
    /// Distinct element matrices (row-major) and, per element, (matrix id, scale).
    pub kes: Vec<Vec<f64>>,
    pub eref: Vec<(usize, f64)>,
    pub edofs: Vec<Vec<u32>>,
    pub fixed: Vec<bool>,
}

impl Operator {
    pub fn apply(&self, x: &[f64], y: &mut [f64]) {
        use rayon::prelude::*;
        let chunk = 256;
        let parts: Vec<Vec<f64>> = (0..self.edofs.len().div_ceil(chunk))
            .into_par_iter()
            .map(|c| {
                let lo = c * chunk;
                let hi = (lo + chunk).min(self.edofs.len());
                let mut out = Vec::new();
                for e in lo..hi {
                    let dofs = &self.edofs[e];
                    let (id, s) = self.eref[e];
                    let k = &self.kes[id];
                    let nd = dofs.len();
                    let xe: Vec<f64> = dofs.iter().map(|&g| if self.fixed[g as usize] { 0.0 } else { x[g as usize] }).collect();
                    for i in 0..nd {
                        let row = &k[i * nd..(i + 1) * nd];
                        let mut acc = 0.0;
                        for j in 0..nd {
                            acc += row[j] * xe[j];
                        }
                        out.push(acc * s);
                    }
                }
                out
            })
            .collect();
        for v in y.iter_mut() {
            *v = 0.0;
        }
        let mut e = 0usize;
        for part in &parts {
            let mut o = 0usize;
            while o < part.len() {
                let dofs = &self.edofs[e];
                for (i, &g) in dofs.iter().enumerate() {
                    y[g as usize] += part[o + i];
                }
                o += dofs.len();
                e += 1;
            }
        }
        for (i, f) in self.fixed.iter().enumerate() {
            if *f {
                y[i] = x[i];
            }
        }
    }

    /// Inverted 3×3 diagonal node blocks (identity on fixed DOFs).
    pub fn block_dinv(&self) -> Vec<[[f64; 3]; 3]> {
        let nn = self.ndof / 3;
        let mut blk = vec![[[0.0; 3]; 3]; nn];
        for (e, dofs) in self.edofs.iter().enumerate() {
            let (id, s) = self.eref[e];
            let k = &self.kes[id];
            let nd = dofs.len();
            for a in 0..nd / 3 {
                let node = dofs[3 * a] as usize / 3;
                for r in 0..3 {
                    for c in 0..3 {
                        blk[node][r][c] += s * k[(3 * a + r) * nd + 3 * a + c];
                    }
                }
            }
        }
        for (n, b) in blk.iter_mut().enumerate() {
            for r in 0..3 {
                for c in 0..3 {
                    let fr = self.fixed[3 * n + r];
                    let fc = self.fixed[3 * n + c];
                    if fr || fc {
                        b[r][c] = if r == c { 1.0 } else { 0.0 };
                    }
                }
            }
            let m = *b;
            let det = m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
                + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
            if det.abs() < 1e-300 {
                *b = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
                continue;
            }
            *b = [
                [
                    (m[1][1] * m[2][2] - m[1][2] * m[2][1]) / det,
                    (m[0][2] * m[2][1] - m[0][1] * m[2][2]) / det,
                    (m[0][1] * m[1][2] - m[0][2] * m[1][1]) / det,
                ],
                [
                    (m[1][2] * m[2][0] - m[1][0] * m[2][2]) / det,
                    (m[0][0] * m[2][2] - m[0][2] * m[2][0]) / det,
                    (m[0][2] * m[1][0] - m[0][0] * m[1][2]) / det,
                ],
                [
                    (m[1][0] * m[2][1] - m[1][1] * m[2][0]) / det,
                    (m[0][1] * m[2][0] - m[0][0] * m[2][1]) / det,
                    (m[0][0] * m[1][1] - m[0][1] * m[1][0]) / det,
                ],
            ];
        }
        blk
    }
}

fn dinv_apply(d: &[[[f64; 3]; 3]], r: &[f64], z: &mut [f64]) {
    for (n, b) in d.iter().enumerate() {
        let (a0, a1, a2) = (r[3 * n], r[3 * n + 1], r[3 * n + 2]);
        z[3 * n] = b[0][0] * a0 + b[0][1] * a1 + b[0][2] * a2;
        z[3 * n + 1] = b[1][0] * a0 + b[1][1] * a1 + b[1][2] * a2;
        z[3 * n + 2] = b[2][0] * a0 + b[2][1] * a1 + b[2][2] * a2;
    }
}

fn dot(a: &[f64], b: &[f64]) -> f64 {
    a.iter().zip(b).map(|(x, y)| x * y).sum()
}

/// Build the operator: element matrices deduplicated by (quad == Full) for
/// geometrically identical elements is the caller's job via `ke_key`: elements
/// with the same key share one matrix (scaled per element).
pub fn build_operator(
    m: &Mesh3,
    e: f64,
    nu: f64,
    spec: &ElemSpec,
    ke_key: &dyn Fn(usize) -> Option<u64>,
    fixed: Vec<bool>,
) -> Operator {
    use rayon::prelude::*;
    let d = d_iso(e, nu);
    let ne = m.elems.len();
    // Shared matrices: compute one per key (from its first element, at scale 1).
    let mut key_ids: Vec<(u64, usize)> = Vec::new();
    let mut eref = vec![(usize::MAX, 1.0); ne];
    let mut todo: Vec<(usize, Quad)> = Vec::new(); // (element, quad for computing)
    for el in 0..ne {
        match (ke_key(el), m.quad[el]) {
            (Some(k), Quad::Full(s)) => {
                let id = match key_ids.iter().find(|(kk, _)| *kk == k) {
                    Some(&(_, id)) => id,
                    None => {
                        let id = todo.len();
                        todo.push((el, Quad::Full(1.0)));
                        key_ids.push((k, id));
                        id
                    }
                };
                eref[el] = (id, s);
            }
            (_, q) => {
                eref[el] = (todo.len(), 1.0);
                todo.push((el, q));
            }
        }
    }
    let kes: Vec<Vec<f64>> = todo
        .par_iter()
        .map(|&(el, q)| {
            let x: Vec<[f64; 3]> = m.elems[el].iter().map(|&n| m.nodes[n as usize]).collect();
            element_k(m.kind, &m.pos, &x, &d, q, spec)
        })
        .collect();
    let edofs = m
        .elems
        .iter()
        .map(|el| el.iter().flat_map(|&n| [3 * n, 3 * n + 1, 3 * n + 2]).collect())
        .collect();
    Operator { ndof: 3 * m.nodes.len(), kes, eref, edofs, fixed }
}

/// Two-level p-multigrid preconditioner: Q1 on the element corners, solved
/// exactly by skyline Cholesky.
pub struct PMg {
    /// Q2 node → list of (Q1 node, weight).
    p: Vec<Vec<(u32, f64)>>,
    nq1: usize,
    fixed1: Vec<bool>,
    perm: Vec<usize>,
    chol: Skyline,
    dinv: Vec<[[f64; 3]; 3]>,
    lmax: f64,
    pub coarse_dofs: usize,
}

impl PMg {
    pub fn new(m: &Mesh3, op: &Operator, e: f64, nu: f64, spec: &ElemSpec) -> Self {
        use rayon::prelude::*;
        let nn = m.nodes.len();
        // Q1 node numbering over corner nodes.
        let mut q1_of = vec![u32::MAX; nn];
        let mut nq1 = 0usize;
        for el in &m.elems {
            for &c in &m.corners {
                let n = el[c] as usize;
                if q1_of[n] == u32::MAX {
                    q1_of[n] = nq1 as u32;
                    nq1 += 1;
                }
            }
        }
        // Transfer weights (trilinear in reference coordinates).
        let c8 = positions(Kind::Hex8);
        let mut p: Vec<Vec<(u32, f64)>> = vec![Vec::new(); nn];
        let mut done = vec![false; nn];
        for el in &m.elems {
            for (a, ps) in m.pos.iter().enumerate() {
                let n = el[a] as usize;
                if done[n] {
                    continue;
                }
                done[n] = true;
                let xi = [ps[0] as f64 - 1.0, ps[1] as f64 - 1.0, ps[2] as f64 - 1.0];
                for (k, c) in c8.iter().enumerate() {
                    let cc = [c[0] as f64 - 1.0, c[1] as f64 - 1.0, c[2] as f64 - 1.0];
                    let w = (0..3).map(|d| 0.5 * (1.0 + xi[d] * cc[d])).product::<f64>();
                    if w > 0.0 {
                        p[n].push((q1_of[el[m.corners[k]] as usize], w));
                    }
                }
            }
        }
        let mut fixed1 = vec![false; 3 * nq1];
        for n in 0..nn {
            if q1_of[n] != u32::MAX {
                for d in 0..3 {
                    fixed1[3 * q1_of[n] as usize + d] = op.fixed[3 * n + d];
                }
            }
        }
        // Q1 element matrices with the same quadrature rule.
        let dm = d_iso(e, nu);
        let pos8 = positions(Kind::Hex8);
        let kq: Vec<Vec<f64>> = (0..m.elems.len())
            .into_par_iter()
            .map(|el| {
                let x: Vec<[f64; 3]> = m.corners.iter().map(|&c| m.nodes[m.elems[el][c] as usize]).collect();
                let spec1 = ElemSpec { gauss_n: 2, sub_m: spec.sub_m, alpha: spec.alpha, inside: spec.inside };
                element_k(Kind::Hex8, &pos8, &x, &dm, m.quad[el], &spec1)
            })
            .collect();
        // RCM over the Q1 graph, then the skyline profile.
        let q1el: Vec<[u32; 8]> = m.elems.iter().map(|el| std::array::from_fn(|k| q1_of[el[m.corners[k]] as usize])).collect();
        let perm = rcm8(nq1, &q1el);
        let nd1 = 3 * nq1;
        let mut first: Vec<usize> = (0..nd1).collect();
        for el in &q1el {
            let lo = el.iter().map(|&n| 3 * perm[n as usize]).min().unwrap();
            for &n in el {
                for d in 0..3 {
                    let g = 3 * perm[n as usize] + d;
                    first[g] = first[g].min(lo);
                }
            }
        }
        let mut chol = Skyline::new(first);
        for (ei, el) in q1el.iter().enumerate() {
            let k = &kq[ei];
            for a in 0..24 {
                let ga = 3 * perm[el[a / 3] as usize] + a % 3;
                let fa = fixed1[3 * el[a / 3] as usize + a % 3];
                for b in a..24 {
                    let gb = 3 * perm[el[b / 3] as usize] + b % 3;
                    let fb = fixed1[3 * el[b / 3] as usize + b % 3];
                    if fa || fb {
                        continue;
                    }
                    if ga == gb && a != b {
                        chol.add(ga, gb, 2.0 * k[a * 24 + b]);
                    } else {
                        chol.add(ga, gb, k[a * 24 + b]);
                    }
                }
            }
        }
        for n in 0..nq1 {
            for d in 0..3 {
                if fixed1[3 * n + d] {
                    chol.add(3 * perm[n] + d, 3 * perm[n] + d, 1.0);
                }
            }
        }
        chol.factor().expect("coarse Q1 factorization");
        let dinv = op.block_dinv();
        // λmax of D⁻¹K by power iteration.
        let mut v: Vec<f64> = (0..op.ndof).map(|i| ((i * 7919) % 1000) as f64 / 1000.0 + 0.1).collect();
        let mut w = vec![0.0; op.ndof];
        let mut z = vec![0.0; op.ndof];
        let mut lmax = 1.0;
        for _ in 0..20 {
            let nv = dot(&v, &v).sqrt();
            for x in v.iter_mut() {
                *x /= nv;
            }
            op.apply(&v, &mut w);
            dinv_apply(&dinv, &w, &mut z);
            lmax = dot(&v, &z);
            std::mem::swap(&mut v, &mut z);
        }
        Self { p, nq1, fixed1, perm, chol, dinv, lmax: 1.1 * lmax, coarse_dofs: nd1 }
    }

    /// Chebyshev(3) smoothing of K z = r from z = 0 on the fine level.
    fn smooth(&self, op: &Operator, r: &[f64], z: &mut [f64]) {
        let n = r.len();
        let (lo, hi) = (self.lmax / 8.0, self.lmax);
        let theta = 0.5 * (hi + lo);
        let delta = 0.5 * (hi - lo);
        let sigma = theta / delta;
        let mut rho = 1.0 / sigma;
        let mut res = r.to_vec();
        let mut d = vec![0.0; n];
        dinv_apply(&self.dinv, &res, &mut d);
        for x in d.iter_mut() {
            *x /= theta;
        }
        for x in z.iter_mut() {
            *x = 0.0;
        }
        let mut kd = vec![0.0; n];
        let mut tmp = vec![0.0; n];
        for it in 0..3 {
            for i in 0..n {
                z[i] += d[i];
            }
            if it == 2 {
                break;
            }
            op.apply(&d, &mut kd);
            for i in 0..n {
                res[i] -= kd[i];
            }
            let rho_new = 1.0 / (2.0 * sigma - rho);
            dinv_apply(&self.dinv, &res, &mut tmp);
            for i in 0..n {
                d[i] = rho_new * rho * d[i] + 2.0 * rho_new / delta * tmp[i];
            }
            rho = rho_new;
        }
    }

    fn coarse(&self, op: &Operator, r: &[f64], z: &mut [f64]) {
        let mut rc = vec![0.0; 3 * self.nq1];
        for (n, lst) in self.p.iter().enumerate() {
            for &(c, w) in lst {
                for d in 0..3 {
                    if !op.fixed[3 * n + d] {
                        rc[3 * c as usize + d] += w * r[3 * n + d];
                    }
                }
            }
        }
        let mut b = vec![0.0; 3 * self.nq1];
        for n in 0..self.nq1 {
            for d in 0..3 {
                b[3 * self.perm[n] + d] = if self.fixed1[3 * n + d] { 0.0 } else { rc[3 * n + d] };
            }
        }
        self.chol.solve(&mut b);
        for (n, lst) in self.p.iter().enumerate() {
            for d in 0..3 {
                if op.fixed[3 * n + d] {
                    continue;
                }
                let mut s = 0.0;
                for &(c, w) in lst {
                    s += w * b[3 * self.perm[c as usize] + d];
                }
                z[3 * n + d] += s;
            }
        }
    }

    /// Symmetric V-cycle: pre-smooth, coarse correction, post-smooth.
    pub fn precond(&self, op: &Operator, r: &[f64], z: &mut [f64]) {
        let n = r.len();
        self.smooth(op, r, z);
        let mut kz = vec![0.0; n];
        op.apply(z, &mut kz);
        let r2: Vec<f64> = (0..n).map(|i| if op.fixed[i] { 0.0 } else { r[i] - kz[i] }).collect();
        self.coarse(op, &r2, z);
        op.apply(z, &mut kz);
        let r3: Vec<f64> = (0..n).map(|i| if op.fixed[i] { 0.0 } else { r[i] - kz[i] }).collect();
        let mut z3 = vec![0.0; n];
        self.smooth(op, &r3, &mut z3);
        for i in 0..n {
            z[i] += z3[i];
            if op.fixed[i] {
                z[i] = 0.0;
            }
        }
    }
}

fn rcm8(nn: usize, elems: &[[u32; 8]]) -> Vec<usize> {
    let mut adj: Vec<Vec<u32>> = vec![Vec::new(); nn];
    for e in elems {
        for &a in e {
            for &b in e {
                if a != b {
                    adj[a as usize].push(b);
                }
            }
        }
    }
    for l in adj.iter_mut() {
        l.sort_unstable();
        l.dedup();
    }
    let deg: Vec<usize> = adj.iter().map(|l| l.len()).collect();
    let mut order = Vec::with_capacity(nn);
    let mut seen = vec![false; nn];
    while order.len() < nn {
        let start = (0..nn).filter(|&i| !seen[i]).min_by_key(|&i| (deg[i], i)).unwrap();
        // One BFS sweep to a far node, start from there.
        let mut level = vec![usize::MAX; nn];
        let mut q = std::collections::VecDeque::new();
        level[start] = 0;
        q.push_back(start);
        let mut last = start;
        while let Some(v) = q.pop_front() {
            last = v;
            for &w in &adj[v] {
                let w = w as usize;
                if !seen[w] && level[w] == usize::MAX {
                    level[w] = level[v] + 1;
                    q.push_back(w);
                }
            }
        }
        let s2 = last;
        seen[s2] = true;
        q.push_back(s2);
        while let Some(v) = q.pop_front() {
            order.push(v);
            let mut nb: Vec<usize> = adj[v].iter().map(|&w| w as usize).filter(|&w| !seen[w]).collect();
            nb.sort_unstable_by_key(|&w| (deg[w], w));
            for w in nb {
                if !seen[w] {
                    seen[w] = true;
                    q.push_back(w);
                }
            }
        }
    }
    order.reverse();
    let mut perm = vec![0usize; nn];
    for (new, &old) in order.iter().enumerate() {
        perm[old] = new;
    }
    perm
}

pub struct PcgOut {
    pub u: Vec<f64>,
    pub iters: usize,
    pub rel: f64,
}

pub fn pcg(op: &Operator, mg: &PMg, b: &[f64], tol: f64, max_it: usize) -> PcgOut {
    let n = b.len();
    let mut u = vec![0.0; n];
    let mut r: Vec<f64> = (0..n).map(|i| if op.fixed[i] { 0.0 } else { b[i] }).collect();
    let bn = dot(&r, &r).sqrt().max(1e-300);
    let mut z = vec![0.0; n];
    mg.precond(op, &r, &mut z);
    let mut p = z.clone();
    let mut rz = dot(&r, &z);
    let mut q = vec![0.0; n];
    let mut it = 0;
    let mut rel = 1.0;
    while it < max_it {
        op.apply(&p, &mut q);
        for i in 0..n {
            if op.fixed[i] {
                q[i] = 0.0;
            }
        }
        let alpha = rz / dot(&p, &q);
        for i in 0..n {
            u[i] += alpha * p[i];
            r[i] -= alpha * q[i];
        }
        it += 1;
        rel = dot(&r, &r).sqrt() / bn;
        if rel < tol {
            break;
        }
        mg.precond(op, &r, &mut z);
        let rz2 = dot(&r, &z);
        let beta = rz2 / rz;
        rz = rz2;
        for i in 0..n {
            p[i] = z[i] + beta * p[i];
        }
    }
    PcgOut { u, iters: it, rel }
}

/// Consistent nodal loads of a uniform traction `t` on every element face
/// whose nodes all satisfy `on_face`. Faces are the six ±1 reference faces.
pub fn face_traction(m: &Mesh3, on_face: &dyn Fn([f64; 3]) -> bool, t: [f64; 3], f: &mut [f64]) {
    let g = gauss(3);
    for el in &m.elems {
        for axis in 0..3 {
            for side in [0u8, 2u8] {
                let fn_: Vec<usize> = (0..m.pos.len()).filter(|&a| m.pos[a][axis] == side).collect();
                if !fn_.iter().all(|&a| on_face(m.nodes[el[a] as usize])) {
                    continue;
                }
                let (a1, a2) = ((axis + 1) % 3, (axis + 2) % 3);
                let x: Vec<[f64; 3]> = el.iter().map(|&n| m.nodes[n as usize]).collect();
                for &(s, ws) in &g {
                    for &(r, wr) in &g {
                        let mut xi = [0.0; 3];
                        xi[axis] = side as f64 - 1.0;
                        xi[a1] = s;
                        xi[a2] = r;
                        let (nv, dn) = shape(m.kind, &m.pos, xi);
                        let mut t1 = [0.0; 3];
                        let mut t2 = [0.0; 3];
                        for a in 0..x.len() {
                            for c in 0..3 {
                                t1[c] += dn[a][a1] * x[a][c];
                                t2[c] += dn[a][a2] * x[a][c];
                            }
                        }
                        let cr = [t1[1] * t2[2] - t1[2] * t2[1], t1[2] * t2[0] - t1[0] * t2[2], t1[0] * t2[1] - t1[1] * t2[0]];
                        let da = (cr[0] * cr[0] + cr[1] * cr[1] + cr[2] * cr[2]).sqrt();
                        for &a in &fn_ {
                            let n = el[a] as usize;
                            for c in 0..3 {
                                f[3 * n + c] += nv[a] * t[c] * da * ws * wr;
                            }
                        }
                    }
                }
            }
        }
    }
}

/// Stress (Voigt xx,yy,zz,xy,yz,zx) at reference point ξ of element `e`.
pub fn stress_at(m: &Mesh3, u: &[f64], e: usize, xi: [f64; 3], young: f64, nu: f64) -> ([f64; 6], [f64; 3]) {
    let x: Vec<[f64; 3]> = m.elems[e].iter().map(|&n| m.nodes[n as usize]).collect();
    let (nv, dn) = shape(m.kind, &m.pos, xi);
    let (inv, _det, p) = jac(&x, &dn, &nv);
    let mut gu = [[0.0; 3]; 3]; // gu[i][j] = ∂u_i/∂x_j
    for (a, &n) in m.elems[e].iter().enumerate() {
        let gr = [
            dn[a][0] * inv[0][0] + dn[a][1] * inv[1][0] + dn[a][2] * inv[2][0],
            dn[a][0] * inv[0][1] + dn[a][1] * inv[1][1] + dn[a][2] * inv[2][1],
            dn[a][0] * inv[0][2] + dn[a][1] * inv[1][2] + dn[a][2] * inv[2][2],
        ];
        for i in 0..3 {
            for j in 0..3 {
                gu[i][j] += u[3 * n as usize + i] * gr[j];
            }
        }
    }
    let eps = [gu[0][0], gu[1][1], gu[2][2], gu[0][1] + gu[1][0], gu[1][2] + gu[2][1], gu[2][0] + gu[0][2]];
    let d = d_iso(young, nu);
    let mut s = [0.0; 6];
    for r in 0..6 {
        for c in 0..6 {
            s[r] += d[r][c] * eps[c];
        }
    }
    (s, p)
}

/// Newton inverse map: reference coordinates of physical point `p` in
/// element `e` (None if it does not converge inside [−1−tol, 1+tol]³).
pub fn locate(m: &Mesh3, e: usize, p: [f64; 3]) -> Option<[f64; 3]> {
    let x: Vec<[f64; 3]> = m.elems[e].iter().map(|&n| m.nodes[n as usize]).collect();
    let mut xi = [0.0; 3];
    for _ in 0..30 {
        let (nv, dn) = shape(m.kind, &m.pos, xi);
        let (inv, _, q) = jac(&x, &dn, &nv);
        let r = [p[0] - q[0], p[1] - q[1], p[2] - q[2]];
        let dx = [
            inv[0][0] * r[0] + inv[0][1] * r[1] + inv[0][2] * r[2],
            inv[1][0] * r[0] + inv[1][1] * r[1] + inv[1][2] * r[2],
            inv[2][0] * r[0] + inv[2][1] * r[1] + inv[2][2] * r[2],
        ];
        for k in 0..3 {
            xi[k] += dx[k];
        }
        if dx.iter().map(|v| v.abs()).sum::<f64>() < 1e-12 {
            break;
        }
    }
    xi.iter().all(|v| v.abs() <= 1.0 + 1e-7).then_some(xi)
}

// ================================================================ meshers

/// Voxel lattice: every cell of `nx × ny × nz` (origin `o`, edge `h`) whose
/// `cell_quad` is `Some` becomes an element. Unused lattice nodes are dropped.
pub fn voxel_mesh(kind: Kind, n: [usize; 3], o: [f64; 3], h: f64, cell_quad: &dyn Fn(usize, usize, usize) -> Option<Quad>) -> (Mesh3, Vec<[usize; 3]>) {
    let mut m = Mesh3::new(kind);
    let (lx, ly, lz) = (2 * n[0] + 1, 2 * n[1] + 1, 2 * n[2] + 1);
    let mut id = vec![u32::MAX; lx * ly * lz];
    let mut cells = Vec::new();
    for cz in 0..n[2] {
        for cy in 0..n[1] {
            for cx in 0..n[0] {
                let Some(q) = cell_quad(cx, cy, cz) else { continue };
                let mut el = Vec::with_capacity(m.pos.len());
                for p in &m.pos {
                    let (i, j, k) = (2 * cx + p[0] as usize, 2 * cy + p[1] as usize, 2 * cz + p[2] as usize);
                    let li = (k * ly + j) * lx + i;
                    if id[li] == u32::MAX {
                        id[li] = m.nodes.len() as u32;
                        m.nodes.push([o[0] + 0.5 * h * i as f64, o[1] + 0.5 * h * j as f64, o[2] + 0.5 * h * k as f64]);
                    }
                    el.push(id[li]);
                }
                m.elems.push(el);
                m.quad.push(q);
                cells.push([cx, cy, cz]);
            }
        }
    }
    (m, cells)
}

/// Extrude a 2-D Q9 block mesh (x, y) through z layers `zs` (2·nl + 1
/// increasing values incl. mid-layer nodes) into HEX27/HEX20.
pub fn extrude(kind: Kind, m2: &crate::fem2d::Mesh2, zs: &[f64]) -> Mesh3 {
    // fem2d Q9 local order → lattice (i, j).
    const IJ: [[u8; 2]; 9] = [[0, 0], [2, 0], [2, 2], [0, 2], [1, 0], [2, 1], [1, 2], [0, 1], [1, 1]];
    let mut m = Mesh3::new(kind);
    let n2 = m2.nodes.len();
    let nl = (zs.len() - 1) / 2;
    let mut id = vec![u32::MAX; n2 * zs.len()];
    for e in &m2.elems {
        for l in 0..nl {
            let mut el = Vec::with_capacity(m.pos.len());
            for p in &m.pos {
                let q = IJ.iter().position(|ij| ij[0] == p[0] && ij[1] == p[1]).unwrap();
                let nd2 = e[q] as usize;
                let layer = 2 * l + p[2] as usize;
                let li = layer * n2 + nd2;
                if id[li] == u32::MAX {
                    id[li] = m.nodes.len() as u32;
                    let xy = m2.nodes[nd2];
                    m.nodes.push([xy[0], xy[1], zs[layer]]);
                }
                el.push(id[li]);
            }
            m.elems.push(el);
            m.quad.push(Quad::Full(1.0));
        }
    }
    m
}

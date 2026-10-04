// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 Stefan Hermann (CNC Kitchen) <stefan@cnckitchen.com>

//! Axisymmetric-harmonic Q9 reference solver (stressbench E0.1).
//!
//! A body of revolution under a load with a single circumferential harmonic
//! `n` reduces EXACTLY to a 2-D problem in the meridian plane (r, z):
//!
//! * symmetric series  `u_r = U cos nθ, u_z = W cos nθ, u_θ = V sin nθ`
//! * antisymmetric     `u_r = U sin nθ, u_z = W sin nθ, u_θ = V cos nθ`
//!
//! n = 0 symmetric is the axisymmetric (tension) case, n = 0 antisymmetric is
//! pure torsion (only V survives), n = 1 symmetric is bending by a transverse
//! force or an end moment. Strain-displacement relations are the standard
//! cylindrical ones (Wilson 1965, Zienkiewicz & Taylor Vol. 1 ch. "axisymmetric
//! solids under non-symmetric load"), written out in [`b_rows`].
//!
//! Why this exists: a fillet reference needs nodes ON the true arc (Pedersen:
//! refinement with chordal nodes does not converge the peak), a Richardson
//! ladder, and a direct solve — none of which the voxel engine can give. Meshes
//! are block-structured with transfinite (Coons) interpolation, so the curved
//! edges are evaluated exactly at every node including the Q9 mid-side nodes,
//! and a level-k mesh is a uniform 2× refinement of level k−1 in parametric
//! space (true r = 2 ladder). The linear system is solved by a skyline
//! Cholesky after reverse Cuthill–McKee ordering: no iteration, no tolerance.

use std::f64::consts::PI;

/// Meridian-plane point `(r, z)`.
pub type P2 = [f64; 2];

// ============================================================== block mesher

/// A boundary-or-interface curve between two block corners, parametrised on
/// `s ∈ [0, 1]`. The grading lives INSIDE the curve, so a shared edge is the
/// same function seen from both blocks and the meshes conform node-for-node.
pub struct Edge {
    pub v0: usize,
    pub v1: usize,
    /// Elements along the edge (the edge carries `2n + 1` Q9 nodes).
    pub n: usize,
    pub tag: &'static str,
    pub curve: Box<dyn Fn(f64) -> P2>,
    ids: Vec<u32>,
}

/// Block by its four edges, each `(edge index, reversed)`, in the convention
/// bottom: P00→P10, right: P10→P11, top: P01→P11, left: P00→P01.
pub struct Block {
    pub bottom: (usize, bool),
    pub right: (usize, bool),
    pub top: (usize, bool),
    pub left: (usize, bool),
}

pub struct BlockMesher {
    pub verts: Vec<P2>,
    pub edges: Vec<Edge>,
    pub blocks: Vec<Block>,
}

/// A side of an element that lies on the domain boundary.
#[derive(Clone, Copy, Debug)]
pub struct BndSide {
    pub elem: u32,
    /// Local side: 0 bottom (η=−1), 1 right (ξ=+1), 2 top (η=+1), 3 left (ξ=−1).
    pub side: u8,
    pub tag: &'static str,
}

pub struct Mesh2 {
    pub nodes: Vec<P2>,
    /// Q9 connectivity: corners 0..4 CCW from (−1,−1), mid-sides 4..8
    /// (bottom, right, top, left), centre 8.
    pub elems: Vec<[u32; 9]>,
    pub bnd: Vec<BndSide>,
}

/// Straight segment.
pub fn line(a: P2, b: P2) -> impl Fn(f64) -> P2 {
    move |s| [a[0] + s * (b[0] - a[0]), a[1] + s * (b[1] - a[1])]
}

/// Circular arc about `c` from angle `t0` to `t1` (radians, from +r toward +z).
pub fn arc(c: P2, rad: f64, t0: f64, t1: f64) -> impl Fn(f64) -> P2 {
    move |s| {
        let t = t0 + s * (t1 - t0);
        [c[0] + rad * t.cos(), c[1] + rad * t.sin()]
    }
}

/// Grading map on [0,1]: `ratio` = (size of the first element) / (size of the
/// last) for a uniform parametric step. `ratio > 1` clusters toward s = 1.
pub fn grade(ratio: f64) -> impl Fn(f64) -> f64 {
    let beta = -(ratio.max(1e-12)).ln();
    move |s| {
        if beta.abs() < 1e-12 {
            s
        } else {
            ((beta * s).exp() - 1.0) / (beta.exp() - 1.0)
        }
    }
}

/// Graded straight segment.
pub fn graded_line(a: P2, b: P2, ratio: f64) -> impl Fn(f64) -> P2 {
    let g = grade(ratio);
    move |s| {
        let t = g(s);
        [a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])]
    }
}

impl BlockMesher {
    pub fn new() -> Self {
        Self { verts: Vec::new(), edges: Vec::new(), blocks: Vec::new() }
    }
    pub fn vert(&mut self, p: P2) -> usize {
        self.verts.push(p);
        self.verts.len() - 1
    }
    pub fn edge(
        &mut self,
        v0: usize,
        v1: usize,
        n: usize,
        tag: &'static str,
        curve: impl Fn(f64) -> P2 + 'static,
    ) -> usize {
        self.edges.push(Edge { v0, v1, n, tag, curve: Box::new(curve), ids: Vec::new() });
        self.edges.len() - 1
    }
    pub fn block(&mut self, bottom: (usize, bool), right: (usize, bool), top: (usize, bool), left: (usize, bool)) {
        self.blocks.push(Block { bottom, right, top, left });
    }

    /// Build the Q9 mesh, with every count multiplied by `2^level`.
    pub fn build(mut self, level: u32) -> Mesh2 {
        let mult = 1usize << level;
        for e in self.edges.iter_mut() {
            e.n *= mult;
        }
        let mut nodes: Vec<P2> = self.verts.clone();
        // Edge interior nodes (the curve is evaluated directly, so both blocks
        // sharing the edge see bit-identical coordinates).
        for e in self.edges.iter_mut() {
            let m = 2 * e.n;
            let mut ids = Vec::with_capacity(m + 1);
            ids.push(e.v0 as u32);
            for k in 1..m {
                nodes.push((e.curve)(k as f64 / m as f64));
                ids.push((nodes.len() - 1) as u32);
            }
            ids.push(e.v1 as u32);
            e.ids = ids;
        }
        // How many blocks use each edge: an edge used once is domain boundary.
        let mut uses = vec![0usize; self.edges.len()];
        for b in &self.blocks {
            for (e, _) in [b.bottom, b.right, b.top, b.left] {
                uses[e] += 1;
            }
        }
        let mut elems: Vec<[u32; 9]> = Vec::new();
        let mut bnd: Vec<BndSide> = Vec::new();
        for b in &self.blocks {
            let eb = &self.edges[b.bottom.0];
            let et = &self.edges[b.top.0];
            let el = &self.edges[b.left.0];
            let er = &self.edges[b.right.0];
            let ns = eb.n;
            let nt = el.n;
            assert_eq!(ns, et.n, "block bottom/top counts differ");
            assert_eq!(nt, er.n, "block left/right counts differ");
            let (ms, mt) = (2 * ns, 2 * nt);
            let id_of = |e: &Edge, rev: bool, k: usize, m: usize| -> u32 {
                if rev { e.ids[m - k] } else { e.ids[k] }
            };
            let pt_of = |e: &Edge, rev: bool, s: f64| -> P2 { (e.curve)(if rev { 1.0 - s } else { s }) };
            // Corner consistency (catches a mis-oriented edge reference).
            let p00 = pt_of(eb, b.bottom.1, 0.0);
            let p10 = pt_of(eb, b.bottom.1, 1.0);
            let p01 = pt_of(et, b.top.1, 0.0);
            let p11 = pt_of(et, b.top.1, 1.0);
            for (a, c) in [
                (pt_of(el, b.left.1, 0.0), p00),
                (pt_of(el, b.left.1, 1.0), p01),
                (pt_of(er, b.right.1, 0.0), p10),
                (pt_of(er, b.right.1, 1.0), p11),
            ] {
                assert!(
                    (a[0] - c[0]).abs() + (a[1] - c[1]).abs() < 1e-9,
                    "block corners do not meet: {a:?} vs {c:?}"
                );
            }
            // Node-id grid (ms+1) x (mt+1).
            let mut grid = vec![0u32; (ms + 1) * (mt + 1)];
            let gi = |a: usize, c: usize| c * (ms + 1) + a;
            for a in 0..=ms {
                grid[gi(a, 0)] = id_of(eb, b.bottom.1, a, ms);
                grid[gi(a, mt)] = id_of(et, b.top.1, a, ms);
            }
            for c in 0..=mt {
                grid[gi(0, c)] = id_of(el, b.left.1, c, mt);
                grid[gi(ms, c)] = id_of(er, b.right.1, c, mt);
            }
            for c in 1..mt {
                for a in 1..ms {
                    let s = a as f64 / ms as f64;
                    let t = c as f64 / mt as f64;
                    let cb = pt_of(eb, b.bottom.1, s);
                    let ct = pt_of(et, b.top.1, s);
                    let cl = pt_of(el, b.left.1, t);
                    let cr = pt_of(er, b.right.1, t);
                    let mut p = [0.0; 2];
                    for d in 0..2 {
                        p[d] = (1.0 - t) * cb[d] + t * ct[d] + (1.0 - s) * cl[d] + s * cr[d]
                            - ((1.0 - s) * (1.0 - t) * p00[d]
                                + s * (1.0 - t) * p10[d]
                                + (1.0 - s) * t * p01[d]
                                + s * t * p11[d]);
                    }
                    nodes.push(p);
                    grid[gi(a, c)] = (nodes.len() - 1) as u32;
                }
            }
            for j in 0..nt {
                for i in 0..ns {
                    let (a, c) = (2 * i, 2 * j);
                    let mut q = [
                        grid[gi(a, c)],
                        grid[gi(a + 2, c)],
                        grid[gi(a + 2, c + 2)],
                        grid[gi(a, c + 2)],
                        grid[gi(a + 1, c)],
                        grid[gi(a + 2, c + 1)],
                        grid[gi(a + 1, c + 2)],
                        grid[gi(a, c + 1)],
                        grid[gi(a + 1, c + 1)],
                    ];
                    // Orientation: the (s,t) frame may map to (r,z) clockwise.
                    let det = {
                        let p0 = nodes[q[0] as usize];
                        let p1 = nodes[q[1] as usize];
                        let p3 = nodes[q[3] as usize];
                        (p1[0] - p0[0]) * (p3[1] - p0[1]) - (p1[1] - p0[1]) * (p3[0] - p0[0])
                    };
                    let mut sides: [(bool, &'static str); 4] = [
                        (j == 0 && uses[b.bottom.0] == 1, eb.tag),
                        (i == ns - 1 && uses[b.right.0] == 1, er.tag),
                        (j == nt - 1 && uses[b.top.0] == 1, et.tag),
                        (i == 0 && uses[b.left.0] == 1, el.tag),
                    ];
                    if det < 0.0 {
                        // Mirror in ξ: swap corners 0↔1, 3↔2, mid 5↔7; sides 1↔3.
                        q.swap(0, 1);
                        q.swap(3, 2);
                        q.swap(5, 7);
                        sides.swap(1, 3);
                    }
                    let e = elems.len() as u32;
                    elems.push(q);
                    for (k, (on, tag)) in sides.iter().enumerate() {
                        if *on {
                            bnd.push(BndSide { elem: e, side: k as u8, tag });
                        }
                    }
                }
            }
        }
        Mesh2 { nodes, elems, bnd }
    }
}

// ============================================================ Q9 shape funcs

const XI9: [[f64; 2]; 9] = [
    [-1.0, -1.0],
    [1.0, -1.0],
    [1.0, 1.0],
    [-1.0, 1.0],
    [0.0, -1.0],
    [1.0, 0.0],
    [0.0, 1.0],
    [-1.0, 0.0],
    [0.0, 0.0],
];

fn l1d(c: f64, x: f64) -> (f64, f64) {
    // 1-D quadratic Lagrange on nodes −1, 0, 1: value and derivative.
    if c < -0.5 {
        (0.5 * x * (x - 1.0), x - 0.5)
    } else if c > 0.5 {
        (0.5 * x * (x + 1.0), x + 0.5)
    } else {
        (1.0 - x * x, -2.0 * x)
    }
}

/// Shape functions and reference derivatives at (ξ, η).
pub fn q9(xi: f64, eta: f64) -> ([f64; 9], [[f64; 2]; 9]) {
    let mut n = [0.0; 9];
    let mut d = [[0.0; 2]; 9];
    for a in 0..9 {
        let (fx, dx) = l1d(XI9[a][0], xi);
        let (fy, dy) = l1d(XI9[a][1], eta);
        n[a] = fx * fy;
        d[a] = [dx * fy, fx * dy];
    }
    (n, d)
}

/// Gauss–Legendre points/weights on [−1, 1].
pub fn gauss(n: usize) -> Vec<(f64, f64)> {
    match n {
        2 => {
            let a = 1.0 / 3f64.sqrt();
            vec![(-a, 1.0), (a, 1.0)]
        }
        3 => {
            let a = (0.6f64).sqrt();
            vec![(-a, 5.0 / 9.0), (0.0, 8.0 / 9.0), (a, 5.0 / 9.0)]
        }
        4 => {
            let a = (3.0 / 7.0 - 2.0 / 7.0 * (6.0f64 / 5.0).sqrt()).sqrt();
            let b = (3.0 / 7.0 + 2.0 / 7.0 * (6.0f64 / 5.0).sqrt()).sqrt();
            let wa = (18.0 + 30f64.sqrt()) / 36.0;
            let wb = (18.0 - 30f64.sqrt()) / 36.0;
            vec![(-b, wb), (-a, wa), (a, wa), (b, wb)]
        }
        _ => panic!("gauss({n}) not tabulated"),
    }
}

/// Physical derivatives, |J| and the mapped point at (ξ, η).
fn map_el(x: &[P2; 9], xi: f64, eta: f64) -> ([f64; 9], [[f64; 2]; 9], f64, P2) {
    let (n, d) = q9(xi, eta);
    let mut j = [[0.0; 2]; 2]; // j[a][b] = ∂x_a/∂ξ_b
    let mut p = [0.0; 2];
    for a in 0..9 {
        for c in 0..2 {
            p[c] += n[a] * x[a][c];
            for b in 0..2 {
                j[c][b] += d[a][b] * x[a][c];
            }
        }
    }
    let det = j[0][0] * j[1][1] - j[0][1] * j[1][0];
    let inv = [[j[1][1] / det, -j[0][1] / det], [-j[1][0] / det, j[0][0] / det]];
    let mut g = [[0.0; 2]; 9]; // ∂N/∂r, ∂N/∂z
    for a in 0..9 {
        for c in 0..2 {
            g[a][c] = d[a][0] * inv[0][c] + d[a][1] * inv[1][c];
        }
    }
    (n, g, det, p)
}

// ======================================================= harmonic elasticity

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Series {
    /// u_r, u_z ∝ cos nθ; u_θ ∝ sin nθ.
    Sym,
    /// u_r, u_z ∝ sin nθ; u_θ ∝ cos nθ.
    Anti,
}

#[derive(Clone, Copy, Debug)]
pub struct Harmonic {
    pub n: u32,
    pub series: Series,
}

impl Harmonic {
    /// θ-integrals of the squared angular functions: (group A = U, W and the
    /// strains ε_r, ε_z, ε_θ, γ_rz) and (group B = V and γ_rθ, γ_zθ).
    fn theta_weights(&self) -> (f64, f64) {
        let full = if self.n == 0 { 2.0 * PI } else { PI };
        let zero = if self.n == 0 { 0.0 } else { PI };
        match self.series {
            Series::Sym => (full, zero),
            Series::Anti => (zero, full),
        }
    }
}

/// The six strain rows for one node with shape value `nv` and physical
/// derivatives `g` at radius `r`, DOF order [U, W, V]. Rows: ε_r, ε_z, ε_θ,
/// γ_rz, γ_rθ, γ_zθ — angular factors removed (see module docs).
fn b_rows(h: &Harmonic, nv: f64, g: [f64; 2], r: f64) -> [[f64; 3]; 6] {
    let n = h.n as f64;
    let sgn = match h.series {
        Series::Sym => 1.0,
        Series::Anti => -1.0,
    };
    let nr = nv / r;
    [
        [g[0], 0.0, 0.0],
        [0.0, g[1], 0.0],
        [nr, 0.0, sgn * n * nr],
        [g[1], g[0], 0.0],
        [-sgn * n * nr, 0.0, g[0] - nr],
        [0.0, -sgn * n * nr, g[1]],
    ]
}

fn d_iso(e: f64, nu: f64) -> [[f64; 6]; 6] {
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

/// Traction amplitude on a tagged boundary: `(T_r, T_z, T_θ)` at a point.
pub type TractionFn<'a> = &'a dyn Fn(&'static str, P2) -> Option<[f64; 3]>;

pub struct AxiProblem<'a> {
    pub mesh: &'a Mesh2,
    pub e: f64,
    pub nu: f64,
    pub harm: Harmonic,
    /// Tags whose nodes are fully fixed (all three amplitudes zero).
    pub fixed_tags: &'a [&'static str],
    /// Tags whose nodes have u_z = 0 only (symmetry plane z = const).
    pub zsym_tags: &'a [&'static str],
    /// Tag of the symmetry axis r = 0 (regularity conditions applied there).
    pub axis_tag: &'static str,
    pub traction: TractionFn<'a>,
}

pub struct AxiSolution {
    /// Per node [U, W, V].
    pub u: Vec<[f64; 3]>,
    pub dofs: usize,
    pub profile_entries: usize,
}

/// Reverse Cuthill–McKee node order (deterministic: ties by degree, then id).
fn rcm(nn: usize, elems: &[[u32; 9]]) -> Vec<usize> {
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
    let mut order: Vec<usize> = Vec::with_capacity(nn);
    let mut seen = vec![false; nn];
    while order.len() < nn {
        // Pseudo-peripheral start: min degree unseen node, then two BFS sweeps.
        let mut start = (0..nn).filter(|&i| !seen[i]).min_by_key(|&i| (deg[i], i)).unwrap();
        for _ in 0..2 {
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
            let far = level[last];
            start = (0..nn)
                .filter(|&i| level[i] == far)
                .min_by_key(|&i| (deg[i], i))
                .unwrap_or(last);
        }
        let mut q = std::collections::VecDeque::new();
        seen[start] = true;
        q.push_back(start);
        while let Some(v) = q.pop_front() {
            order.push(v);
            let mut nb: Vec<usize> =
                adj[v].iter().map(|&w| w as usize).filter(|&w| !seen[w]).collect();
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

/// Symmetric positive-definite skyline (profile) matrix, upper triangle by
/// columns, factorised in place as `A = UᵀU`.
pub struct Skyline {
    pub n: usize,
    first: Vec<usize>,
    ptr: Vec<usize>,
    pub a: Vec<f64>,
}

impl Skyline {
    pub fn new(first: Vec<usize>) -> Self {
        let n = first.len();
        let mut ptr = vec![0usize; n + 1];
        for j in 0..n {
            ptr[j + 1] = ptr[j] + (j - first[j] + 1);
        }
        let a = vec![0.0; ptr[n]];
        Self { n, first, ptr, a }
    }
    #[inline]
    pub fn add(&mut self, i: usize, j: usize, v: f64) {
        let (i, j) = if i <= j { (i, j) } else { (j, i) };
        debug_assert!(i >= self.first[j]);
        self.a[self.ptr[j] + i - self.first[j]] += v;
    }
    pub fn entries(&self) -> usize {
        self.a.len()
    }
    /// In-place Cholesky. Returns the first non-positive pivot on failure.
    pub fn factor(&mut self) -> Result<(), usize> {
        for j in 0..self.n {
            let fj = self.first[j];
            let pj = self.ptr[j];
            for i in fj..j {
                let fi = self.first[i];
                let pi = self.ptr[i];
                let k0 = fi.max(fj);
                let mut s = 0.0;
                // Σ_k U_ki U_kj over the overlap of the two columns.
                let ci = &self.a[pi + (k0 - fi)..pi + (i - fi)];
                let cj = &self.a[pj + (k0 - fj)..pj + (i - fj)];
                for (x, y) in ci.iter().zip(cj) {
                    s += x * y;
                }
                let uii = self.a[pi + (i - fi)];
                let idx = pj + (i - fj);
                self.a[idx] = (self.a[idx] - s) / uii;
            }
            let col = &self.a[pj..pj + (j - fj)];
            let s: f64 = col.iter().map(|x| x * x).sum();
            let d = self.a[pj + (j - fj)] - s;
            if d <= 0.0 || !d.is_finite() {
                return Err(j);
            }
            self.a[pj + (j - fj)] = d.sqrt();
        }
        Ok(())
    }
    pub fn solve(&self, b: &mut [f64]) {
        // Uᵀ y = b.
        for j in 0..self.n {
            let fj = self.first[j];
            let pj = self.ptr[j];
            let mut s = b[j];
            for k in fj..j {
                s -= self.a[pj + k - fj] * b[k];
            }
            b[j] = s / self.a[pj + j - fj];
        }
        // U x = y.
        for j in (0..self.n).rev() {
            let fj = self.first[j];
            let pj = self.ptr[j];
            b[j] /= self.a[pj + j - fj];
            let xj = b[j];
            for k in fj..j {
                b[k] -= self.a[pj + k - fj] * xj;
            }
        }
    }
}

/// Local DOF → (global DOF, sign); `None` = constrained to zero.
type DofMap = Vec<Option<(usize, f64)>>;

pub fn solve_axi(p: &AxiProblem) -> Result<AxiSolution, String> {
    let m = p.mesh;
    let nn = m.nodes.len();
    let perm = rcm(nn, &m.elems);
    let (wa, wb) = p.harm.theta_weights();

    // Constraint classification per node.
    let mut fixed = vec![[false; 3]; nn];
    let mut on_axis = vec![false; nn];
    let side_nodes = |side: u8| -> [usize; 3] {
        match side {
            0 => [0, 4, 1],
            1 => [1, 5, 2],
            2 => [2, 6, 3],
            _ => [3, 7, 0],
        }
    };
    for s in &m.bnd {
        let e = &m.elems[s.elem as usize];
        for &k in &side_nodes(s.side) {
            let nd = e[k] as usize;
            if p.fixed_tags.contains(&s.tag) {
                fixed[nd] = [true; 3];
            }
            if p.zsym_tags.contains(&s.tag) {
                fixed[nd][1] = true;
            }
            if s.tag == p.axis_tag {
                on_axis[nd] = true;
            }
        }
    }
    // Modes whose θ-weight vanishes carry no stiffness: pin them.
    for f in fixed.iter_mut() {
        if wa == 0.0 {
            f[0] = true;
            f[1] = true;
        }
        if wb == 0.0 {
            f[2] = true;
        }
    }
    // Axis regularity (single-valued Cartesian displacement at r = 0).
    //   n = 0 sym: U = 0.   n = 0 anti: V = 0.
    //   n = 1 sym: W = 0, V = −U.   n = 1 anti: W = 0, V = U.   n ≥ 2: all 0.
    let mut tie = vec![0.0f64; nn]; // V = tie·U at axis nodes (0 = no tie)
    for i in 0..nn {
        if !on_axis[i] {
            continue;
        }
        match (p.harm.n, p.harm.series) {
            (0, Series::Sym) => fixed[i][0] = true,
            (0, Series::Anti) => fixed[i][2] = true,
            (1, s) => {
                fixed[i][1] = true;
                if !fixed[i][0] && !fixed[i][2] {
                    tie[i] = if s == Series::Sym { -1.0 } else { 1.0 };
                } else {
                    fixed[i][0] = true;
                    fixed[i][2] = true;
                }
            }
            _ => fixed[i] = [true; 3],
        }
    }
    let ndof = 3 * nn;
    let dmap = |node: usize, c: usize| -> Option<(usize, f64)> {
        if fixed[node][c] {
            return None;
        }
        if c == 2 && tie[node] != 0.0 {
            return Some((3 * perm[node], tie[node]));
        }
        Some((3 * perm[node] + c, 1.0))
    };

    // Profile.
    let mut first: Vec<usize> = (0..ndof).collect();
    for e in &m.elems {
        let mut ds: Vec<usize> = Vec::with_capacity(27);
        for &nd in e {
            for c in 0..3 {
                if let Some((g, _)) = dmap(nd as usize, c) {
                    ds.push(g);
                }
            }
        }
        let lo = *ds.iter().min().unwrap_or(&0);
        for &g in &ds {
            first[g] = first[g].min(lo);
        }
    }
    let mut k = Skyline::new(first);
    let mut f = vec![0.0f64; ndof];
    let d = d_iso(p.e, p.nu);
    let gp = gauss(4);

    for e in &m.elems {
        let x: [P2; 9] = std::array::from_fn(|a| m.nodes[e[a] as usize]);
        let map: DofMap =
            (0..27).map(|l| dmap(e[l / 3] as usize, l % 3)).collect();
        let mut ke = [[0.0f64; 27]; 27];
        for &(xi, wx) in &gp {
            for &(eta, wy) in &gp {
                let (n, g, det, pt) = map_el(&x, xi, eta);
                let r = pt[0];
                let w = wx * wy * det.abs() * r;
                // B: 6 × 27.
                let mut b = [[0.0f64; 27]; 6];
                for a in 0..9 {
                    let rows = b_rows(&p.harm, n[a], g[a], r);
                    for (i, row) in rows.iter().enumerate() {
                        for c in 0..3 {
                            b[i][3 * a + c] = row[c];
                        }
                    }
                }
                // DB with the θ-weights per strain group.
                let mut db = [[0.0f64; 27]; 6];
                for i in 0..6 {
                    let th = if i < 4 { wa } else { wb };
                    for c in 0..27 {
                        let mut s = 0.0;
                        for kk in 0..6 {
                            s += d[i][kk] * b[kk][c];
                        }
                        db[i][c] = s * th;
                    }
                }
                for a in 0..27 {
                    for c in a..27 {
                        let mut s = 0.0;
                        for i in 0..6 {
                            s += b[i][a] * db[i][c];
                        }
                        ke[a][c] += s * w;
                    }
                }
            }
        }
        for a in 0..27 {
            let Some((ga, sa)) = map[a] else { continue };
            for c in a..27 {
                let Some((gc, sc)) = map[c] else { continue };
                let v = ke[a][c] * sa * sc;
                if ga == gc && a != c {
                    k.add(ga, gc, 2.0 * v);
                } else {
                    k.add(ga, gc, v);
                }
            }
        }
    }

    // Tractions (consistent loads, 4-point Gauss along each loaded side).
    let g1 = gauss(4);
    for s in &m.bnd {
        let e = &m.elems[s.elem as usize];
        let x: [P2; 9] = std::array::from_fn(|a| m.nodes[e[a] as usize]);
        for &(t, w) in &g1 {
            let (xi, eta) = match s.side {
                0 => (t, -1.0),
                1 => (1.0, t),
                2 => (-t, 1.0),
                _ => (-1.0, -t),
            };
            let (n, d) = q9(xi, eta);
            let mut pt = [0.0; 2];
            let mut dt = [0.0; 2]; // tangent along the side parameter
            let tang = match s.side {
                0 => [1.0, 0.0],
                1 => [0.0, 1.0],
                2 => [-1.0, 0.0],
                _ => [0.0, -1.0],
            };
            for a in 0..9 {
                for c in 0..2 {
                    pt[c] += n[a] * x[a][c];
                    dt[c] += (d[a][0] * tang[0] + d[a][1] * tang[1]) * x[a][c];
                }
            }
            let Some(tr) = (p.traction)(s.tag, pt) else { continue };
            let ds = (dt[0] * dt[0] + dt[1] * dt[1]).sqrt();
            let r = pt[0];
            for a in 0..9 {
                let nd = e[a] as usize;
                // DOF order [U, W, V]; traction order (T_r, T_z, T_θ).
                for (c, tv, th) in [(0usize, tr[0], wa), (1, tr[1], wa), (2, tr[2], wb)] {
                    if let Some((g, sg)) = dmap(nd, c) {
                        f[g] += sg * n[a] * tv * th * r * ds * w;
                    }
                }
            }
        }
    }
    // Unused DOFs (fixed, or tied away) get a unit diagonal.
    let mut used = vec![false; ndof];
    for nd in 0..nn {
        for c in 0..3 {
            if let Some((g, _)) = dmap(nd, c) {
                used[g] = true;
            }
        }
    }
    for g in 0..ndof {
        if !used[g] {
            k.add(g, g, 1.0);
        }
    }
    let entries = k.entries();
    k.factor().map_err(|j| format!("non-positive pivot at dof {j}"))?;
    k.solve(&mut f);
    let mut u = vec![[0.0f64; 3]; nn];
    for nd in 0..nn {
        for c in 0..3 {
            if let Some((g, sg)) = dmap(nd, c) {
                u[nd][c] = sg * f[g];
            }
        }
    }
    Ok(AxiSolution { u, dofs: used.iter().filter(|&&x| x).count(), profile_entries: entries })
}

/// Stress amplitudes at local (ξ, η) of element `e`: `([σ_r, σ_z, σ_θ, τ_rz],
/// [τ_rθ, τ_zθ])`, and the physical point.
pub fn stress_at(p: &AxiProblem, sol: &AxiSolution, e: usize, xi: f64, eta: f64) -> ([f64; 4], [f64; 2], P2) {
    let m = p.mesh;
    let el = &m.elems[e];
    let x: [P2; 9] = std::array::from_fn(|a| m.nodes[el[a] as usize]);
    let (n, g, _det, pt) = map_el(&x, xi, eta);
    let r = pt[0].max(1e-12);
    let mut eps = [0.0f64; 6];
    for a in 0..9 {
        let rows = b_rows(&p.harm, n[a], g[a], r);
        let ua = sol.u[el[a] as usize];
        for i in 0..6 {
            eps[i] += rows[i][0] * ua[0] + rows[i][1] * ua[1] + rows[i][2] * ua[2];
        }
    }
    let d = d_iso(p.e, p.nu);
    let mut s = [0.0f64; 6];
    for i in 0..6 {
        for k in 0..6 {
            s[i] += d[i][k] * eps[k];
        }
    }
    ([s[0], s[1], s[2], s[3]], [s[4], s[5]], pt)
}

/// Full stress tensor at angle θ in Voigt order over the (r, θ, z) frame
/// mapped to [xx, yy, zz, xy, yz, zx] = [σ_r, σ_θ, σ_z, τ_rθ, τ_θz, τ_zr].
pub fn tensor_at(h: &Harmonic, a: [f64; 4], b: [f64; 2], theta: f64) -> [f64; 6] {
    let nt = h.n as f64 * theta;
    let (fa, fb) = match h.series {
        Series::Sym => (nt.cos(), nt.sin()),
        Series::Anti => (nt.sin(), nt.cos()),
    };
    [a[0] * fa, a[2] * fa, a[1] * fa, b[0] * fb, b[1] * fb, a[3] * fa]
}

/// Peak of a scalar of the stress tensor over boundary sides with `tag`,
/// sampled at `per_side` points per element side and, for n ≥ 1, over θ.
/// Returns (value, r, z, θ).
pub fn boundary_peak(
    p: &AxiProblem,
    sol: &AxiSolution,
    tag: &str,
    per_side: usize,
    scalar: &dyn Fn([f64; 6]) -> f64,
) -> (f64, f64, f64, f64) {
    let thetas: Vec<f64> = if p.harm.n == 0 {
        vec![0.0]
    } else {
        // Coarse sweep, then golden refinement around the best θ.
        (0..144).map(|k| 2.0 * PI * k as f64 / 144.0).collect()
    };
    let mut best = (f64::MIN, 0.0, 0.0, 0.0);
    for s in p.mesh.bnd.iter().filter(|s| s.tag == tag) {
        for k in 0..=per_side {
            let t = -1.0 + 2.0 * k as f64 / per_side as f64;
            let (xi, eta) = match s.side {
                0 => (t, -1.0),
                1 => (1.0, t),
                2 => (t, 1.0),
                _ => (-1.0, t),
            };
            let (a, b, pt) = stress_at(p, sol, s.elem as usize, xi, eta);
            let eval = |th: f64| scalar(tensor_at(&p.harm, a, b, th));
            let mut th_best = 0.0;
            let mut v_best = f64::MIN;
            for &th in &thetas {
                let v = eval(th);
                if v > v_best {
                    v_best = v;
                    th_best = th;
                }
            }
            if p.harm.n > 0 {
                let step = 2.0 * PI / 144.0;
                let (mut lo, mut hi) = (th_best - step, th_best + step);
                for _ in 0..60 {
                    let m1 = lo + 0.382 * (hi - lo);
                    let m2 = lo + 0.618 * (hi - lo);
                    if eval(m1) < eval(m2) {
                        lo = m1;
                    } else {
                        hi = m2;
                    }
                }
                let th = 0.5 * (lo + hi);
                let v = eval(th);
                if v > v_best {
                    v_best = v;
                    th_best = th;
                }
            }
            if v_best > best.0 {
                best = (v_best, pt[0], pt[1], th_best);
            }
        }
    }
    best
}

/// σ₁ (largest principal).
pub fn s1(t: [f64; 6]) -> f64 {
    filasim_core::stress::principals(t)[0]
}

/// von Mises.
pub fn vm(t: [f64; 6]) -> f64 {
    let [a, b, c, d, e, f] = t;
    (0.5 * ((a - b).powi(2) + (b - c).powi(2) + (c - a).powi(2)) + 3.0 * (d * d + e * e + f * f)).sqrt()
}

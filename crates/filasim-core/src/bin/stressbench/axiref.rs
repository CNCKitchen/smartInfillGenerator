// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 Stefan Hermann (CNC Kitchen) <stefan@cnckitchen.com>

//! Axisymmetric reference geometries and their Richardson ladders (E0.1).
//!
//! Every reference here is computed on a block-structured Q9 mesh family
//! whose curved edges are evaluated exactly (nodes on the true arc), refined
//! uniformly by r = 2 in parametric space, solved directly, and extrapolated.
//! A reference is ACCEPTED only when its GCI is at most 1/5 of the tolerance it
//! has to resolve — the caller states that tolerance.

use crate::fem2d::{
    arc, boundary_peak, graded_line, line, s1, solve_axi, vm, AxiProblem, BlockMesher,
    Harmonic, Mesh2, Series, P2,
};
use crate::metrics::{richardson, Richardson};
use std::f64::consts::PI;

/// Exact last-element size of a graded edge (length `len`, `n` elements,
/// `grade(ratio)`), used to solve for the ratio that hits a target size.
fn last_size(len: f64, n: usize, ratio: f64) -> f64 {
    let g = crate::fem2d::grade(ratio);
    len * (1.0 - g(1.0 - 1.0 / n as f64))
}

/// Ratio (first/last) so that the LAST element of an `n`-element edge of
/// length `len` has size `target`. Bisection on log(ratio); deterministic.
pub fn ratio_for_last(len: f64, n: usize, target: f64) -> f64 {
    let (mut lo, mut hi) = (0.0f64, 12.0f64); // ln(ratio)
    for _ in 0..200 {
        let mid = 0.5 * (lo + hi);
        if last_size(len, n, mid.exp()) > target {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    (0.5 * (lo + hi)).exp()
}

/// The stepped shaft: big radius `rb` over z ∈ [0, zs], shoulder plane at
/// z = zs, concave fillet radius `rf` blending into the small radius `rs`
/// at z = zs + rf, small shaft to z = len. Fixed at z = 0, loaded on z = len.
///
/// Tags: "fixed", "load", "axis", "fillet", "free". Nine blocks, polar
/// around the fillet centre (see [`Shaft::mesh`]).
#[derive(Clone, Copy, Debug)]
pub struct Shaft {
    pub rb: f64,
    pub rs: f64,
    pub rf: f64,
    pub zs: f64,
    pub len: f64,
}

impl Shaft {
    /// Polar layout around the fillet centre C. The fillet arc is split at
    /// 225° into two 45° arcs; each is the inner edge of a quad whose sides
    /// are RAYS from C (perpendicular to the arc), so no block corner on the
    /// arc is degenerate. (A layout whose internal edges run along the
    /// shoulder-plane and small-cylinder extensions meets the arc at zero
    /// angle — the arc is tangent to both — and gives garbage peaks.)
    ///
    /// ```text
    ///   z ↑   o3 ── t1 ── t2          (load face z = len)
    ///         │ S1 │  S2  │
    ///         o2 ── bp ── b            b = arc end on r = rs
    ///         │ L1 │ F2  ╱ (arc 180°→225°)
    ///         │    │   mm
    ///         │    │ F1  ╲ (arc 225°→270°)    a ── s_hi  (shoulder plane)
    ///         o1 ── k ──────── ap ─── SR ── s_lo
    ///         │ Bc1 │   Bc2    │  Bc3       │
    ///         o0 ── q1 ─────── q2 ───────── q3   (fixed face z = 0)  → r
    /// ```
    pub fn mesh(&self, level: u32) -> Mesh2 {
        let Shaft { rb, rs, rf, zs, len } = *self;
        assert!(rf < rs && rs + rf < rb, "fillet does not fit the polar layout");
        // Level-0 counts. Far field deliberately coarse: bandwidth is set by
        // the cross-section width, and the far field carries no peak.
        let na = 3usize; // each 45° half-arc
        let nrad = 3usize; // radial across the fillet blocks
        let nsh = 2usize; // shoulder ring radial (rs+rf → rb)
        let ncore = 2usize; // core radial (0 → rs−rf)
        let (nz1, nz2) = (6usize, 8usize);
        let c = [rs + rf, zs + rf];
        let arc_h = 0.25 * PI * rf / na as f64;
        let mid = 2.0 * rf / na as f64;

        let mut m = BlockMesher::new();
        let pa = [rs + rf, zs];
        let pb = [rs, zs + rf];
        let am = 1.25 * PI;
        let pm = [c[0] + rf * am.cos(), c[1] + rf * am.sin()];
        let pk = [rs - rf, zs - rf];
        let pap = [rs + rf, zs - rf];
        let pbp = [rs - rf, zs + rf];
        let (pslo, pshi) = ([rb, zs - rf], [rb, zs]);
        let (po0, po1, po2, po3) = ([0.0, 0.0], [0.0, zs - rf], [0.0, zs + rf], [0.0, len]);
        let (pq1, pq2, pq3) = ([rs - rf, 0.0], [rs + rf, 0.0], [rb, 0.0]);
        let (pt1, pt2) = ([rs - rf, len], [rs, len]);
        let [a, b, mm, k, ap, bp, slo, shi, o0, o1, o2, o3, q1, q2, q3, t1, t2] =
            [pa, pb, pm, pk, pap, pbp, pslo, pshi, po0, po1, po2, po3, pq1, pq2, pq3, pt1, pt2]
                .map(|p| m.vert(p));

        let g_ray = ratio_for_last((2.0 * 2f64.sqrt() - 1.0) * rf, nrad, arc_h);
        let g_rf = ratio_for_last(rf, nrad, arc_h);
        let g_z1 = ratio_for_last(zs - rf, nz1, mid);
        let g_core = ratio_for_last(rs - rf, ncore, mid);
        let g_sh = 1.0 / ratio_for_last(rb - rs - rf, nsh, 1.5 * arc_h);
        let g_z2 = 1.0 / ratio_for_last(len - zs - rf, nz2, mid);

        // z = 0 (fixed).
        let e_o0q1 = m.edge(o0, q1, ncore, "fixed", graded_line(po0, pq1, g_core));
        let e_q1q2 = m.edge(q1, q2, na, "fixed", line(pq1, pq2));
        let e_q2q3 = m.edge(q2, q3, nsh, "fixed", graded_line(pq2, pq3, g_sh));
        // Verticals 0 → zs − rf.
        let e_o0o1 = m.edge(o0, o1, nz1, "axis", graded_line(po0, po1, g_z1));
        let e_q1k = m.edge(q1, k, nz1, "int", graded_line(pq1, pk, g_z1));
        let e_q2ap = m.edge(q2, ap, nz1, "int", graded_line(pq2, pap, g_z1));
        let e_q3slo = m.edge(q3, slo, nz1, "free", graded_line(pq3, pslo, g_z1));
        // z = zs − rf.
        let e_o1k = m.edge(o1, k, ncore, "int", graded_line(po1, pk, g_core));
        let e_kap = m.edge(k, ap, na, "int", line(pk, pap));
        let e_apslo = m.edge(ap, slo, nsh, "int", graded_line(pap, pslo, g_sh));
        // Shoulder ring.
        let e_apa = m.edge(ap, a, nrad, "int", graded_line(pap, pa, g_rf));
        let e_sloshi = m.edge(slo, shi, nrad, "free", graded_line(pslo, pshi, g_rf));
        let e_ashi = m.edge(a, shi, nsh, "free", graded_line(pa, pshi, g_sh));
        // Fillet blocks.
        let e_kmm = m.edge(k, mm, nrad, "int", graded_line(pk, pm, g_ray));
        let e_mma = m.edge(mm, a, na, "fillet", arc(c, rf, am, 1.5 * PI));
        let e_mmb = m.edge(mm, b, na, "fillet", arc(c, rf, am, PI));
        let e_kbp = m.edge(k, bp, na, "int", line(pk, pbp));
        let e_bpb = m.edge(bp, b, nrad, "int", graded_line(pbp, pb, g_rf));
        // Core beside the fillet and the small section.
        let e_o1o2 = m.edge(o1, o2, na, "axis", line(po1, po2));
        let e_o2bp = m.edge(o2, bp, ncore, "int", graded_line(po2, pbp, g_core));
        let e_o2o3 = m.edge(o2, o3, nz2, "axis", graded_line(po2, po3, g_z2));
        let e_bpt1 = m.edge(bp, t1, nz2, "int", graded_line(pbp, pt1, g_z2));
        let e_bt2 = m.edge(b, t2, nz2, "free", graded_line(pb, pt2, g_z2));
        let e_o3t1 = m.edge(o3, t1, ncore, "load", graded_line(po3, pt1, g_core));
        let e_t1t2 = m.edge(t1, t2, nrad, "load", graded_line(pt1, pt2, g_rf));

        let f = |e: usize| (e, false);
        m.block(f(e_o0q1), f(e_q1k), f(e_o1k), f(e_o0o1)); // Bc1
        m.block(f(e_q1q2), f(e_q2ap), f(e_kap), f(e_q1k)); // Bc2
        m.block(f(e_q2q3), f(e_q3slo), f(e_apslo), f(e_q2ap)); // Bc3
        m.block(f(e_apslo), f(e_sloshi), f(e_ashi), f(e_apa)); // SR
        m.block(f(e_kap), f(e_apa), f(e_mma), f(e_kmm)); // F1
        m.block(f(e_kmm), f(e_mmb), f(e_bpb), f(e_kbp)); // F2
        m.block(f(e_o1k), f(e_kbp), f(e_o2bp), f(e_o1o2)); // L1
        m.block(f(e_o2bp), f(e_bpt1), f(e_o3t1), f(e_o2o3)); // S1
        m.block(f(e_bpb), f(e_bt2), f(e_t1t2), f(e_bpt1)); // S2
        m.build(level)
    }

    pub fn end_area(&self) -> f64 {
        PI * self.rs * self.rs
    }
}

/// Stefan's grooved shaft (`shaftWithGroove.step`): radius `r` on
/// z ∈ [0, len] with a semicircular groove of radius `rg` whose centre lies ON
/// the surface at z = zg (root radius r − rg; the groove meets the cylinder at
/// a 90° convex edge). Fixed at z = 0, loaded on z = len.
///
/// Tags: "fixed", "load", "axis", "groove", "free". Fourteen blocks: a polar
/// half-ring rg → 2 rg around the groove centre C (four 45° blocks whose sides
/// are rays from C), four transition blocks out to the box
/// [r − 4 rg, r] × [zg − 4 rg, zg + 4 rg], two core blocks beside the box and
/// two blocks above and below it.
///
/// ```text
///   z ↑  O50 ──────── T4 ──── T6        (load face z = len)
///        │    Uc      │  Uo   │
///        O27 ──────── Btl ─── Bt
///        │    K2      │ T2 ╲T1│ A90
///        O25 ──────── Bml ─A180 (P1..P4 polar, groove arc G90…G270)
///        │    K1      │ T3 ╱T4│ A270
///        O23 ──────── Bbl ─── Bb
///        │    Lc      │  Lo   │
///        O0 ───────── L4 ──── L6         (fixed face z = 0)   → r
/// ```
#[derive(Clone, Copy, Debug)]
pub struct Groove {
    pub r: f64,
    pub rg: f64,
    pub zg: f64,
    pub len: f64,
}

impl Groove {
    pub fn mesh(&self, level: u32) -> Mesh2 {
        let Groove { r, rg, zg, len } = *self;
        let (ro, w) = (2.0 * rg, 4.0 * rg);
        assert!(w < r && zg - w > 0.0 && zg + w < len, "groove does not fit the block layout");
        // Level-0 counts.
        let na = 3usize; // each 45° arc, the box sides
        let nrad = 3usize; // polar rg → ro
        let nt = 3usize; // transition ro → box
        let ncore = 3usize; // core radial 0 → r − w
        let nz = 8usize; // above / below the box
        let c = [r, zg];
        let arc_h = 0.25 * PI * rg / na as f64;
        let outer_h = 0.25 * PI * ro / na as f64;
        let box_h = w / na as f64;
        let pol = |rad: f64, deg: f64| -> P2 { [c[0] + rad * deg.to_radians().cos(), c[1] + rad * deg.to_radians().sin()] };

        let mut m = BlockMesher::new();
        let gp: [P2; 5] = std::array::from_fn(|k| pol(rg, 90.0 + 45.0 * k as f64));
        let ap: [P2; 5] = std::array::from_fn(|k| pol(ro, 90.0 + 45.0 * k as f64));
        let g = gp.map(|p| m.vert(p));
        let a = ap.map(|p| m.vert(p));
        let (pbt, pbtl, pbml, pbbl, pbb) = ([r, zg + w], [r - w, zg + w], [r - w, zg], [r - w, zg - w], [r, zg - w]);
        let (po0, po23, po25, po27, po50) = ([0.0, 0.0], [0.0, zg - w], [0.0, zg], [0.0, zg + w], [0.0, len]);
        let (pl4, pl6, pt4, pt6) = ([r - w, 0.0], [r, 0.0], [r - w, len], [r, len]);
        let [bt, btl, bml, bbl, bb, o0, o23, o25, o27, o50, l4, l6, t4, t6] =
            [pbt, pbtl, pbml, pbbl, pbb, po0, po23, po25, po27, po50, pl4, pl6, pt4, pt6].map(|p| m.vert(p));

        // First element at the start of the edge = `first` (the grading
        // helper hits the LAST element; the inverse ratio mirrors it).
        let first = |a: P2, b: P2, n: usize, size: f64| {
            let l = ((b[0] - a[0]).powi(2) + (b[1] - a[1]).powi(2)).sqrt();
            graded_line(a, b, 1.0 / ratio_for_last(l, n, size))
        };
        let last = |a: P2, b: P2, n: usize, size: f64| {
            let l = ((b[0] - a[0]).powi(2) + (b[1] - a[1]).powi(2)).sqrt();
            graded_line(a, b, ratio_for_last(l, n, size))
        };

        // Groove arcs and the outer polar arcs, 90° → 270° in 45° steps.
        let ga: [usize; 4] = std::array::from_fn(|k| {
            let (t0, t1) = ((90.0 + 45.0 * k as f64).to_radians(), (135.0 + 45.0 * k as f64).to_radians());
            m.edge(g[k], g[k + 1], na, "groove", arc(c, rg, t0, t1))
        });
        let oa: [usize; 4] = std::array::from_fn(|k| {
            let (t0, t1) = ((90.0 + 45.0 * k as f64).to_radians(), (135.0 + 45.0 * k as f64).to_radians());
            m.edge(a[k], a[k + 1], na, "int", arc(c, ro, t0, t1))
        });
        // Rays G → A; the 90° and 270° rays lie on the cylinder surface.
        let ray: [usize; 5] = std::array::from_fn(|k| {
            let tag = if k == 0 || k == 4 { "free" } else { "int" };
            m.edge(g[k], a[k], nrad, tag, first(gp[k], ap[k], nrad, arc_h))
        });
        // Transition A → box.
        let s_top = m.edge(a[0], bt, nt, "free", first(ap[0], pbt, nt, outer_h));
        let d135 = m.edge(a[1], btl, nt, "int", first(ap[1], pbtl, nt, outer_h));
        let d180 = m.edge(a[2], bml, nt, "int", first(ap[2], pbml, nt, outer_h));
        let d225 = m.edge(a[3], bbl, nt, "int", first(ap[3], pbbl, nt, outer_h));
        let s_bot = m.edge(a[4], bb, nt, "free", first(ap[4], pbb, nt, outer_h));
        // Box sides.
        let e_bt = m.edge(btl, bt, na, "int", line(pbtl, pbt));
        let e_blu = m.edge(bml, btl, na, "int", line(pbml, pbtl));
        let e_bll = m.edge(bbl, bml, na, "int", line(pbbl, pbml));
        let e_bb = m.edge(bbl, bb, na, "int", line(pbbl, pbb));
        // Core beside the box.
        let k23 = m.edge(o23, bbl, ncore, "int", last(po23, pbbl, ncore, box_h));
        let k25 = m.edge(o25, bml, ncore, "int", last(po25, pbml, ncore, box_h));
        let k27 = m.edge(o27, btl, ncore, "int", last(po27, pbtl, ncore, box_h));
        let ax_l = m.edge(o23, o25, na, "axis", line(po23, po25));
        let ax_u = m.edge(o25, o27, na, "axis", line(po25, po27));
        // Above the box (graded from the box up) and below it.
        let ax_top = m.edge(o27, o50, nz, "axis", first(po27, po50, nz, box_h));
        let u4 = m.edge(btl, t4, nz, "int", first(pbtl, pt4, nz, box_h));
        let u6 = m.edge(bt, t6, nz, "free", first(pbt, pt6, nz, box_h));
        let ld_c = m.edge(o50, t4, ncore, "load", last(po50, pt4, ncore, box_h));
        let ld_o = m.edge(t4, t6, na, "load", line(pt4, pt6));
        let ax_bot = m.edge(o0, o23, nz, "axis", last(po0, po23, nz, box_h));
        let l4e = m.edge(l4, bbl, nz, "int", last(pl4, pbbl, nz, box_h));
        let l6e = m.edge(l6, bb, nz, "free", last(pl6, pbb, nz, box_h));
        let fx_c = m.edge(o0, l4, ncore, "fixed", last(po0, pl4, ncore, box_h));
        let fx_o = m.edge(l4, l6, na, "fixed", line(pl4, pl6));

        let f = |e: usize| (e, false);
        let rv = |e: usize| (e, true);
        // Polar blocks: bottom/top = rays, left = groove arc, right = outer arc.
        for k in 0..4 {
            m.block(f(ray[k]), f(oa[k]), f(ray[k + 1]), f(ga[k]));
        }
        m.block(f(oa[0]), f(d135), rv(e_bt), f(s_top)); // T1
        m.block(f(oa[1]), f(d180), rv(e_blu), f(d135)); // T2
        m.block(f(oa[2]), f(d225), rv(e_bll), f(d180)); // T3
        m.block(f(oa[3]), f(s_bot), f(e_bb), f(d225)); // T4
        m.block(f(k25), f(e_blu), f(k27), f(ax_u)); // K2
        m.block(f(k23), f(e_bll), f(k25), f(ax_l)); // K1
        m.block(f(k27), f(u4), f(ld_c), f(ax_top)); // Uc
        m.block(f(e_bt), f(u6), f(ld_o), f(u4)); // Uo
        m.block(f(fx_c), f(l4e), f(k23), f(ax_bot)); // Lc
        m.block(f(fx_o), f(l6e), f(e_bb), f(l4e)); // Lo
        m.build(level)
    }

    pub fn profile(&self) -> crate::geom::Profile {
        crate::geom::Profile::groove(self.r, self.rg, self.zg, self.len)
    }
}

/// A notched axisymmetric part the groove ladder can run on.
pub trait AxiPart {
    fn mesh(&self, level: u32) -> Mesh2;
    fn profile(&self) -> crate::geom::Profile;
    /// Radius of the loaded end face.
    fn r_load(&self) -> f64;
}

impl AxiPart for Groove {
    fn mesh(&self, level: u32) -> Mesh2 {
        Groove::mesh(self, level)
    }
    fn profile(&self) -> crate::geom::Profile {
        Groove::profile(self)
    }
    fn r_load(&self) -> f64 {
        self.r
    }
}

/// **U-notch** (DESIGN §28.3's held-out part): shaft radius `r`, a notch at
/// z = `zg` with parallel flanks 2·`rg` apart and a semicircular root of
/// radius `rg`, `depth` deep (root at r − depth). Same layout as [`Groove`]
/// with the polar ring centred `depth − rg` below the surface, plus flank
/// strips (S1/S2 above, S3/S4 below) and the end blocks U2/L2 between the
/// ring's box and the outer surface. "groove" tags the whole notch surface
/// (root arc AND flanks): the reference peak is sought over all of it.
pub struct UNotch {
    pub r: f64,
    pub rg: f64,
    pub depth: f64,
    pub zg: f64,
    pub len: f64,
}

impl UNotch {
    pub fn mesh(&self, level: u32) -> Mesh2 {
        let UNotch { r, rg, depth, zg, len } = *self;
        let rc = r - depth + rg;
        let (ro, w) = (2.0 * rg, 4.0 * rg);
        assert!(w < rc && depth > rg && zg - w > 0.0 && zg + w < len, "U-notch does not fit the block layout");
        let na = 3usize;
        let nrad = 3usize;
        let nt = 3usize;
        let ncore = 3usize;
        let nz = 8usize;
        // Flank elements over depth − rg, graded from the root junction.
        let nfl = ((depth - rg) / rg * 2.0).ceil().max(3.0) as usize;
        let c = [rc, zg];
        let arc_h = 0.25 * PI * rg / na as f64;
        let outer_h = 0.25 * PI * ro / na as f64;
        let box_h = w / na as f64;
        let pol = |rad: f64, deg: f64| -> P2 { [c[0] + rad * deg.to_radians().cos(), c[1] + rad * deg.to_radians().sin()] };

        let mut m = BlockMesher::new();
        let gp: [P2; 5] = std::array::from_fn(|k| pol(rg, 90.0 + 45.0 * k as f64));
        let ap: [P2; 5] = std::array::from_fn(|k| pol(ro, 90.0 + 45.0 * k as f64));
        let g = gp.map(|p| m.vert(p));
        let a = ap.map(|p| m.vert(p));
        let (pbt, pbtl, pbml, pbbl, pbb) = ([rc, zg + w], [rc - w, zg + w], [rc - w, zg], [rc - w, zg - w], [rc, zg - w]);
        let (po0, po23, po25, po27, po50) = ([0.0, 0.0], [0.0, zg - w], [0.0, zg], [0.0, zg + w], [0.0, len]);
        let (pl4, pl6, pt4, pt6) = ([rc - w, 0.0], [rc, 0.0], [rc - w, len], [rc, len]);
        let (pmt, pst, pbT, ptR) = ([r, zg + rg], [r, zg + ro], [r, zg + w], [r, len]);
        let (pmb, psb, pbB, plR) = ([r, zg - rg], [r, zg - ro], [r, zg - w], [r, 0.0]);
        let [bt, btl, bml, bbl, bb, o0, o23, o25, o27, o50, l4, l6, t4, t6] =
            [pbt, pbtl, pbml, pbbl, pbb, po0, po23, po25, po27, po50, pl4, pl6, pt4, pt6].map(|p| m.vert(p));
        let [mt, st, b_t, t_r, mb, sb, b_b, l_r] = [pmt, pst, pbT, ptR, pmb, psb, pbB, plR].map(|p| m.vert(p));

        let first = |a: P2, b: P2, n: usize, size: f64| {
            let l = ((b[0] - a[0]).powi(2) + (b[1] - a[1]).powi(2)).sqrt();
            graded_line(a, b, 1.0 / ratio_for_last(l, n, size))
        };
        let last = |a: P2, b: P2, n: usize, size: f64| {
            let l = ((b[0] - a[0]).powi(2) + (b[1] - a[1]).powi(2)).sqrt();
            graded_line(a, b, ratio_for_last(l, n, size))
        };

        let ga: [usize; 4] = std::array::from_fn(|k| {
            let (t0, t1) = ((90.0 + 45.0 * k as f64).to_radians(), (135.0 + 45.0 * k as f64).to_radians());
            m.edge(g[k], g[k + 1], na, "groove", arc(c, rg, t0, t1))
        });
        let oa: [usize; 4] = std::array::from_fn(|k| {
            let (t0, t1) = ((90.0 + 45.0 * k as f64).to_radians(), (135.0 + 45.0 * k as f64).to_radians());
            m.edge(a[k], a[k + 1], na, "int", arc(c, ro, t0, t1))
        });
        // All five rays are interior here: the 90°/270° ones face the strips.
        let ray: [usize; 5] = std::array::from_fn(|k| m.edge(g[k], a[k], nrad, "int", first(gp[k], ap[k], nrad, arc_h)));
        let s_top = m.edge(a[0], bt, nt, "int", first(ap[0], pbt, nt, outer_h));
        let d135 = m.edge(a[1], btl, nt, "int", first(ap[1], pbtl, nt, outer_h));
        let d180 = m.edge(a[2], bml, nt, "int", first(ap[2], pbml, nt, outer_h));
        let d225 = m.edge(a[3], bbl, nt, "int", first(ap[3], pbbl, nt, outer_h));
        let s_bot = m.edge(a[4], bb, nt, "int", first(ap[4], pbb, nt, outer_h));
        let e_bt = m.edge(btl, bt, na, "int", line(pbtl, pbt));
        let e_blu = m.edge(bml, btl, na, "int", line(pbml, pbtl));
        let e_bll = m.edge(bbl, bml, na, "int", line(pbbl, pbml));
        let e_bb = m.edge(bbl, bb, na, "int", line(pbbl, pbb));
        let k23 = m.edge(o23, bbl, ncore, "int", last(po23, pbbl, ncore, box_h));
        let k25 = m.edge(o25, bml, ncore, "int", last(po25, pbml, ncore, box_h));
        let k27 = m.edge(o27, btl, ncore, "int", last(po27, pbtl, ncore, box_h));
        let ax_l = m.edge(o23, o25, na, "axis", line(po23, po25));
        let ax_u = m.edge(o25, o27, na, "axis", line(po25, po27));
        let ax_top = m.edge(o27, o50, nz, "axis", first(po27, po50, nz, box_h));
        let u4 = m.edge(btl, t4, nz, "int", first(pbtl, pt4, nz, box_h));
        let u6 = m.edge(bt, t6, nz, "int", first(pbt, pt6, nz, box_h));
        let ld_c = m.edge(o50, t4, ncore, "load", last(po50, pt4, ncore, box_h));
        let ld_o = m.edge(t4, t6, na, "load", line(pt4, pt6));
        let ax_bot = m.edge(o0, o23, nz, "axis", last(po0, po23, nz, box_h));
        let l4e = m.edge(l4, bbl, nz, "int", last(pl4, pbbl, nz, box_h));
        let l6e = m.edge(l6, bb, nz, "int", last(pl6, pbb, nz, box_h));
        let fx_c = m.edge(o0, l4, ncore, "fixed", last(po0, pl4, ncore, box_h));
        let fx_o = m.edge(l4, l6, na, "fixed", line(pl4, pl6));
        // Flanks (notch surface) and the strips / end blocks beside them.
        let flank_t = m.edge(g[0], mt, nfl, "groove", first(gp[0], pmt, nfl, arc_h));
        let h_s1 = m.edge(a[0], st, nfl, "int", first(ap[0], pst, nfl, arc_h));
        let e_s1o = m.edge(mt, st, nrad, "free", first(pmt, pst, nrad, arc_h));
        let e_s2b = m.edge(bt, b_t, nfl, "int", first(pbt, pbT, nfl, arc_h));
        let e_s2o = m.edge(st, b_t, nt, "free", first(pst, pbT, nt, outer_h));
        let u8 = m.edge(b_t, t_r, nz, "free", first(pbT, ptR, nz, box_h));
        let ld_2 = m.edge(t6, t_r, nfl, "load", line(pt6, ptR));
        let flank_b = m.edge(g[4], mb, nfl, "groove", first(gp[4], pmb, nfl, arc_h));
        let h_s3 = m.edge(a[4], sb, nfl, "int", first(ap[4], psb, nfl, arc_h));
        let e_s3o = m.edge(mb, sb, nrad, "free", first(pmb, psb, nrad, arc_h));
        let e_s4b = m.edge(bb, b_b, nfl, "int", first(pbb, pbB, nfl, arc_h));
        let e_s4o = m.edge(b_b, sb, nt, "free", last(pbB, psb, nt, outer_h));
        let l8 = m.edge(l_r, b_b, nz, "free", last(plR, pbB, nz, box_h));
        let fx_2 = m.edge(l6, l_r, nfl, "fixed", line(pl6, plR));

        let f = |e: usize| (e, false);
        let rv = |e: usize| (e, true);
        for k in 0..4 {
            m.block(f(ray[k]), f(oa[k]), f(ray[k + 1]), f(ga[k]));
        }
        m.block(f(oa[0]), f(d135), rv(e_bt), f(s_top)); // T1
        m.block(f(oa[1]), f(d180), rv(e_blu), f(d135)); // T2
        m.block(f(oa[2]), f(d225), rv(e_bll), f(d180)); // T3
        m.block(f(oa[3]), f(s_bot), f(e_bb), f(d225)); // T4
        m.block(f(k25), f(e_blu), f(k27), f(ax_u)); // K2
        m.block(f(k23), f(e_bll), f(k25), f(ax_l)); // K1
        m.block(f(k27), f(u4), f(ld_c), f(ax_top)); // Uc
        m.block(f(e_bt), f(u6), f(ld_o), f(u4)); // Uo
        m.block(f(fx_c), f(l4e), f(k23), f(ax_bot)); // Lc
        m.block(f(fx_o), f(l6e), f(e_bb), f(l4e)); // Lo
        // Strips and end blocks, all counter-clockwise in (r, z).
        m.block(f(flank_t), f(e_s1o), f(h_s1), f(ray[0])); // S1: g0, mt, st, a0
        m.block(f(h_s1), f(e_s2o), f(e_s2b), f(s_top)); // S2: a0, st, bT, bt
        m.block(f(e_s2b), f(u8), f(ld_2), f(u6)); // U2: bt, bT, tR, t6
        m.block(f(ray[4]), f(h_s3), f(e_s3o), f(flank_b)); // S3: g4, a4, sb, mb
        m.block(f(e_s4b), f(e_s4o), f(h_s3), rv(s_bot)); // S4: bb, bB, sb, a4
        m.block(f(fx_2), f(l8), f(e_s4b), f(l6e)); // L2: l6, lR, bB, bb
        m.build(level)
    }

    pub fn profile(&self) -> crate::geom::Profile {
        crate::geom::Profile::unotch(self.r, self.rg, self.depth, self.zg, self.len)
    }
}

impl AxiPart for UNotch {
    fn mesh(&self, level: u32) -> Mesh2 {
        UNotch::mesh(self, level)
    }
    fn profile(&self) -> crate::geom::Profile {
        UNotch::profile(self)
    }
    fn r_load(&self) -> f64 {
        self.r
    }
}

/// **V-notch** (DESIGN §28.7's held-out part): [`UNotch`]'s layout with each
/// flank tilted `alpha` degrees off the radial plane, so the notch opens
/// outward. The root arc runs between the flanks' tangent points (90° + α …
/// 270° − α about the root centre); the flank strips follow the tilt. At
/// α = 0 it is the U-notch mesh, which the reference check uses.
#[derive(Clone, Copy, Debug)]
pub struct VNotch {
    pub r: f64,
    pub rg: f64,
    pub depth: f64,
    pub zg: f64,
    pub len: f64,
    /// Degrees, each flank off the radial plane (the notch opens by 2·alpha).
    pub alpha: f64,
}

impl VNotch {
    pub fn mesh(&self, level: u32) -> Mesh2 {
        let VNotch { r, rg, depth, zg, len, alpha } = *self;
        let rc = r - depth + rg;
        let (ro, w) = (2.0 * rg, 4.0 * rg);
        assert!(w < rc && depth > rg && zg - w > 0.0 && zg + w < len, "V-notch does not fit the block layout");
        assert!((0.0..30.0).contains(&alpha), "flank angle out of the layout's range");
        // The polar ring spans the root arc only: from the upper flank's
        // tangent point (90° + α) to the lower one's (270° − α), four sectors.
        let sector = (180.0 - 2.0 * alpha) / 4.0;
        let th = |k: usize| 90.0 + alpha + sector * k as f64;
        let ta = alpha.to_radians().tan();
        let na = 3usize;
        let nrad = 3usize;
        let nt = 3usize;
        let ncore = 3usize;
        let nz = 8usize;
        // Flank elements over depth − rg, graded from the root junction.
        let nfl = ((depth - rg) / rg * 2.0).ceil().max(3.0) as usize;
        let c = [rc, zg];
        let arc_h = sector.to_radians() * rg / na as f64;
        let outer_h = sector.to_radians() * ro / na as f64;
        let box_h = w / na as f64;
        let pol = |rad: f64, deg: f64| -> P2 { [c[0] + rad * deg.to_radians().cos(), c[1] + rad * deg.to_radians().sin()] };

        let mut m = BlockMesher::new();
        let gp: [P2; 5] = std::array::from_fn(|k| pol(rg, th(k)));
        let ap: [P2; 5] = std::array::from_fn(|k| pol(ro, th(k)));
        let g = gp.map(|p| m.vert(p));
        let a = ap.map(|p| m.vert(p));
        let (pbt, pbtl, pbml, pbbl, pbb) = ([rc, zg + w], [rc - w, zg + w], [rc - w, zg], [rc - w, zg - w], [rc, zg - w]);
        let (po0, po23, po25, po27, po50) = ([0.0, 0.0], [0.0, zg - w], [0.0, zg], [0.0, zg + w], [0.0, len]);
        let (pl4, pl6, pt4, pt6) = ([rc - w, 0.0], [rc, 0.0], [rc - w, len], [rc, len]);
        // Flank lines (and the strip lines beside them) leave the ring at the
        // tangent points, opening by α: z grows by tan α per mm of radius.
        let up = |p: P2| -> P2 { [r, p[1] + (r - p[0]) * ta] };
        let dn = |p: P2| -> P2 { [r, p[1] - (r - p[0]) * ta] };
        let (pmt, pst, pbT, ptR) = (up(gp[0]), up(ap[0]), [r, zg + w], [r, len]);
        let (pmb, psb, pbB, plR) = (dn(gp[4]), dn(ap[4]), [r, zg - w], [r, 0.0]);
        assert!(pmt[1] < pst[1] && pst[1] < pbT[1], "flank strips overrun the box");
        let [bt, btl, bml, bbl, bb, o0, o23, o25, o27, o50, l4, l6, t4, t6] =
            [pbt, pbtl, pbml, pbbl, pbb, po0, po23, po25, po27, po50, pl4, pl6, pt4, pt6].map(|p| m.vert(p));
        let [mt, st, b_t, t_r, mb, sb, b_b, l_r] = [pmt, pst, pbT, ptR, pmb, psb, pbB, plR].map(|p| m.vert(p));

        let first = |a: P2, b: P2, n: usize, size: f64| {
            let l = ((b[0] - a[0]).powi(2) + (b[1] - a[1]).powi(2)).sqrt();
            graded_line(a, b, 1.0 / ratio_for_last(l, n, size))
        };
        let last = |a: P2, b: P2, n: usize, size: f64| {
            let l = ((b[0] - a[0]).powi(2) + (b[1] - a[1]).powi(2)).sqrt();
            graded_line(a, b, ratio_for_last(l, n, size))
        };

        let ga: [usize; 4] = std::array::from_fn(|k| {
            let (t0, t1) = (th(k).to_radians(), th(k + 1).to_radians());
            m.edge(g[k], g[k + 1], na, "groove", arc(c, rg, t0, t1))
        });
        let oa: [usize; 4] = std::array::from_fn(|k| {
            let (t0, t1) = (th(k).to_radians(), th(k + 1).to_radians());
            m.edge(a[k], a[k + 1], na, "int", arc(c, ro, t0, t1))
        });
        // All five rays are interior here: the 90°/270° ones face the strips.
        let ray: [usize; 5] = std::array::from_fn(|k| m.edge(g[k], a[k], nrad, "int", first(gp[k], ap[k], nrad, arc_h)));
        let s_top = m.edge(a[0], bt, nt, "int", first(ap[0], pbt, nt, outer_h));
        let d135 = m.edge(a[1], btl, nt, "int", first(ap[1], pbtl, nt, outer_h));
        let d180 = m.edge(a[2], bml, nt, "int", first(ap[2], pbml, nt, outer_h));
        let d225 = m.edge(a[3], bbl, nt, "int", first(ap[3], pbbl, nt, outer_h));
        let s_bot = m.edge(a[4], bb, nt, "int", first(ap[4], pbb, nt, outer_h));
        let e_bt = m.edge(btl, bt, na, "int", line(pbtl, pbt));
        let e_blu = m.edge(bml, btl, na, "int", line(pbml, pbtl));
        let e_bll = m.edge(bbl, bml, na, "int", line(pbbl, pbml));
        let e_bb = m.edge(bbl, bb, na, "int", line(pbbl, pbb));
        let k23 = m.edge(o23, bbl, ncore, "int", last(po23, pbbl, ncore, box_h));
        let k25 = m.edge(o25, bml, ncore, "int", last(po25, pbml, ncore, box_h));
        let k27 = m.edge(o27, btl, ncore, "int", last(po27, pbtl, ncore, box_h));
        let ax_l = m.edge(o23, o25, na, "axis", line(po23, po25));
        let ax_u = m.edge(o25, o27, na, "axis", line(po25, po27));
        let ax_top = m.edge(o27, o50, nz, "axis", first(po27, po50, nz, box_h));
        let u4 = m.edge(btl, t4, nz, "int", first(pbtl, pt4, nz, box_h));
        let u6 = m.edge(bt, t6, nz, "int", first(pbt, pt6, nz, box_h));
        let ld_c = m.edge(o50, t4, ncore, "load", last(po50, pt4, ncore, box_h));
        let ld_o = m.edge(t4, t6, na, "load", line(pt4, pt6));
        let ax_bot = m.edge(o0, o23, nz, "axis", last(po0, po23, nz, box_h));
        let l4e = m.edge(l4, bbl, nz, "int", last(pl4, pbbl, nz, box_h));
        let l6e = m.edge(l6, bb, nz, "int", last(pl6, pbb, nz, box_h));
        let fx_c = m.edge(o0, l4, ncore, "fixed", last(po0, pl4, ncore, box_h));
        let fx_o = m.edge(l4, l6, na, "fixed", line(pl4, pl6));
        // Flanks (notch surface) and the strips / end blocks beside them.
        let flank_t = m.edge(g[0], mt, nfl, "groove", first(gp[0], pmt, nfl, arc_h));
        let h_s1 = m.edge(a[0], st, nfl, "int", first(ap[0], pst, nfl, arc_h));
        let e_s1o = m.edge(mt, st, nrad, "free", first(pmt, pst, nrad, arc_h));
        let e_s2b = m.edge(bt, b_t, nfl, "int", first(pbt, pbT, nfl, arc_h));
        let e_s2o = m.edge(st, b_t, nt, "free", first(pst, pbT, nt, outer_h));
        let u8 = m.edge(b_t, t_r, nz, "free", first(pbT, ptR, nz, box_h));
        let ld_2 = m.edge(t6, t_r, nfl, "load", line(pt6, ptR));
        let flank_b = m.edge(g[4], mb, nfl, "groove", first(gp[4], pmb, nfl, arc_h));
        let h_s3 = m.edge(a[4], sb, nfl, "int", first(ap[4], psb, nfl, arc_h));
        let e_s3o = m.edge(mb, sb, nrad, "free", first(pmb, psb, nrad, arc_h));
        let e_s4b = m.edge(bb, b_b, nfl, "int", first(pbb, pbB, nfl, arc_h));
        let e_s4o = m.edge(b_b, sb, nt, "free", last(pbB, psb, nt, outer_h));
        let l8 = m.edge(l_r, b_b, nz, "free", last(plR, pbB, nz, box_h));
        let fx_2 = m.edge(l6, l_r, nfl, "fixed", line(pl6, plR));

        let f = |e: usize| (e, false);
        let rv = |e: usize| (e, true);
        for k in 0..4 {
            m.block(f(ray[k]), f(oa[k]), f(ray[k + 1]), f(ga[k]));
        }
        m.block(f(oa[0]), f(d135), rv(e_bt), f(s_top)); // T1
        m.block(f(oa[1]), f(d180), rv(e_blu), f(d135)); // T2
        m.block(f(oa[2]), f(d225), rv(e_bll), f(d180)); // T3
        m.block(f(oa[3]), f(s_bot), f(e_bb), f(d225)); // T4
        m.block(f(k25), f(e_blu), f(k27), f(ax_u)); // K2
        m.block(f(k23), f(e_bll), f(k25), f(ax_l)); // K1
        m.block(f(k27), f(u4), f(ld_c), f(ax_top)); // Uc
        m.block(f(e_bt), f(u6), f(ld_o), f(u4)); // Uo
        m.block(f(fx_c), f(l4e), f(k23), f(ax_bot)); // Lc
        m.block(f(fx_o), f(l6e), f(e_bb), f(l4e)); // Lo
        // Strips and end blocks, all counter-clockwise in (r, z).
        m.block(f(flank_t), f(e_s1o), f(h_s1), f(ray[0])); // S1: g0, mt, st, a0
        m.block(f(h_s1), f(e_s2o), f(e_s2b), f(s_top)); // S2: a0, st, bT, bt
        m.block(f(e_s2b), f(u8), f(ld_2), f(u6)); // U2: bt, bT, tR, t6
        m.block(f(ray[4]), f(h_s3), f(e_s3o), f(flank_b)); // S3: g4, a4, sb, mb
        m.block(f(e_s4b), f(e_s4o), f(h_s3), rv(s_bot)); // S4: bb, bB, sb, a4
        m.block(f(fx_2), f(l8), f(e_s4b), f(l6e)); // L2: l6, lR, bB, bb
        m.build(level)
    }

    pub fn profile(&self) -> crate::geom::Profile {
        crate::geom::Profile::vnotch(self.r, self.rg, self.depth, self.zg, self.len, self.alpha)
    }
}

impl AxiPart for VNotch {
    fn mesh(&self, level: u32) -> Mesh2 {
        VNotch::mesh(self, level)
    }
    fn profile(&self) -> crate::geom::Profile {
        VNotch::profile(self)
    }
    fn r_load(&self) -> f64 {
        self.r
    }
}

/// One rung on any of the reference meshes: the load acts on "load" (end
/// face radius `r_load`), the peak is sought over sides tagged `peak_tag`.
fn solve_rung(mesh: &Mesh2, level: u32, r_load: f64, load: ShaftLoad, e: f64, nu: f64, peak_tag: &str) -> (Rung, crate::fem2d::AxiSolution) {
    let t0 = std::time::Instant::now();
    let trac = move |tag: &'static str, p: P2| -> Option<[f64; 3]> { (tag == "load").then(|| load.traction(r_load, p)) };
    let prob = AxiProblem { mesh, e, nu, harm: load.harmonic(), fixed_tags: &["fixed"], zsym_tags: &[], axis_tag: "axis", traction: &trac };
    let sol = solve_axi(&prob).expect("axisymmetric solve");
    let (v1, rr, z, th) = boundary_peak(&prob, &sol, peak_tag, 24, &s1);
    let (v2, ..) = boundary_peak(&prob, &sol, peak_tag, 24, &vm);
    let rung = Rung { level, elems: mesh.elems.len(), dofs: sol.dofs, s1: v1, seqv: v2, at: (rr, z, th), secs: t0.elapsed().as_secs_f64() };
    (rung, sol)
}

/// Nodal displacement amplitudes [U, W, V] at the mesh node nearest
/// `target` (r, z), and that node's exact position.
pub fn node_u_near(mesh: &Mesh2, sol: &crate::fem2d::AxiSolution, target: P2) -> (P2, [f64; 3]) {
    let mut best = (f64::MAX, 0usize);
    for (i, p) in mesh.nodes.iter().enumerate() {
        let d = (p[0] - target[0]).powi(2) + (p[1] - target[1]).powi(2);
        if d < best.0 {
            best = (d, i);
        }
    }
    (mesh.nodes[best.1], sol.u[best.1])
}

/// The grooved-shaft ladder `0..=max_level` (Richardson on the three finest
/// rungs, S1 and von Mises), the finest surface field for images, and the
/// finest-level displacement amplitudes at the `probes` (r, z).
pub struct GrooveRef {
    pub rungs: Vec<Rung>,
    pub s1: Richardson,
    pub vm: Richardson,
    pub surf: AxiSurface,
    pub probes: Vec<(P2, [f64; 3])>,
}

pub fn groove_ladder<G: AxiPart>(gr: &G, load: ShaftLoad, e: f64, nu: f64, max_level: u32, probes: &[P2]) -> GrooveRef {
    let mut rungs = Vec::new();
    let mut fin = None;
    for l in 0..=max_level {
        let mesh = gr.mesh(l);
        let (rung, sol) = solve_rung(&mesh, l, gr.r_load(), load, e, nu, "groove");
        rungs.push(rung);
        if l == max_level {
            fin = Some((mesh, sol));
        }
    }
    let (mesh, sol) = fin.unwrap();
    let k = rungs.len();
    let rs1 = richardson(rungs[k - 1].s1, rungs[k - 2].s1, rungs[k - 3].s1, 2.0);
    let rvm = richardson(rungs[k - 1].seqv, rungs[k - 2].seqv, rungs[k - 3].seqv, 2.0);
    let r_load = gr.r_load();
    let trac = move |tag: &'static str, p: P2| -> Option<[f64; 3]> { (tag == "load").then(|| load.traction(r_load, p)) };
    let prob = AxiProblem { mesh: &mesh, e, nu, harm: load.harmonic(), fixed_tags: &["fixed"], zsym_tags: &[], axis_tag: "axis", traction: &trac };
    let surf = surface_of(&prob, &sol, &gr.profile(), &["free", "groove"]);
    let probes = probes.iter().map(|&p| node_u_near(&mesh, &sol, p)).collect();
    GrooveRef { rungs, s1: rs1, vm: rvm, surf, probes }
}

/// Dense boundary samples of the stress amplitudes over the sides tagged
/// `tags`, keyed by profile arc length.
fn surface_of(prob: &AxiProblem, sol: &crate::fem2d::AxiSolution, prof: &crate::geom::Profile, tags: &[&str]) -> AxiSurface {
    let mut samples = Vec::new();
    for s in prob.mesh.bnd.iter().filter(|s| tags.contains(&s.tag)) {
        for k in 0..=8 {
            let t = -1.0 + 2.0 * k as f64 / 8.0;
            let (xi, eta) = match s.side {
                0 => (t, -1.0),
                1 => (1.0, t),
                2 => (t, 1.0),
                _ => (-1.0, t),
            };
            let (a, b, pt) = crate::fem2d::stress_at(prob, sol, s.elem as usize, xi, eta);
            samples.push((prof.arclen(pt[1], pt[0]), a, b));
        }
    }
    samples.sort_by(|x, y| x.0.partial_cmp(&y.0).unwrap());
    AxiSurface { harm: prob.harm, samples }
}

/// One load case on the shaft.
#[derive(Clone, Copy, Debug)]
pub enum ShaftLoad {
    /// Total axial force (N) as a uniform traction on the end face.
    Axial(f64),
    /// Total transverse force (N), uniform shear traction on the end face.
    Shear(f64),
    /// Torque (N·mm) as the elastic τ = T·r/J distribution on the end face.
    Torque(f64),
    /// Bending moment (N·mm) as the linear σ = M·y/I distribution.
    Moment(f64),
}

impl ShaftLoad {
    pub fn harmonic(&self) -> Harmonic {
        match self {
            ShaftLoad::Axial(_) => Harmonic { n: 0, series: Series::Sym },
            ShaftLoad::Torque(_) => Harmonic { n: 0, series: Series::Anti },
            ShaftLoad::Shear(_) | ShaftLoad::Moment(_) => Harmonic { n: 1, series: Series::Sym },
        }
    }
    /// Traction amplitude (T_r, T_z, T_θ) on the end face of radius `rs`.
    pub fn traction(&self, rs: f64, p: P2) -> [f64; 3] {
        let a = PI * rs * rs;
        match *self {
            ShaftLoad::Axial(f) => [0.0, f / a, 0.0],
            // Uniform shear τ in the θ=0 direction: t_r = τ cosθ, t_θ = −τ sinθ.
            ShaftLoad::Shear(f) => [f / a, 0.0, -f / a],
            ShaftLoad::Torque(t) => [0.0, 0.0, t * p[0] / (0.5 * PI * rs.powi(4))],
            ShaftLoad::Moment(mm) => [0.0, mm * p[0] / (0.25 * PI * rs.powi(4)), 0.0],
        }
    }
}

/// Result of one rung: peak σ₁ and σ_vM on the fillet and where σ₁ sits.
#[derive(Clone, Copy, Debug)]
pub struct Rung {
    pub level: u32,
    pub elems: usize,
    pub dofs: usize,
    pub s1: f64,
    pub seqv: f64,
    pub at: (f64, f64, f64),
    pub secs: f64,
}

/// The reference stress on the shaft's OUTER surface as a function of the
/// profile arc length (see [`crate::geom::Profile`]) and θ: the boundary
/// stress amplitudes sampled densely along every free/fillet side of the
/// finest mesh, interpolated linearly in arc length.
pub struct AxiSurface {
    pub harm: Harmonic,
    /// (arc length, amplitudes A, amplitudes B), sorted by arc length.
    pub samples: Vec<(f64, [f64; 4], [f64; 2])>,
}

impl AxiSurface {
    pub fn s1(&self, s: f64, theta: f64) -> f64 {
        s1(self.tensor(s, theta))
    }
    pub fn vm(&self, s: f64, theta: f64) -> f64 {
        vm(self.tensor(s, theta))
    }
    pub fn tensor(&self, s: f64, theta: f64) -> [f64; 6] {
        let k = match self.samples.binary_search_by(|v| v.0.partial_cmp(&s).unwrap()) {
            Ok(i) => i,
            Err(i) => i.saturating_sub(1),
        }
        .min(self.samples.len().saturating_sub(2));
        let (s0, a0, b0) = self.samples[k];
        let (s1_, a1, b1) = self.samples[k + 1];
        let t = ((s - s0) / (s1_ - s0).max(1e-300)).clamp(0.0, 1.0);
        let a: [f64; 4] = std::array::from_fn(|i| a0[i] + t * (a1[i] - a0[i]));
        let b: [f64; 2] = std::array::from_fn(|i| b0[i] + t * (b1[i] - b0[i]));
        crate::fem2d::tensor_at(&self.harm, a, b, theta)
    }
}

/// Solve one level and keep the surface field (for images and path metrics).
pub fn shaft_surface(shaft: &Shaft, load: ShaftLoad, e: f64, nu: f64, level: u32) -> AxiSurface {
    let mesh = shaft.mesh(level);
    let rs = shaft.rs;
    let trac = move |tag: &'static str, p: P2| -> Option<[f64; 3]> {
        (tag == "load").then(|| load.traction(rs, p))
    };
    let prob = AxiProblem {
        mesh: &mesh,
        e,
        nu,
        harm: load.harmonic(),
        fixed_tags: &["fixed"],
        zsym_tags: &[],
        axis_tag: "axis",
        traction: &trac,
    };
    let sol = solve_axi(&prob).expect("axisymmetric solve");
    let prof = crate::geom::Profile::shaft(shaft.rb, shaft.rs, shaft.rf, shaft.zs, shaft.len);
    let mut samples = Vec::new();
    for s in mesh.bnd.iter().filter(|s| s.tag == "free" || s.tag == "fillet") {
        for k in 0..=8 {
            let t = -1.0 + 2.0 * k as f64 / 8.0;
            let (xi, eta) = match s.side {
                0 => (t, -1.0),
                1 => (1.0, t),
                2 => (t, 1.0),
                _ => (-1.0, t),
            };
            let (a, b, pt) = crate::fem2d::stress_at(&prob, &sol, s.elem as usize, xi, eta);
            // Meridian point (r, z) → profile (x = z, r).
            samples.push((prof.arclen(pt[1], pt[0]), a, b));
        }
    }
    samples.sort_by(|x, y| x.0.partial_cmp(&y.0).unwrap());
    AxiSurface { harm: load.harmonic(), samples }
}

pub fn solve_shaft(shaft: &Shaft, load: ShaftLoad, e: f64, nu: f64, level: u32) -> Rung {
    let t0 = std::time::Instant::now();
    let mesh = shaft.mesh(level);
    let rs = shaft.rs;
    let trac = move |tag: &'static str, p: P2| -> Option<[f64; 3]> {
        (tag == "load").then(|| load.traction(rs, p))
    };
    let prob = AxiProblem {
        mesh: &mesh,
        e,
        nu,
        harm: load.harmonic(),
        fixed_tags: &["fixed"],
        zsym_tags: &[],
        axis_tag: "axis",
        traction: &trac,
    };
    let sol = solve_axi(&prob).expect("axisymmetric solve");
    let (v1, r, z, th) = boundary_peak(&prob, &sol, "fillet", 24, &s1);
    let (v2, ..) = boundary_peak(&prob, &sol, "fillet", 24, &vm);
    Rung {
        level,
        elems: mesh.elems.len(),
        dofs: sol.dofs,
        s1: v1,
        seqv: v2,
        at: (r, z, th),
        secs: t0.elapsed().as_secs_f64(),
    }
}

/// Run a ladder `0..=max_level` and extrapolate the three finest rungs.
pub fn shaft_ladder(
    shaft: &Shaft,
    load: ShaftLoad,
    e: f64,
    nu: f64,
    max_level: u32,
) -> (Vec<Rung>, Richardson, Richardson) {
    let rungs: Vec<Rung> = (0..=max_level).map(|l| solve_shaft(shaft, load, e, nu, l)).collect();
    let k = rungs.len();
    let f = |i: usize, s: bool| if s { rungs[i].s1 } else { rungs[i].seqv };
    let r1 = richardson(f(k - 1, true), f(k - 2, true), f(k - 3, true), 2.0);
    let r2 = richardson(f(k - 1, false), f(k - 2, false), f(k - 3, false), 2.0);
    (rungs, r1, r2)
}

// ============================================================ validation set

/// Solid cylinder radius `rr`, length `len`, one block, fixed at z = 0, loaded
/// on z = len. Mesh graded toward the fixed end so the load end is clean.
fn cylinder_mesh(rr: f64, len: f64, level: u32) -> Mesh2 {
    let mut m = BlockMesher::new();
    let v0 = m.vert([0.0, 0.0]);
    let v1 = m.vert([rr, 0.0]);
    let v2 = m.vert([rr, len]);
    let v3 = m.vert([0.0, len]);
    let (p0, p1, p2, p3) = ([0.0, 0.0], [rr, 0.0], [rr, len], [0.0, len]);
    let b = m.edge(v0, v1, 3, "fixed", line(p0, p1));
    let r = m.edge(v1, v2, 12, "free", line(p1, p2));
    let t = m.edge(v3, v2, 3, "load", line(p3, p2));
    let l = m.edge(v0, v3, 12, "axis", line(p0, p3));
    m.block((b, false), (r, false), (t, false), (l, false));
    m.build(level)
}

/// Thick tube a ≤ r ≤ b, z ∈ [0, len], symmetry plane at z = 0, free at z = len,
/// pressure p on r = a. Lamé (free ends) is the exact 3-D solution.
fn tube_mesh(a: f64, b: f64, len: f64, level: u32) -> Mesh2 {
    let mut m = BlockMesher::new();
    let v0 = m.vert([a, 0.0]);
    let v1 = m.vert([b, 0.0]);
    let v2 = m.vert([b, len]);
    let v3 = m.vert([a, len]);
    let e0 = m.edge(v0, v1, 4, "zsym", line([a, 0.0], [b, 0.0]));
    let e1 = m.edge(v1, v2, 4, "free", line([b, 0.0], [b, len]));
    let e2 = m.edge(v3, v2, 4, "free", line([a, len], [b, len]));
    let e3 = m.edge(v0, v3, 4, "inner", line([a, 0.0], [a, len]));
    m.block((e0, false), (e1, false), (e2, false), (e3, false));
    m.build(level)
}

/// Value of a stress component at the mid-length surface point of a cylinder
/// (r = rr, z = len/2), θ = 0, by evaluating the element that owns it.
fn sample_surface(prob: &AxiProblem, sol: &crate::fem2d::AxiSolution, rr: f64, z: f64) -> [f64; 6] {
    // Find the boundary side tagged "free" containing z, sample at its point.
    let mut best = (f64::MAX, [0.0; 6]);
    for s in prob.mesh.bnd.iter().filter(|s| s.tag == "free") {
        for k in 0..=16 {
            let t = -1.0 + 2.0 * k as f64 / 16.0;
            let (xi, eta) = match s.side {
                0 => (t, -1.0),
                1 => (1.0, t),
                2 => (t, 1.0),
                _ => (-1.0, t),
            };
            let (a, b, pt) = crate::fem2d::stress_at(prob, sol, s.elem as usize, xi, eta);
            let d = (pt[0] - rr).abs() + (pt[1] - z).abs();
            if d < best.0 {
                best = (d, crate::fem2d::tensor_at(&prob.harm, a, b, 0.0));
            }
        }
    }
    best.1
}

/// Analytic checks of the harmonic solver. Prints a table; returns the worst
/// relative error so the caller can refuse to compute references with a
/// broken solver.
pub fn validate() -> f64 {
    let (e, nu) = (2400.0, 0.3);
    let (rr, len) = (5.0, 60.0);
    let area = PI * rr * rr;
    let inertia = 0.25 * PI * rr.powi(4);
    let polar = 0.5 * PI * rr.powi(4);
    let mut worst: f64 = 0.0;
    println!("\n=== axisymmetric-harmonic solver: analytic checks (level 2) ===");
    println!("  {:<34} {:>12} {:>12} {:>10}", "case", "computed", "exact", "rel err");
    let mut report = |name: &str, got: f64, exact: f64| {
        let rel = (got - exact) / exact;
        worst = worst.max(rel.abs());
        println!("  {name:<34} {got:>12.6} {exact:>12.6} {:>+9.2e}", rel);
    };
    let level = 2;
    let mesh = cylinder_mesh(rr, len, level);
    for (name, load) in [
        ("tension sigma_z (n=0 sym)", ShaftLoad::Axial(1000.0)),
        ("end moment sigma_z (n=1 sym)", ShaftLoad::Moment(5000.0)),
        ("torsion tau_tz (n=0 anti)", ShaftLoad::Torque(3000.0)),
        ("tip shear sigma_z (n=1 sym)", ShaftLoad::Shear(40.0)),
    ] {
        let trac = move |tag: &'static str, p: P2| -> Option<[f64; 3]> {
            (tag == "load").then(|| load.traction(rr, p))
        };
        let prob = AxiProblem {
            mesh: &mesh,
            e,
            nu,
            harm: load.harmonic(),
            fixed_tags: &["fixed"],
            zsym_tags: &[],
            axis_tag: "axis",
            traction: &trac,
        };
        let sol = solve_axi(&prob).expect("solve");
        let zm = 0.5 * len;
        let t = sample_surface(&prob, &sol, rr, zm);
        // Voigt over (r, θ, z): [σ_r, σ_θ, σ_z, τ_rθ, τ_θz, τ_zr].
        match load {
            ShaftLoad::Axial(f) => report(name, t[2], f / area),
            ShaftLoad::Moment(mm) => report(name, t[2], mm * rr / inertia),
            ShaftLoad::Torque(tq) => {
                // τ_θz at θ = 0 for the antisymmetric series is the cos part.
                report(name, t[4], tq * rr / polar)
            }
            // A +r (θ = 0) tip force puts the θ = 0 fibre in COMPRESSION.
            ShaftLoad::Shear(f) => report(name, t[2], -f * (len - zm) * rr / inertia),
        }
    }
    // Lamé tube, internal pressure 1 MPa.
    let (a, b, p) = (10.0, 20.0, 1.0);
    let tm = tube_mesh(a, b, 10.0, level);
    let trac = move |tag: &'static str, _p: P2| -> Option<[f64; 3]> {
        (tag == "inner").then_some([p, 0.0, 0.0])
    };
    let prob = AxiProblem {
        mesh: &tm,
        e,
        nu,
        harm: Harmonic { n: 0, series: Series::Sym },
        fixed_tags: &[],
        zsym_tags: &["zsym"],
        axis_tag: "none",
        traction: &trac,
    };
    let sol = solve_axi(&prob).expect("solve");
    let (peak, ..) = boundary_peak(&prob, &sol, "inner", 8, &|t| t[1]);
    report("Lame hoop at r=a (n=0 sym)", peak, p * (a * a + b * b) / (b * b - a * a));
    println!("  worst relative error {worst:.2e}");
    worst
}

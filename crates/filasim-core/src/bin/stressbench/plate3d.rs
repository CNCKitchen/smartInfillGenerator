// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 Stefan Hermann (CNC Kitchen) <stefan@cnckitchen.com>

//! Plates with a hole: the body-fitted 3-D Q2 reference (T2/T3/T4) and the
//! E0.7 order-arm check on the voxel lattice.
//!
//! Model: the quarter/eighth plate x ∈ [−lx, 0], y ∈ [0, wy], z ∈ [0, tz], hole
//! radius a centred on the z axis; symmetry (u_x = 0 on x = 0, u_y = 0 on
//! y = 0, u_z = 0 on z = 0), uniform tension σ on x = −lx. For T2 this is
//! EXACTLY the `kirschbench` problem (frictionless x = 0, y = 0, bottom z
//! face; −1 MPa on x = −25) — which is a 2·tz = 8 mm thick plate with a mid-
//! plane symmetry, so its true peak is a 3-D (Kane–Mindlin/Folias) value, not
//! the plane-stress Heywood 3.032 the repo has been grading against.

use crate::fem2d::{arc, graded_line, line, BlockMesher, Mesh2};
use crate::fem3d::{self, ElemSpec, Kind, Mesh3, Quad};
use crate::metrics::{self, pct};
use crate::tsv::Rows;
use std::f64::consts::PI;

#[derive(Clone, Copy, Debug)]
pub struct Plate {
    pub lx: f64,
    pub wy: f64,
    pub a: f64,
    pub tz: f64,
    pub sigma: f64,
}

/// Two-block O-grid of the quarter plate in (x, y), graded toward the bore.
/// Tags: "bore", "symx" (x = 0), "symy" (y = 0), "free" (y = wy), "load" (x = −lx).
pub fn mesh2d(p: &Plate, na: usize, nr: usize, level: u32) -> Mesh2 {
    let Plate { lx, wy, a, .. } = *p;
    let tc = wy.atan2(-lx); // angle of the outer corner
    let na_a = ((tc - 0.5 * PI) / (0.5 * PI) * 2.0 * na as f64).round().max(1.0) as usize;
    let na_b = (2 * na).saturating_sub(na_a).max(1);
    let mut m = BlockMesher::new();
    let p0 = [0.0, a];
    let pd = [a * tc.cos(), a * tc.sin()];
    let p1 = [-a, 0.0];
    let q0 = [0.0, wy];
    let qc = [-lx, wy];
    let q1 = [-lx, 0.0];
    let v = [p0, pd, p1, q0, qc, q1].map(|x| m.vert(x));
    let arc_h = a * 0.5 * PI / (2 * na) as f64;
    let rad = |len: f64| crate::axiref::ratio_for_last(len, nr, arc_h).recip();
    let e_arc_a = m.edge(v[0], v[1], na_a, "bore", arc([0.0, 0.0], a, 0.5 * PI, tc));
    let e_arc_b = m.edge(v[1], v[2], na_b, "bore", arc([0.0, 0.0], a, tc, PI));
    let e_symx = m.edge(v[0], v[3], nr, "symx", graded_line(p0, q0, rad(wy - a)));
    let lend = ((qc[0] - pd[0]).powi(2) + (qc[1] - pd[1]).powi(2)).sqrt();
    let e_diag = m.edge(v[1], v[4], nr, "int", graded_line(pd, qc, rad(lend)));
    let e_symy = m.edge(v[2], v[5], nr, "symy", graded_line(p1, q1, rad(lx - a)));
    let e_top = m.edge(v[3], v[4], na_a, "free", line(q0, qc));
    let e_load = m.edge(v[4], v[5], na_b, "load", line(qc, q1));
    m.block((e_arc_a, false), (e_diag, false), (e_top, false), (e_symx, false));
    m.block((e_arc_b, false), (e_symy, false), (e_load, false), (e_diag, false));
    m.build(level)
}

/// z node values (incl. mid-layer nodes) for `nz·2^level` layers on [0, tz],
/// graded toward the free face z = tz by `ratio` (first/last).
pub fn zlayers(tz: f64, nz: usize, level: u32, ratio: f64) -> Vec<f64> {
    let n = nz << level;
    let g = crate::fem2d::grade(ratio);
    (0..=2 * n).map(|k| tz * g(k as f64 / (2 * n) as f64)).collect()
}

fn fixed_sym(m: &Mesh3, lx: f64) -> Vec<bool> {
    let _ = lx;
    let mut f = vec![false; 3 * m.nodes.len()];
    for (n, x) in m.nodes.iter().enumerate() {
        if x[0].abs() < 1e-9 {
            f[3 * n] = true;
        }
        if x[1].abs() < 1e-9 {
            f[3 * n + 1] = true;
        }
        if x[2].abs() < 1e-9 {
            f[3 * n + 2] = true;
        }
    }
    f
}

/// Hoop stress σ_θθ at a bore point (angle φ ∈ [90°, 180°], height z):
/// tangent t̂ = (−sin φ, cos φ, 0).
fn hoop(s: [f64; 6], phi: f64) -> f64 {
    let (t0, t1) = (-phi.sin(), phi.cos());
    s[0] * t0 * t0 + s[1] * t1 * t1 + 2.0 * s[3] * t0 * t1
}

pub struct PlateSol {
    pub mesh: Mesh3,
    pub u: Vec<f64>,
    pub iters: usize,
    pub rel: f64,
    pub dofs: usize,
    pub coarse: usize,
    pub secs: f64,
}

pub fn solve_mesh(m: Mesh3, p: &Plate, e: f64, nu: f64, spec: &ElemSpec, shared_key: bool) -> PlateSol {
    let t0 = std::time::Instant::now();
    let fixed = fixed_sym(&m, p.lx);
    let key = |el: usize| -> Option<u64> { if shared_key { matches!(m.quad[el], Quad::Full(_)).then_some(0) } else { None } };
    let op = fem3d::build_operator(&m, e, nu, spec, &key, fixed);
    let mut f = vec![0.0; op.ndof];
    let lx = p.lx;
    fem3d::face_traction(&m, &|x| (x[0] + lx).abs() < 1e-9, [-p.sigma, 0.0, 0.0], &mut f);
    let mg = fem3d::PMg::new(&m, &op, e, nu, spec);
    let out = fem3d::pcg(&op, &mg, &f, 1e-10, 2000);
    let dofs = op.fixed.iter().filter(|x| !**x).count();
    PlateSol { mesh: m, u: out.u, iters: out.iters, rel: out.rel, dofs, coarse: mg.coarse_dofs, secs: t0.elapsed().as_secs_f64() }
}

/// σ_θθ on the bore at (φ, z), evaluated in the element that contains the
/// point (nudged 1e-9 into the material). `cells` gives the voxel cell of
/// each element for a lattice mesh (fast lookup); otherwise a bbox search.
pub fn bore_hoop(sol: &PlateSol, p: &Plate, phi: f64, z: f64, e: f64, nu: f64, lattice: Option<(&[[usize; 3]], [f64; 3], f64)>) -> f64 {
    let a = p.a + 1e-9;
    let pt = [a * phi.cos(), a * phi.sin(), z.clamp(1e-9, p.tz - 1e-9)];
    let m = &sol.mesh;
    let cand: Vec<usize> = match lattice {
        Some((cells, lo, h)) => {
            let c = [((pt[0] - lo[0]) / h).floor() as i64, ((pt[1] - lo[1]) / h).floor() as i64, ((pt[2] - lo[2]) / h).floor() as i64];
            let own: Vec<usize> = cells.iter().enumerate().filter(|(_, cc)| cc[0] as i64 == c[0] && cc[1] as i64 == c[1] && cc[2] as i64 == c[2]).map(|(i, _)| i).collect();
            if !own.is_empty() {
                own
            } else {
                // The surface point sits in a DROPPED sliver cell (occupancy
                // < 0.15). Read it from the nearest existing element whose
                // polynomial extends there (|ξ| ≤ 1.5): the FCM field is that
                // polynomial, and the sliver's material belongs to it.
                let mut best: Option<(f64, usize, [f64; 3])> = None;
                for (i, cc) in cells.iter().enumerate() {
                    let d = (0..3).map(|k| (cc[k] as i64 - c[k]).abs()).max().unwrap();
                    if d != 1 {
                        continue;
                    }
                    let x0 = [lo[0] + cc[0] as f64 * h, lo[1] + cc[1] as f64 * h, lo[2] + cc[2] as f64 * h];
                    let xi = [2.0 * (pt[0] - x0[0]) / h - 1.0, 2.0 * (pt[1] - x0[1]) / h - 1.0, 2.0 * (pt[2] - x0[2]) / h - 1.0];
                    let out = xi.iter().map(|v| (v.abs() - 1.0).max(0.0)).sum::<f64>();
                    if out <= 0.5 && best.map_or(true, |b| out < b.0) {
                        best = Some((out, i, xi));
                    }
                }
                if let Some((_, el, xi)) = best {
                    let (st, _) = fem3d::stress_at(&sol.mesh, &sol.u, el, xi, e, nu);
                    return hoop(st, phi);
                }
                Vec::new()
            }
        }
        None => (0..m.elems.len())
            .filter(|&el| {
                let mut lo = [f64::MAX; 3];
                let mut hi = [f64::MIN; 3];
                for &n in &m.elems[el] {
                    for d in 0..3 {
                        lo[d] = lo[d].min(m.nodes[n as usize][d]);
                        hi[d] = hi[d].max(m.nodes[n as usize][d]);
                    }
                }
                (0..3).all(|d| pt[d] >= lo[d] - 1e-6 && pt[d] <= hi[d] + 1e-6)
            })
            .collect(),
    };
    for el in cand {
        if let Some(xi) = fem3d::locate(m, el, pt) {
            let (s, _) = fem3d::stress_at(m, &sol.u, el, xi, e, nu);
            return hoop(s, phi);
        }
    }
    f64::NAN
}

/// Body-fitted reference ladder: peak σ_θθ at φ = 90° over z (and the value at
/// mid-plane and at the free face) for levels 0..=max.
pub fn reference(p: &Plate, e: f64, nu: f64, max_level: u32, md: &mut String, rows: &mut Rows, key: &str) -> (f64, f64, f64) {
    let inside = |_: [f64; 3]| true;
    let spec = ElemSpec { gauss_n: 3, sub_m: 1, alpha: 1.0, inside: &inside };
    md.push_str(&format!(
        "\n**{key}** body-fitted HEX27 reference (lx={}, wy={}, a={}, half-thickness tz={}; nu={nu})\n\n| level | elems | DOF | coarse DOF | PCG iters | rel res | s | σθθ(z=0) | σθθ(z=tz) | max over z | z of max |\n|---|---|---|---|---|---|---|---|---|---|---|\n",
        p.lx, p.wy, p.a, p.tz
    ));
    let mut peaks = Vec::new();
    let mut mids = Vec::new();
    let mut surfs = Vec::new();
    for level in 0..=max_level {
        let m2 = mesh2d(p, 4, 6, level);
        let ratio = 4.0;
        let zs = zlayers(p.tz, 3, level, ratio);
        let m = fem3d::extrude(Kind::Hex27, &m2, &zs);
        let ne = m.elems.len();
        let sol = solve_mesh(m, p, e, nu, &spec, false);
        let nz = 64;
        let mut best = (f64::MIN, 0.0);
        let mut vmid = f64::NAN;
        let mut vsurf = f64::NAN;
        for k in 0..=nz {
            let z = p.tz * k as f64 / nz as f64;
            let v = bore_hoop(&sol, p, 0.5 * PI, z, e, nu, None);
            if k == 0 {
                vmid = v;
            }
            if k == nz {
                vsurf = v;
            }
            if v > best.0 {
                best = (v, z);
            }
        }
        md.push_str(&format!(
            "| {level} | {ne} | {} | {} | {} | {:.1e} | {:.1} | {vmid:.5} | {vsurf:.5} | {:.5} | {:.3} |\n",
            sol.dofs, sol.coarse, sol.iters, sol.rel, sol.secs, best.0, best.1
        ));
        println!("  {key} level {level}: {ne} elems, {} dofs, {} iters, peak {:.5} at z={:.3} ({:.1} s)", sol.dofs, sol.iters, best.0, best.1, sol.secs);
        peaks.push(best.0);
        mids.push(vmid);
        surfs.push(vsurf);
    }
    let rp = metrics::ladder_tail(&peaks, 2.0).unwrap();
    let rm = metrics::ladder_tail(&mids, 2.0).unwrap();
    let rs = metrics::ladder_tail(&surfs, 2.0).unwrap();
    md.push_str(&format!("\npeak: {}  \nmid-plane: {}  \nfree face: {}\n", metrics::fmt_rich(&rp), metrics::fmt_rich(&rm), metrics::fmt_rich(&rs)));
    rows.i(&format!("ref.{key}.peak"), rp.best());
    rows.i(&format!("ref.{key}.peak_gci_pct"), 100.0 * rp.uncertainty());
    rows.i(&format!("ref.{key}.mid"), rm.best());
    rows.i(&format!("ref.{key}.surf"), rs.best());
    (rp.best(), 100.0 * rp.uncertainty(), rm.best())
}

/// T2 geometry (the KischPlateWHole_quater.step problem).
pub fn t2() -> Plate {
    Plate { lx: 25.0, wy: 25.0, a: 2.5, tz: 4.0, sigma: 1.0 }
}

fn inside_plate(p: &Plate) -> impl Fn([f64; 3]) -> bool + Sync + '_ {
    move |q: [f64; 3]| {
        q[0] <= 0.0 && q[0] >= -p.lx && q[1] >= 0.0 && q[1] <= p.wy && q[2] >= 0.0 && q[2] <= p.tz && q[0] * q[0] + q[1] * q[1] >= p.a * p.a
    }
}

/// Production occupancy rule (27-point supersample, floor 0.15) on an
/// analytic indicator.
fn occupancy(inside: &dyn Fn([f64; 3]) -> bool, lo: [f64; 3], h: f64, c: [usize; 3]) -> f64 {
    let mut n = 0;
    for a in 0..3 {
        for b in 0..3 {
            for d in 0..3 {
                let q = [
                    lo[0] + (c[0] as f64 + (2 * a + 1) as f64 / 6.0) * h,
                    lo[1] + (c[1] as f64 + (2 * b + 1) as f64 / 6.0) * h,
                    lo[2] + (c[2] as f64 + (2 * d + 1) as f64 / 6.0) * h,
                ];
                if inside(q) {
                    n += 1;
                }
            }
        }
    }
    n as f64 / 27.0
}

/// **E0.7 — the order arm on the T2 quarter plate.** Q1 / HEX20 / HEX27 on
/// the SAME voxel lattice (aligned with the symmetry planes, exact symmetry
/// constraints), cut cells by the ersatz rule or by FCM sub-cell quadrature of
/// the exact geometry (m³ sub-boxes, α = 1e-4 outside), σ_θθ read directly AT
/// the bore surface in the cell that contains it. Graded against the
/// body-fitted 3-D reference and against Heywood's plane-stress 3.032.
/// h = 0.5 is the specified 5 cells/radius; h = 1 is a trend rung (a 10 c/a
/// rung needs a ~0.5 M-DOF coarse level the skyline cannot factor — that is
/// the Stage-2 p-MG-onto-production-MG work).
pub fn e07(rows: &mut Rows, md: &mut String, e: f64, nu: f64) {
    let p = t2();
    md.push_str(&format!("\n### E0.7 order arm: HEX20/HEX27 vs HEX8 on the T2 voxel lattice (nu = {nu})\n"));
    let (rref, rgci, _) = reference(&p, e, nu, 2, md, rows, "T2");
    let heywood = (2.0 + 0.9f64.powi(3)) / 0.9;
    md.push_str(&format!(
        "\nReference peak σθθ = {rref:.4} (GCI {rgci:.3} %); Heywood plane-stress Kt_gross = {heywood:.4} ({:+.2} % vs the 3-D reference)\n\n",
        pct(heywood, rref)
    ));
    // Reference profile σθθ(φ) at the mid-plane, finest body-fitted level.
    let insidet = |_: [f64; 3]| true;
    let rspec = ElemSpec { gauss_n: 3, sub_m: 1, alpha: 1.0, inside: &insidet };
    let rsol = solve_mesh(fem3d::extrude(Kind::Hex27, &mesh2d(&p, 4, 6, 2), &zlayers(p.tz, 3, 2, 4.0)), &p, e, nu, &rspec, false);
    let phis: Vec<f64> = (0..=90).map(|k| 0.5 * PI + 0.5 * PI * k as f64 / 90.0).collect();
    let ref_prof: Vec<[f64; 2]> = phis.iter().map(|&ph| [(ph - 0.5 * PI).to_degrees(), bore_hoop(&rsol, &p, ph, 0.0, e, nu, None)]).collect();
    md.push_str("| h (c/a) | element | cut cells | DOF | PCG iters | σθθ peak on bore | vs 3-D ref % | vs Heywood % | σθθ(90°, z=0) | vs ref % | s |\n|---|---|---|---|---|---|---|---|---|---|---|\n");
    let inside = inside_plate(&p);
    let mut series_data: Vec<(String, Vec<[f64; 2]>)> = Vec::new();
    for &h in &[1.0f64, 0.5] {
        let lo = [-p.lx, 0.0, 0.0];
        let n = [(p.lx / h).round() as usize, (p.wy / h).round() as usize, (p.tz / h).round() as usize];
        let variants: [(Kind, &str, bool, usize); 8] = [
            (Kind::Hex8, "HEX8", false, 4),
            (Kind::Hex8, "HEX8", true, 4),
            (Kind::Hex20, "HEX20", false, 4),
            (Kind::Hex20, "HEX20", true, 4),
            (Kind::Hex20, "HEX20", true, 8),
            (Kind::Hex27, "HEX27", false, 4),
            (Kind::Hex27, "HEX27", true, 4),
            (Kind::Hex27, "HEX27", true, 8),
        ];
        for (kind, label, fcm, subm) in variants {
            let cellq = |cx: usize, cy: usize, cz: usize| -> Option<Quad> {
                let o = occupancy(&inside, lo, h, [cx, cy, cz]);
                if o < 0.15 {
                    None
                } else if o >= 1.0 - 1e-12 {
                    Some(Quad::Full(1.0))
                } else if fcm {
                    Some(Quad::Fcm)
                } else {
                    Some(Quad::Full(o))
                }
            };
            let (m, cells) = fem3d::voxel_mesh(kind, n, lo, h, &cellq);
            let ncut = m.quad.iter().filter(|q| !matches!(q, Quad::Full(x) if (*x - 1.0).abs() < 1e-12)).count();
            let spec = ElemSpec { gauss_n: if kind == Kind::Hex8 { 2 } else { 3 }, sub_m: subm, alpha: 1e-4, inside: &inside };
            let sol = solve_mesh(m, &p, e, nu, &spec, true);
            let mut best = f64::MIN;
            for &phi in &phis {
                for zi in 0..=8 {
                    let z = p.tz * zi as f64 / 8.0;
                    let v = bore_hoop(&sol, &p, phi, z, e, nu, Some((&cells, lo, h)));
                    if v.is_finite() {
                        best = best.max(v);
                    }
                }
            }
            let v90 = bore_hoop(&sol, &p, 0.5 * PI - 1e-9, 0.0, e, nu, Some((&cells, lo, h)));
            // Pointwise error along the bore at mid-plane vs the reference
            // profile (RMS and worst, % of the reference peak).
            let mut perr = Vec::new();
            for (k, &ph) in phis.iter().enumerate() {
                let v = bore_hoop(&sol, &p, ph, 0.0, e, nu, Some((&cells, lo, h)));
                if v.is_finite() {
                    perr.push(100.0 * (v - ref_prof[k][1]) / rref);
                }
            }
            let prms = metrics::rms(&perr);
            let pworst = perr.iter().fold(0f64, |m, x| if x.abs() > m.abs() { *x } else { m });
            rows.i(&format!("E0.7.h{h}.{}.path_rms_pct", (if fcm { format!("{label}_FCM_m{subm}") } else { format!("{label}_ersatz") })), prms);
            let name = format!("{label} {}", if fcm { format!("FCM m{subm}") } else { "ersatz".into() });
            md.push_str(&format!(
                "| {h} ({:.1}) | {name} | {ncut} | {} | {} | {best:.4} | {:+.2} | {:+.2} | {v90:.4} | {:+.2} | {:.1} |\n",
                p.a / h,
                sol.dofs,
                sol.iters,
                pct(best, rref),
                pct(best, heywood),
                pct(v90, rref),
                sol.secs
            ));
            println!("  E0.7 h={h} {name}: peak {best:.4} ({:+.2} % vs ref), at 90deg {:+.2} %, path RMS {prms:.2} %, {} iters {:.1} s", pct(best, rref), pct(v90, rref), sol.iters, sol.secs);
            rows.i(&format!("E0.7.h{h}.{}.peak_err_pct", name.replace(' ', "_")), pct(best, rref));
            rows.i(&format!("E0.7.h{h}.{}.at90_err_pct", name.replace(' ', "_")), pct(v90, rref));
            if (h - 0.5).abs() < 1e-9 {
                let prof: Vec<[f64; 2]> = phis.iter().map(|&ph| [(ph - 0.5 * PI).to_degrees(), bore_hoop(&sol, &p, ph, 0.0, e, nu, Some((&cells, lo, h)))]).collect();
                series_data.push((name.to_uppercase(), prof));
            }
        }
    }
    // σθθ(φ) at the mid-plane, h = 0.5, every variant vs the reference.
    use crate::render::{self, Canvas, Series};
    let colors: [[u8; 3]; 8] = [[200, 0, 0], [255, 120, 120], [0, 110, 220], [120, 170, 255], [0, 60, 140], [0, 150, 0], [120, 210, 120], [0, 90, 0]];
    let mut series = vec![Series { label: "REFERENCE (3-D BODY-FITTED)", color: render::BLACK, pts: ref_prof, dots: false, thick: true }];
    for (k, (lab, pts)) in series_data.iter().enumerate() {
        series.push(Series { label: lab, color: colors[k % 8], pts: pts.clone(), dots: false, thick: lab.contains("FCM M8") });
    }
    let mut cv = Canvas::new(980, 420);
    cv.text(20, 10, "E0.7 T2 H=0.5 (5 C/A): HOOP STRESS ON THE BORE AT MID-PLANE VS ANGLE FROM THE PEAK LINE", 2, render::BLACK);
    render::line_plot(&mut cv, 70, 50, 600, 320, (0.0, 90.0), (-1.5, 4.5), &series, "ANGLE FROM PHI = 90 DEG (0 = PEAK, 90 = LOAD AXIS); SIGMA_THETA / SIGMA_GROSS");
    let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../docs/stressbench-img/E0.7_T2_profile.png");
    cv.save_png(&path);
    md.push_str("\n![E0.7 profile](stressbench-img/E0.7_T2_profile.png)\n");
}

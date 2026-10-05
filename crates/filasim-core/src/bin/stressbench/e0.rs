// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 Stefan Hermann (CNC Kitchen) <stefan@cnckitchen.com>

//! Stage 0 falsifiers. None of these writes production solver code: every
//! experiment composes public `filasim_core` API (or replicates a private
//! step harness-side, noted where it happens).

use crate::axiref::{Shaft, ShaftLoad};
use crate::geom::{self, centroid, cyl_x, Profile};
use crate::metrics::pct;
use crate::readers::{read, working_mesh, Fields, Sample};
use crate::render::{self, Canvas, Series};
use crate::shaftcase::{self, ShaftCase, E0};
use crate::tsv::Rows;
use filasim_core::solve::active_nodes;
use filasim_core::stress::principals;
use filasim_core::submodel::{self, sample_u, RefineRequest};
use filasim_core::surfshell::{scored_tris, ShellOpts};
use filasim_core::{SolveSettings, VoxelGrid};
use std::f64::consts::PI;

pub fn t7_real(nu: f64) -> Option<ShaftCase> {
    let part = geom::load_krsh("roundbar.bin")?;
    let ff = geom::face_by_geometry(&part, |c| (30.02..=30.98).contains(&c[0]));
    Some(ShaftCase {
        id: "T7real".into(),
        shaft: Shaft { rb: 6.0, rs: 3.0, rf: 1.0, zs: 30.0, len: 60.0 },
        part,
        fillet_face: ff,
        nu,
        loads: vec![
            ("LC1", ShaftLoad::Axial(1000.0)),
            ("LC2", ShaftLoad::Shear(50.0)),
            ("LC3", ShaftLoad::Torque(1000.0)),
        ],
    })
}

fn node_pos(g: &VoxelGrid, n: usize) -> [f64; 3] {
    let (mx, my) = (g.nx + 1, g.ny + 1);
    [
        g.origin[0] + (n % mx) as f64 * g.h,
        g.origin[1] + ((n / mx) % my) as f64 * g.h,
        g.origin[2] + (n / (mx * my)) as f64 * g.h,
    ]
}

fn peak(s: &[Sample]) -> f64 {
    s.iter().map(|x| x.v).filter(|v| v.is_finite()).fold(f64::MIN, f64::max)
}

/// **E0.2 — read-back versus discretisation (H1).**
///
/// Coarse global solve at h_c = 0.25 (4 cells per fillet radius) on the real
/// import, then the §27 submodel at refine 4 (h_f = 0.0625, 16 c/r_f) through
/// the shipping `submodel::refine`. Five readings of the same peak, every one
/// with the SAME reader code on the SAME feature triangles:
///
/// * `Rc(Uc)`  — the status quo: coarse field, coarse read-back;
/// * `(a1) Rc(I·Uf)` — the FINE field injected at the coarse nodes, read back
///   with the full coarse chain (cell-centre strain from 8 nodes, nodal mean,
///   STL interpolation);
/// * `(a2)` — the fine field's own stress at the coarse CELL CENTRES (no
///   trilinear-in-cell step), then coarse nodal mean + STL interpolation;
/// * `(b) Rf(P·Uc)` — the coarse field prolongated (trilinear, active-aware)
///   to the fine nodes, read back with the fine chain;
/// * `Rf(Uf)` — the submodel as it ships.
///
/// If (a) reproduces the coarse deficit the error is in the READ-BACK; if (b)
/// does, it is in the coarse DISPLACEMENT (discretisation).
pub fn e02(rows: &mut Rows, md: &mut String, img_dir: &std::path::Path, nu: f64) {
    let Some(case) = t7_real(nu) else {
        eprintln!("roundbar.bin missing");
        return;
    };
    let (hc, refine, half) = (0.25f64, 4usize, 8usize);
    let prof = Profile::shaft(6.0, 3.0, 1.0, 30.0, 60.0);
    let work = working_mesh(&case.part);
    let opts = ShellOpts::new(E0, nu, None);
    md.push_str(&format!(
        "\n### E0.2 read-back vs discretisation (T7 real import, h_c = {hc}, submodel h_f = {}, box ±{half} coarse cells, nu = {nu})\n\n",
        hc / refine as f64
    ));
    md.push_str("Signed peak error vs the axisymmetric reference (%), max over the fillet triangles inside the box (2 coarse cells clear of every cut face).\n\n");
    md.push_str("| LC | reader | Rc(Uc) status quo | (a1) Rc(I Uf) | (a2) Uf stress at coarse centres | (b) Rf(P Uc) | Rf(Uf) submodel | read-back share (a1) | discretisation share (b) |\n|---|---|---|---|---|---|---|---|---|\n");
    let mut imgs = String::new();
    for (lc, load) in case.loads.clone() {
        let rf = shaftcase::reference(&case, load, 3);
        let bcs = shaftcase::bcs_for(&case.part, 60.0, load);
        let grid = VoxelGrid::voxelize(&case.part.mesh, hc);
        let sv = shaftcase::solve(&case.part, grid, 0.0, &bcs, nu);
        // The hot spot on the tension side (φ = π, the −y meridian; LC1/LC3 are
        // axisymmetric so any meridian is the peak's).
        let phi = if rf.axisymmetric { PI } else { rf.at_theta };
        let q = prof.at(rf.at_s);
        let center = [q[0], q[1] * phi.cos(), q[1] * phi.sin()];
        let s = SolveSettings { e0: E0, nu, tol: 1e-8, max_iter: 4000, ..Default::default() };
        let req = RefineRequest {
            mesh: &case.part.mesh,
            global: &sv.grid,
            u_global: &sv.u,
            eps_global: None,
            bcs: &bcs,
            settings: &s,
            accel: [0.0; 3],
            density: 1.24e-9,
            printed: None,
            center,
            half_cells: half,
            refine,
            cell_cap: 12_000_000,
        };
        let (plan, run, _) = submodel::refine(&req).expect("refine");
        let act_c = active_nodes(&sv.grid);
        let act_f = active_nodes(&run.grid);

        // (a1) inject the fine field at coarse nodes inside the box.
        let mut u_inj = sv.u.clone();
        let (mut injected, mut missing) = (0usize, 0usize);
        let tol = 1e-9;
        for n in 0..act_c.len() {
            if !act_c[n] {
                continue;
            }
            let p = node_pos(&sv.grid, n);
            if (0..3).all(|d| p[d] >= plan.lo[d] - tol && p[d] <= plan.hi[d] + tol) {
                match sample_u(&run.grid, &run.u, &act_f, p) {
                    Some(v) => {
                        for d in 0..3 {
                            u_inj[3 * n + d] = v[d] as f32;
                        }
                        injected += 1;
                    }
                    None => missing += 1,
                }
            }
        }
        // (b) prolongate the coarse field to the fine nodes.
        let mut u_pro = vec![0f32; run.u.len()];
        for n in 0..act_f.len() {
            if act_f[n] {
                if let Some(v) = sample_u(&sv.grid, &sv.u, &act_c, node_pos(&run.grid, n)) {
                    for d in 0..3 {
                        u_pro[3 * n + d] = v[d] as f32;
                    }
                }
            }
        }
        let fc = Fields::new(&sv.grid, &sv.u, &sv.grid.scale, E0, nu);
        let ff = Fields::new(&run.grid, &run.u, &run.eps, E0, nu);
        let fa1 = Fields::new(&sv.grid, &u_inj, &sv.grid.scale, E0, nu);
        let fb = Fields::new(&run.grid, &u_pro, &run.eps, E0, nu);
        // (a2) the fine cell-centre σ₁ at every coarse cell centre in the box.
        let mut fa2 = Fields::new(&sv.grid, &sv.u, &sv.grid.scale, E0, nu);
        for ci in 0..fa2.s1_cells.len() {
            if sv.grid.scale[ci] <= 0.0 {
                continue;
            }
            let p = fa2.centre(ci);
            if (0..3).all(|d| p[d] >= plan.lo[d] && p[d] <= plan.hi[d]) {
                if let Some(fc_i) = ff.nearest_cell(p) {
                    fa2.s1_cells[ci] = ff.s1_cells[fc_i];
                }
            }
        }
        fa2.s1_nodal = filasim_core::stress::recover_nodal(&fa2.grid, &fa2.s1_cells);

        // Feature triangles: fillet face, inside the box, 2 coarse cells clear.
        let ftris: Vec<[f32; 9]> = (0..work.mesh.tris.len())
            .filter(|&i| work.face[i] == case.fillet_face)
            .map(|i| work.mesh.tris[i])
            .collect();
        let keep = scored_tris(&run.grid, &ftris, plan.lo, plan.hi, plan.open, 2.0 * hc, None);
        let inbox = |t: &[f32; 9]| (0..3).all(|d| { let c = centroid(t)[d]; c >= plan.lo[d] && c <= plan.hi[d] });
        let feature: Vec<usize> = (0..work.mesh.tris.len())
            .filter(|&i| work.face[i] == case.fillet_face)
            .enumerate()
            .filter(|&(k, i)| keep[k] && inbox(&work.mesh.tris[i]))
            .map(|(_, i)| i)
            .collect();

        let readers = ["painted", "mapT", "cells", "cellsF3", "shell"];
        for m in readers {
            let v_c = peak(&read(m, &fc, &work, &feature, &opts));
            let v_a1 = peak(&read(m, &fa1, &work, &feature, &opts));
            let v_a2 = if m == "painted" || m == "cells" { peak(&read(m, &fa2, &work, &feature, &opts)) } else { f64::NAN };
            let v_b = peak(&read(m, &fb, &work, &feature, &opts));
            let v_f = peak(&read(m, &ff, &work, &feature, &opts));
            let gap = v_c - v_f;
            let share_rb = (v_a1 - v_f) / gap;
            let share_dc = (v_b - v_f) / gap;
            md.push_str(&format!(
                "| {lc} | {m} | {:+.1} | {:+.1} | {} | {:+.1} | {:+.1} | {:.0} % | {:.0} % |\n",
                pct(v_c, rf.s1),
                pct(v_a1, rf.s1),
                if v_a2.is_finite() { format!("{:+.1}", pct(v_a2, rf.s1)) } else { "-".into() },
                pct(v_b, rf.s1),
                pct(v_f, rf.s1),
                100.0 * share_rb,
                100.0 * share_dc
            ));
            let k = format!("E0.2.{lc}.{m}");
            rows.i(&format!("{k}.Rc_Uc"), pct(v_c, rf.s1));
            rows.i(&format!("{k}.a1"), pct(v_a1, rf.s1));
            rows.i(&format!("{k}.a2"), pct(v_a2, rf.s1));
            rows.i(&format!("{k}.b"), pct(v_b, rf.s1));
            rows.i(&format!("{k}.Rf_Uf"), pct(v_f, rf.s1));
        }
        println!(
            "  E0.2 {lc}: box {:?}..{:?} h={} {} cells, slip {:.1e}, face {:+.1}%, injected {injected} coarse nodes ({missing} without fine support), {} scored fillet tris",
            plan.lo, plan.hi, plan.h, plan.cells, run.diag.driver_slip, 100.0 * run.diag.face_stress, feature.len()
        );
        md.push_str(&format!(
            "| {lc} | (box) | slip {:.1e}, cut-face {:+.1} %, {} sub cells | {injected} coarse nodes injected, {missing} unsupported | | | | | |\n",
            run.diag.driver_slip,
            100.0 * run.diag.face_stress,
            plan.cells
        ));

        // Profile image along the hot-spot meridian, painted reader.
        let sf0 = prof.arclen(30.0, 4.0);
        let sf1 = prof.arclen(31.0, 3.0);
        let (u0, u1) = (sf0 - 1.2, sf1 + 1.2);
        let along = |fl: &Fields, tensor: bool| -> Vec<[f64; 2]> {
            (0..=300)
                .map(|i| {
                    let sa = u0 + (u1 - u0) * i as f64 / 300.0;
                    let qq = prof.at(sa);
                    let p = [qq[0], qq[1] * phi.cos(), qq[1] * phi.sin()];
                    let v = if tensor {
                        fl.tensor_at(p, false).map(|s| principals(s)[0]).unwrap_or(f64::NAN)
                    } else {
                        fl.painted_at(p)
                    };
                    [sa, v]
                })
                .collect()
        };
        let refc: Vec<[f64; 2]> = (0..=300).map(|i| { let sa = u0 + (u1 - u0) * i as f64 / 300.0; [sa, rf.surf.s1(sa, phi)] }).collect();
        let series = vec![
            Series { label: "REFERENCE", color: render::BLACK, pts: refc, dots: false, thick: true },
            Series { label: "RC(UC) STATUS QUO", color: [200, 0, 0], pts: along(&fc, false), dots: false, thick: true },
            Series { label: "(A1) RC(I UF)", color: [230, 130, 0], pts: along(&fa1, false), dots: false, thick: false },
            Series { label: "(A2) UF AT COARSE CENTRES", color: [150, 100, 0], pts: along(&fa2, false), dots: false, thick: false },
            Series { label: "(B) RF(P UC)", color: [0, 110, 220], pts: along(&fb, false), dots: false, thick: false },
            Series { label: "RF(UF) SUBMODEL", color: [0, 150, 0], pts: along(&ff, false), dots: false, thick: true },
        ];
        let mut cv = Canvas::new(900, 380);
        cv.text(20, 10, &format!("E0.2 T7REAL {lc}: PAINTED S1 ALONG THE HOT-SPOT MERIDIAN"), 2, render::BLACK);
        let ymax = rf.s1 * 1.1;
        render::line_plot(&mut cv, 70, 50, 560, 280, (u0, u1), (0.0, ymax), &series, "ARC LENGTH ALONG PROFILE (MM); FILLET = TICKED SPAN");
        let file = format!("E0.2_{lc}.png");
        cv.save_png(&img_dir.join(&file));
        imgs.push_str(&format!("\n![E0.2 {lc}](stressbench-img/{file})\n"));
        let _ = cyl_x;
    }
    md.push_str(&imgs);
}

// =================================================================== E0.5

fn cell_at(g: &VoxelGrid, p: [f64; 3]) -> Option<usize> {
    let c = |d: usize, n: usize| -> Option<usize> {
        let f = ((p[d] - g.origin[d]) / g.h).floor();
        (f >= 0.0 && (f as usize) < n).then_some(f as usize)
    };
    Some(g.cell_index(c(0, g.nx)?, c(1, g.ny)?, c(2, g.nz)?))
}

/// Harness-side copy of `submodel::continues_outside` (private there): is
/// the box face `(axis, upper)` an ARTIFICIAL cut at this node? Four probes
/// half a global cell outside the face.
fn continues_outside(global: &VoxelGrid, p: [f64; 3], axis: usize, upper: bool) -> bool {
    let step = if upper { 0.5 } else { -0.5 } * global.h;
    let (a, b) = ((axis + 1) % 3, (axis + 2) % 3);
    for &da in &[-0.25, 0.25] {
        for &db in &[-0.25, 0.25] {
            let mut q = p;
            q[axis] += step;
            q[a] += da * global.h;
            q[b] += db * global.h;
            if let Some(ci) = cell_at(global, q) {
                if global.scale[ci] > 0.0 {
                    return true;
                }
            }
        }
    }
    false
}

/// Rebuild the §27 driver for a SOLID box with no re-applied BCs, exactly as
/// `submodel::run_mode` does (penalty springs `k = 300·e0·h_sub` on artificial
/// cut-face nodes, forces `k·u_d`, NOT `prescribed`).
fn driver_problem(
    global: &VoxelGrid,
    u_global: &[f32],
    sub: &VoxelGrid,
    plan: &filasim_core::submodel::BoxPlan,
    e0: f64,
) -> filasim_core::NodeProblem {
    let act_g = active_nodes(global);
    let act_s = active_nodes(sub);
    let k = 300.0 * e0 * sub.h;
    let mut np = filasim_core::NodeProblem::default();
    let eps_pos = 1e-9 * plan.h.max(1.0);
    for n in 0..act_s.len() {
        if !act_s[n] {
            continue;
        }
        let p = node_pos(sub, n);
        let mut artificial = false;
        for d in 0..3 {
            if (p[d] - plan.lo[d]).abs() <= eps_pos {
                artificial |= continues_outside(global, p, d, false);
            }
            if (p[d] - plan.hi[d]).abs() <= eps_pos {
                artificial |= continues_outside(global, p, d, true);
            }
        }
        if !artificial {
            continue;
        }
        let Some(ud) = sample_u(global, u_global, &act_g, p) else { continue };
        for d in 0..3 {
            let mut dir = [0f64; 3];
            dir[d] = 1.0;
            np.springs.push((n as u32, dir, k));
            if ud[d] != 0.0 {
                let mut f = [0f64; 3];
                f[d] = k * ud[d];
                np.forces.push((n as u32, f));
            }
        }
    }
    np
}

/// Fillet triangles of the working mesh inside a box, `margin` clear of
/// every artificial cut face.
fn box_feature(work: &crate::geom::Part, fillet: u32, grid: &VoxelGrid, plan: &filasim_core::submodel::BoxPlan, margin: f64) -> Vec<usize> {
    let ftris: Vec<[f32; 9]> = (0..work.mesh.tris.len()).filter(|&i| work.face[i] == fillet).map(|i| work.mesh.tris[i]).collect();
    let keep = scored_tris(grid, &ftris, plan.lo, plan.hi, plan.open, margin, None);
    (0..work.mesh.tris.len())
        .filter(|&i| work.face[i] == fillet)
        .enumerate()
        .filter(|&(k, i)| keep[k] && (0..3).all(|d| { let c = centroid(&work.mesh.tris[i])[d]; c >= plan.lo[d] && c <= plan.hi[d] }))
        .map(|(_, i)| i)
        .collect()
}

/// **E0.5 — the exact cut-cell operator on a submodel box.** Replicates the
/// shipping solid-box solve harness-side (checked against `run.u`), then
/// solves the same box with `SolverCache::set_cut` (exact 24×24 cut-cell
/// matrices, octree depth 4) and reads both back identically. Prediction from
/// the report: the painted peak does not move. A move revives H2 as a
/// STIFFNESS effect. The global grid gets the same operator for comparison.
pub fn e05(rows: &mut Rows, md: &mut String, nu: f64) {
    use filasim_core::bvh::WindingBvh;
    use filasim_core::cutcell::{CutGeometry, CutStiffness};
    use filasim_core::solve::{solve_cached, SolverCache};
    let Some(case) = t7_real(nu) else { return };
    let prof = Profile::shaft(6.0, 3.0, 1.0, 30.0, 60.0);
    let work = working_mesh(&case.part);
    let opts = ShellOpts::new(E0, nu, None);
    // The exact CAD solid in closed form (the meshStep tessellation deviates
    // from it by ≤ 0.005 mm): D12 on [0,30], torus r_f = 1 to d6 on [30,31],
    // d6 to 60. The mesh winding number is the same set to within that chord
    // error and ~1000× slower inside the depth-4 moment octree.
    let _ = WindingBvh::build;
    let inside = |p: [f64; 3]| -> bool {
        let (x, r) = (p[0], (p[1] * p[1] + p[2] * p[2]).sqrt());
        if !(0.0..=60.0).contains(&x) {
            return false;
        }
        let rb = if x <= 30.0 {
            6.0
        } else if x < 31.0 {
            4.0 - (1.0 - (x - 31.0) * (x - 31.0)).max(0.0).sqrt()
        } else {
            3.0
        };
        r <= rb
    };
    md.push_str(&format!("\n### E0.5 exact cut-cell operator on the submodel box (T7 real, refine 4, nu = {nu})\n\n"));
    md.push_str("Signed peak error vs the axisymmetric reference (%), fillet triangles inside the box, 2 global cells clear of the cut faces.\n\n");
    md.push_str("| LC | h_global → h_sub | reader | ersatz box (ships) | exact-cut box | Δ box (points) | global ersatz | global exact-cut | Δ global |\n|---|---|---|---|---|---|---|---|---|\n");
    let mut checks = String::new();
    for (lc, load) in case.loads.clone() {
        let rf = shaftcase::reference(&case, load, 3);
        let bcs = shaftcase::bcs_for(&case.part, 60.0, load);
        for &hg in &[0.5f64, 0.25] {
            let grid = VoxelGrid::voxelize(&case.part.mesh, hg);
            let sv = shaftcase::solve(&case.part, grid, 0.0, &bcs, nu);
            let s = SolveSettings { e0: E0, nu, tol: 1e-8, max_iter: 4000, ..Default::default() };
            let phi = if rf.axisymmetric { PI } else { rf.at_theta };
            let q = prof.at(rf.at_s);
            let req = RefineRequest {
                mesh: &case.part.mesh,
                global: &sv.grid,
                u_global: &sv.u,
                eps_global: None,
                bcs: &bcs,
                settings: &s,
                accel: [0.0; 3],
                density: 1.24e-9,
                printed: None,
                center: [q[0], q[1] * phi.cos(), q[1] * phi.sin()],
                half_cells: 8,
                refine: 4,
                cell_cap: 12_000_000,
            };
            let (plan, run, _) = submodel::refine(&req).expect("refine");
            let np = driver_problem(&sv.grid, &sv.u, &run.grid, &plan, E0);
            let ss = SolveSettings { tol: 1e-8, max_iter: 3000, ..s };
            let mut slot = None;
            let r0 = solve_cached(&mut slot, &run.grid, run.levels, &np, &ss, run.eps.clone(), 1e-8, 3000)
                .expect("control solve")
                .into_solution(&run.grid);
            let umax = run.u.iter().fold(0f32, |m, x| m.max(x.abs()));
            let repl = r0.u.iter().zip(&run.u).map(|(a, b)| (a - b).abs()).fold(0f32, f32::max) / umax;
            let cg = CutGeometry::build(&run.grid, &inside, 4);
            let cs = CutStiffness::build(&cg, run.grid.cell_count(), E0, nu, run.grid.h);
            let ncut = cs.len();
            let mut cache = SolverCache::build(&run.grid, run.levels, &np, &ss, run.eps.clone());
            cache.set_cut(cs);
            let mut slot2 = Some(cache);
            let r1 = solve_cached(&mut slot2, &run.grid, run.levels, &np, &ss, run.eps.clone(), 1e-8, 3000)
                .expect("exact-cut solve")
                .into_solution(&run.grid);
            let moved = r1.u.iter().zip(&r0.u).map(|(a, b)| (a - b).abs()).fold(0f32, f32::max) / umax;
            // Global exact-cut solve (the same operator at print h).
            let gcg = CutGeometry::build(&sv.grid, &inside, 4);
            let gcs = CutStiffness::build(&gcg, sv.grid.cell_count(), E0, nu, sv.grid.h);
            let gasm = filasim_core::attach::assemble(&case.part.mesh, &sv.grid, &bcs, None, &s).expect("assemble");
            let glev = {
                // sv.grid is already padded; re-padding is a no-op that returns the level count.
                filasim_core::pad_for_levels(&sv.grid, s.max_levels).1
            };
            let mut gcache = SolverCache::build(&sv.grid, glev, &gasm.problem, &s, sv.grid.scale.clone());
            gcache.set_cut(gcs);
            let mut gslot = Some(gcache);
            let gr = solve_cached(&mut gslot, &sv.grid, glev, &gasm.problem, &s, sv.grid.scale.clone(), 1e-8, 4000)
                .expect("global exact-cut")
                .into_solution(&sv.grid);

            let f_ers = Fields::new(&run.grid, &run.u, &run.eps, E0, nu);
            let f_cut = Fields::new(&run.grid, &r1.u, &run.eps, E0, nu);
            let g_ers = Fields::new(&sv.grid, &sv.u, &sv.grid.scale, E0, nu);
            let g_cut = Fields::new(&sv.grid, &gr.u, &sv.grid.scale, E0, nu);
            let feature = box_feature(&work, case.fillet_face, &run.grid, &plan, 2.0 * hg);
            for m in ["painted", "mapT", "cells", "shell"] {
                let a = pct(peak(&read(m, &f_ers, &work, &feature, &opts)), rf.s1);
                let b = pct(peak(&read(m, &f_cut, &work, &feature, &opts)), rf.s1);
                let ga = pct(peak(&read(m, &g_ers, &work, &feature, &opts)), rf.s1);
                let gb = pct(peak(&read(m, &g_cut, &work, &feature, &opts)), rf.s1);
                md.push_str(&format!(
                    "| {lc} | {hg} → {} | {m} | {a:+.2} | {b:+.2} | {:+.2} | {ga:+.2} | {gb:+.2} | {:+.2} |\n",
                    plan.h,
                    b - a,
                    gb - ga
                ));
                let k = format!("E0.5.{lc}.h{hg}.{m}");
                rows.i(&format!("{k}.ersatz"), a);
                rows.i(&format!("{k}.exact"), b);
                rows.i(&format!("{k}.global_ersatz"), ga);
                rows.i(&format!("{k}.global_exact"), gb);
            }
            println!(
                "  E0.5 {lc} h={hg}: replication {repl:.2e}, exact-cut moved u by {moved:.2e}; {ncut} cut cells; iters {} / {}",
                r0.iterations, r1.iterations
            );
            checks.push_str(&format!(
                "- {lc} h={hg}: harness replication of the shipping box solve max|Δu|/max|u| = {repl:.1e}; exact cut moved u by {moved:.1e} (max, relative); {ncut} exact cut cells; MGCG iterations {} → {}\n",
                r0.iterations, r1.iterations
            ));
        }
    }
    md.push_str("\n");
    md.push_str(&checks);
}

// =================================================================== E0.3

#[derive(Clone, Copy, Debug)]
pub enum Conv {
    CenterFull,
    CenterOcc,
    Inflate,
    Floor(f32),
    Majority,
}

impl Conv {
    pub fn label(&self) -> String {
        match self {
            Conv::CenterFull => "center-full".into(),
            Conv::CenterOcc => "center-occ".into(),
            Conv::Inflate => "inflate (no floor)".into(),
            Conv::Floor(f) if (*f - 0.15).abs() < 1e-6 => "inflate+floor 0.15 (ships)".into(),
            Conv::Floor(f) => format!("inflate+floor {f:.2}"),
            Conv::Majority => "majority-50%".into(),
        }
    }
}

/// `VoxelGrid::voxelize`'s extent and kernel, re-run harness-side with a
/// chosen cut-cell convention (the meshbench conventions, here on a mesh).
/// `Conv::Floor(0.15)` reproduces production bit-for-bit (asserted).
pub fn voxelize_conv(mesh: &filasim_core::TriMesh, h: f64, conv: Conv) -> VoxelGrid {
    use filasim_core::bvh::WindingBvh;
    let prod = VoxelGrid::voxelize(mesh, h);
    let (nx, ny, nz, o) = (prod.nx, prod.ny, prod.nz, prod.origin);
    let bvh = WindingBvh::build(mesh);
    let n = nx * ny * nz;
    let mut cin = vec![false; n];
    for cz in 0..nz {
        for cy in 0..ny {
            for cx in 0..nx {
                let q = [o[0] + (cx as f64 + 0.5) * h, o[1] + (cy as f64 + 0.5) * h, o[2] + (cz as f64 + 0.5) * h];
                cin[(cz * ny + cy) * nx + cx] = bvh.winding_number(q).abs() >= 0.5;
            }
        }
    }
    let at = |x: i64, y: i64, z: i64| -> bool {
        x >= 0 && y >= 0 && z >= 0 && x < nx as i64 && y < ny as i64 && z < nz as i64
            && cin[((z as usize) * ny + y as usize) * nx + x as usize]
    };
    let mut scale = vec![0f32; n];
    for cz in 0..nz {
        for cy in 0..ny {
            for cx in 0..nx {
                let i = (cz * ny + cy) * nx + cx;
                let (x, y, z) = (cx as i64, cy as i64, cz as i64);
                let me = cin[i];
                let same = [(x - 1, y, z), (x + 1, y, z), (x, y - 1, z), (x, y + 1, z), (x, y, z - 1), (x, y, z + 1)]
                    .iter()
                    .all(|&(a, b, c)| at(a, b, c) == me);
                let occ = if same {
                    if me { 1.0 } else { 0.0 }
                } else {
                    let mut pts = [[0f64; 3]; 27];
                    let mut k = 0;
                    for a in 0..3 {
                        for b in 0..3 {
                            for c in 0..3 {
                                pts[k] = [
                                    o[0] + (cx as f64 + (2 * a + 1) as f64 / 6.0) * h,
                                    o[1] + (cy as f64 + (2 * b + 1) as f64 / 6.0) * h,
                                    o[2] + (cz as f64 + (2 * c + 1) as f64 / 6.0) * h,
                                ];
                                k += 1;
                            }
                        }
                    }
                    let mut w = [0f64; 27];
                    bvh.winding_number_batch(&pts, &mut w);
                    w.iter().filter(|&&x| x.abs() >= 0.5).count() as f32 / 27.0
                };
                scale[i] = match conv {
                    Conv::CenterFull => if me { 1.0 } else { 0.0 },
                    Conv::CenterOcc => if me { occ.max(1.0 / 27.0) } else { 0.0 },
                    Conv::Inflate => occ,
                    Conv::Floor(f) => if occ >= f { occ } else { 0.0 },
                    Conv::Majority => if occ >= 0.5 { 1.0 } else { 0.0 },
                };
            }
        }
    }
    let g = VoxelGrid { nx, ny, nz, h, origin: o, scale };
    if let Conv::Floor(f) = conv {
        if (f - 0.15).abs() < 1e-6 {
            assert_eq!(g.scale, prod.scale, "harness voxelizer drifted from production");
        }
    }
    g
}

/// **E0.3b — ersatz inflation/derate of concave cut cells (H2).** The cut-cell
/// convention swept on the T7 fillet, graded on the DISPLAYED read-back.
pub fn e03_conventions(rows: &mut Rows, md: &mut String, nu: f64) {
    let Some(case) = t7_real(nu) else { return };
    let work = working_mesh(&case.part);
    let opts = ShellOpts::new(E0, nu, None);
    let feature: Vec<usize> = (0..work.mesh.tris.len()).filter(|&i| work.face[i] == case.fillet_face).collect();
    let convs = [
        Conv::Floor(0.15),
        Conv::Floor(0.25),
        Conv::Floor(0.35),
        Conv::Floor(0.5),
        Conv::Inflate,
        Conv::CenterOcc,
        Conv::CenterFull,
        Conv::Majority,
    ];
    md.push_str(&format!("\n### E0.3b cut-cell convention sweep on the T7 fillet (real import, nu = {nu}) — displayed read-back\n\n"));
    md.push_str("Signed peak error vs the axisymmetric reference (%).\n\n");
    md.push_str("| LC | h | convention | solid cells | painted | mapT | nearest | cells | shell |\n|---|---|---|---|---|---|---|---|---|\n");
    for (lc, load) in case.loads.clone() {
        let rf = shaftcase::reference(&case, load, 3);
        let bcs = shaftcase::bcs_for(&case.part, 60.0, load);
        for &h in &[0.5f64, 0.25] {
            for conv in convs {
                let g = voxelize_conv(&case.part.mesh, h, conv);
                let solid = g.solid_count();
                let sv = shaftcase::solve(&case.part, g, 0.0, &bcs, nu);
                let f = Fields::new(&sv.grid, &sv.u, &sv.grid.scale, E0, nu);
                let mut cols = Vec::new();
                for m in ["painted", "mapT", "nearest", "cells", "shell"] {
                    let e = pct(peak(&read(m, &f, &work, &feature, &opts)), rf.s1);
                    rows.i(&format!("E0.3.{lc}.h{h}.{}.{m}", conv.label().replace(' ', "_")), e);
                    cols.push(format!("{e:+.1}"));
                }
                md.push_str(&format!("| {lc} | {h} | {} | {solid} | {} |\n", conv.label(), cols.join(" | ")));
            }
        }
    }
}

// =================================================================== E0.4

/// **E0.4 — grid-orientation aliasing (H4) on the T7 fillet.** The real
/// import rotated rigidly about z (bar axis tilts in the xy plane) and about y,
/// by 15/30/45°; loads rotate with the part, BC faces are picked by CAD face id
/// (never by position). The status quo's peak spread over orientations has
/// never been measured.
pub fn e04(rows: &mut Rows, md: &mut String, img_dir: &std::path::Path, nu: f64) {
    use crate::geom::{rotate_part, rotate_point};
    use filasim_core::attach::{BcKind, BcSpec};
    let Some(case) = t7_real(nu) else { return };
    let cap0 = geom::face_by_geometry(&case.part, |c| c[0] <= 1e-3);
    let cap1 = geom::face_by_geometry(&case.part, |c| c[0] >= 60.0 - 1e-3);
    let opts = ShellOpts::new(E0, nu, None);
    let methods = ["painted", "mapT", "nearest", "cells", "shell", "shellS", "A1u"];
    md.push_str(&format!("\n### E0.4 grid-orientation sweep on the T7 fillet (real import, nu = {nu})\n\n"));
    md.push_str("Signed peak error % (max over the fillet face) per orientation; spread = (max − min) / mean of the PEAK VALUE over the 7 orientations.\n\n");
    let mut imgs = String::new();
    for (lc, load) in [("LC1", ShaftLoad::Axial(1000.0)), ("LC2", ShaftLoad::Shear(50.0))] {
        let rf = shaftcase::reference(&case, load, 3);
        for &h in &[0.5f64, 0.25] {
            md.push_str(&format!("\n**{lc}, h = {h}**\n\n| orientation | {} |\n|---|{}\n", methods.join(" | "), "---|".repeat(methods.len())));
            let mut vals: Vec<Vec<f64>> = vec![Vec::new(); methods.len()];
            let mut plot: Vec<Vec<[f64; 2]>> = vec![Vec::new(); 2 * methods.len()];
            for (ai, (an, axis)) in [("z", [0.0, 0.0, 1.0]), ("y", [0.0, 1.0, 0.0])].into_iter().enumerate() {
                for &deg in &[0.0f64, 15.0, 30.0, 45.0] {
                    if ai == 1 && deg == 0.0 {
                        continue;
                    }
                    let ang = deg.to_radians();
                    let part = rotate_part(&case.part, axis, ang);
                    let fixed: Vec<u32> = (0..part.face.len() as u32).filter(|&i| part.face[i as usize] == cap0).collect();
                    let tip: Vec<u32> = (0..part.face.len() as u32).filter(|&i| part.face[i as usize] == cap1).collect();
                    let kind = match load {
                        ShaftLoad::Axial(f) => BcKind::Force(rotate_point([f, 0.0, 0.0], axis, ang)),
                        ShaftLoad::Shear(f) => BcKind::Force(rotate_point([0.0, f, 0.0], axis, ang)),
                        ShaftLoad::Torque(t) => BcKind::Moment(rotate_point([t, 0.0, 0.0], axis, ang)),
                        ShaftLoad::Moment(m) => BcKind::Moment(rotate_point([0.0, 0.0, -m], axis, ang)),
                    };
                    let bcs = vec![BcSpec { kind: BcKind::Fixed, tris: fixed }, BcSpec { kind, tris: tip }];
                    let grid = VoxelGrid::voxelize(&part.mesh, h);
                    let sv = shaftcase::solve(&part, grid, 0.0, &bcs, nu);
                    let mut f = Fields::new(&sv.grid, &sv.u, &sv.grid.scale, E0, nu);
                    f.set_free(&part, &bcs);
                    let work = working_mesh(&part);
                    let feature: Vec<usize> = (0..work.mesh.tris.len()).filter(|&i| work.face[i] == case.fillet_face).collect();
                    let mut cols = Vec::new();
                    for (k, m) in methods.iter().enumerate() {
                        let v = peak(&read(m, &f, &work, &feature, &opts));
                        vals[k].push(v);
                        plot[2 * k + ai].push([deg, pct(v, rf.s1)]);
                        rows.i(&format!("E0.4.{lc}.h{h}.{an}{deg}.{m}"), pct(v, rf.s1));
                        cols.push(format!("{:+.1}", pct(v, rf.s1)));
                    }
                    if ai == 1 && deg == 0.0 {
                        continue;
                    }
                    md.push_str(&format!("| about {an} {deg}° | {} |\n", cols.join(" | ")));
                    if deg == 0.0 {
                        // The axis-y sweep shares the unrotated point.
                        for k in 0..methods.len() {
                            let p0 = plot[2 * k][0];
                            plot[2 * k + 1].push(p0);
                        }
                    }
                }
            }
            let mut sp = Vec::new();
            for (k, m) in methods.iter().enumerate() {
                let v = &vals[k];
                let mean = v.iter().sum::<f64>() / v.len() as f64;
                let mx = v.iter().cloned().fold(f64::MIN, f64::max);
                let mn = v.iter().cloned().fold(f64::MAX, f64::min);
                let spread = 100.0 * (mx - mn) / mean;
                rows.i(&format!("E0.4.{lc}.h{h}.{m}.spread_pct"), spread);
                sp.push(format!("{spread:.1} %"));
            }
            md.push_str(&format!("| **spread** | {} |\n", sp.join(" | ")));
            let colors: [[u8; 3]; 7] = [[200, 0, 0], [0, 110, 220], [230, 130, 0], [120, 120, 120], [140, 0, 180], [0, 160, 0], [0, 170, 170]];
            let mut series = Vec::new();
            let labels: Vec<String> = methods.iter().flat_map(|m| [format!("{} ABOUT Z", m.to_uppercase()), format!("{} ABOUT Y", m.to_uppercase())]).collect();
            for (k, _) in methods.iter().enumerate() {
                for ai in 0..2 {
                    let mut pts = plot[2 * k + ai].clone();
                    pts.sort_by(|a, b| a[0].partial_cmp(&b[0]).unwrap());
                    series.push(Series { label: &labels[2 * k + ai], color: colors[k], pts, dots: ai == 1, thick: ai == 0 });
                }
            }
            let all: Vec<f64> = plot.iter().flatten().map(|p| p[1]).collect();
            let ylo = all.iter().cloned().fold(f64::MAX, f64::min).min(0.0) - 2.0;
            let yhi = all.iter().cloned().fold(f64::MIN, f64::max).max(0.0) + 2.0;
            let mut cv = Canvas::new(900, 380);
            cv.text(20, 10, &format!("E0.4 T7REAL {lc} H={h}: PEAK ERROR % VS ROTATION (LINES ABOUT Z, DOTS ABOUT Y)"), 2, render::BLACK);
            render::line_plot(&mut cv, 70, 50, 520, 280, (0.0, 45.0), (ylo, yhi), &series, "ROTATION (DEG)");
            let file = format!("E0.4_{lc}_h{h}.png");
            cv.save_png(&img_dir.join(&file));
            imgs.push_str(&format!("\n![E0.4 {lc} h={h}](stressbench-img/{file})\n"));
        }
    }
    md.push_str(&imgs);
}

// =================================================================== E0.6

/// Edge statistics of a set of triangles on a body of revolution about +X:
/// mean edge length split into MERIDIONAL and CIRCUMFERENTIAL components.
pub fn rev_edge_stats(tris: &[[f32; 9]]) -> (f64, f64, f64) {
    let (mut mer, mut circ, mut n) = (0.0, 0.0, 0usize);
    let mut maxe: f64 = 0.0;
    for t in tris {
        for (a, b) in [(0usize, 1usize), (1, 2), (2, 0)] {
            let pa = [t[3 * a] as f64, t[3 * a + 1] as f64, t[3 * a + 2] as f64];
            let pb = [t[3 * b] as f64, t[3 * b + 1] as f64, t[3 * b + 2] as f64];
            let mid = [(pa[0] + pb[0]) / 2.0, (pa[1] + pb[1]) / 2.0, (pa[2] + pb[2]) / 2.0];
            let phi = mid[2].atan2(mid[1]);
            let tang = [0.0, -phi.sin(), phi.cos()];
            let e = [pb[0] - pa[0], pb[1] - pa[1], pb[2] - pa[2]];
            let ec = e[0] * tang[0] + e[1] * tang[1] + e[2] * tang[2];
            let em = ((e[0] * e[0] + e[1] * e[1] + e[2] * e[2]) - ec * ec).max(0.0).sqrt();
            mer += em;
            circ += ec.abs();
            maxe = maxe.max((e[0] * e[0] + e[1] * e[1] + e[2] * e[2]).sqrt());
            n += 1;
        }
    }
    (mer / n.max(1) as f64, circ / n.max(1) as f64, maxe)
}

/// **E0.6 — shell sensitivity to the tessellation.** `roundbarwithstep.step`
/// tessellated by meshStep with varied surfaceDeviation / maxEdge / remesh
/// (KRSH variants written by `scripts/stressbench/tess-variants.mjs` into
/// `target/stressbench-geom/tess/`), plus synthetic `revolve()` meshes whose
/// fillet row counts bracket the real ones. One solve per (h, LC) on the
/// AUTO import; every tessellation only READS that solve (the shell reads
/// any surface it is given) — so the column differences are the tessellation
/// alone.
pub fn e06(rows: &mut Rows, md: &mut String, nu: f64) {
    let Some(case) = t7_real(nu) else { return };
    let dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../target/stressbench-geom/tess");
    let mut variants: Vec<(String, geom::Part)> = Vec::new();
    if let Ok(rd) = std::fs::read_dir(&dir) {
        let mut names: Vec<String> = rd.filter_map(|e| e.ok()).map(|e| e.file_name().to_string_lossy().to_string()).filter(|n| n.ends_with(".bin")).collect();
        names.sort();
        for n in names {
            if let Some(p) = geom::load_krsh(dir.join(&n).to_str().unwrap()) {
                variants.push((n.trim_end_matches(".bin").to_string(), p));
            }
        }
    }
    for (nt, na) in [(240usize, 64usize), (240, 16), (240, 8), (120, 8), (480, 8)] {
        variants.push((format!("synthetic nt{nt} arc{na}"), geom::shaft(6.0, 3.0, 1.0, 30.0, 60.0, nt, na, 0.5)));
    }
    let opts = ShellOpts::new(E0, nu, None);
    md.push_str(&format!("\n### E0.6 shell sensitivity to the tessellation (T7, nu = {nu}; one solve on the auto import per h, every tessellation READS it)\n\n"));
    md.push_str("| tessellation | fillet tris | mean meridional edge | mean circumf. edge | rows across fillet | LC | h | edge/h (shell) | shell % | shell p99.9 % | painted % | A1u % |\n|---|---|---|---|---|---|---|---|---|---|---|---|\n");
    for (lc, load) in [("LC2", ShaftLoad::Shear(50.0)), ("LC1", ShaftLoad::Axial(1000.0))] {
        let rf = shaftcase::reference(&case, load, 3);
        let bcs = shaftcase::bcs_for(&case.part, 60.0, load);
        for &h in &[0.5f64, 0.25, 0.125] {
            let grid = VoxelGrid::voxelize(&case.part.mesh, h);
            let sv = shaftcase::solve(&case.part, grid, 0.0, &bcs, nu);
            let mut f = Fields::new(&sv.grid, &sv.u, &sv.grid.scale, E0, nu);
            for (name, part) in &variants {
                let ff = if name.starts_with("synthetic") { 3 } else { geom::face_by_geometry(part, |c| (30.02..=30.98).contains(&c[0])) };
                let work = working_mesh(part);
                let feature: Vec<usize> = (0..work.mesh.tris.len()).filter(|&i| work.face[i] == ff).collect();
                let ftris: Vec<[f32; 9]> = feature.iter().map(|&i| work.mesh.tris[i]).collect();
                let (mer, circ, _) = rev_edge_stats(&ftris);
                let rows_across = 0.5 * PI * 1.0 / mer.max(1e-9);
                let sh = read("shell", &f, &work, &feature, &opts);
                let vals: Vec<f64> = sh.iter().map(|s| s.v).collect();
                let pk = peak(&sh);
                let p999 = crate::metrics::percentile(&vals, 0.999);
                let pa = peak(&read("painted", &f, &work, &feature, &opts));
                // Traction-free = everything but the two end caps (the BC faces).
                f.free = Some(
                    work.mesh
                        .tris
                        .iter()
                        .map(|t| {
                            let x = crate::geom::centroid(t)[0];
                            x > 1e-3 && x < 60.0 - 1e-3
                        })
                        .collect(),
                );
                let pu = peak(&read("A1u", &f, &work, &feature, &opts));
                let sq =filasim_core::surfshell::shell_stress(&f.grid, &f.u, &f.active, &ftris, &opts);
                md.push_str(&format!(
                    "| {name} | {} | {mer:.3} | {circ:.3} | {rows_across:.1} | {lc} | {h} | {:.2} | {:+.1} | {:+.1} | {:+.1} | {:+.1} |\n",
                    feature.len(),
                    sq.quality.edge_h_mean,
                    pct(pk, rf.s1),
                    pct(p999, rf.s1),
                    pct(pa, rf.s1),
                    pct(pu, rf.s1)
                ));
                rows.i(&format!("E0.6.{}.{lc}.h{h}.A1u_pct", name.replace(' ', "_")), pct(pu, rf.s1));
                let key = format!("E0.6.{}.{lc}.h{h}", name.replace(' ', "_"));
                rows.i(&format!("{key}.shell_pct"), pct(pk, rf.s1));
                rows.i(&format!("{key}.shell_p999_pct"), pct(p999, rf.s1));
                rows.i(&format!("{key}.painted_pct"), pct(pa, rf.s1));
            }
        }
    }
}

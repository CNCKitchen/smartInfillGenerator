// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 Stefan Hermann (CNC Kitchen) <stefan@cnckitchen.com>

//! Stage-1 experiments that combine A1u with the shipping §27 transient
//! submodel: at print resolution (2 cells per fillet radius) no recovery
//! from the global solve can see the peak — the information is not in the
//! field — but the §27 box refines 4× locally, which puts 8 cells across the
//! radius, the regime where A1u reads within a few per cent. Today the box
//! is read with `painted` (−9 % at 16 c/r, E0.2) or raw cells.

use crate::geom::{centroid, Profile};
use crate::metrics::pct;
use crate::readers::{read, working_mesh, Fields, Sample};
use crate::shaftcase::{self, E0};
use crate::tsv::Rows;
use filasim_core::submodel::{self, RefineRequest};
use filasim_core::surfshell::{scored_tris, ShellOpts};
use filasim_core::{SolveSettings, VoxelGrid};
use std::f64::consts::PI;
use std::time::Instant;

fn peak(s: &[Sample]) -> f64 {
    s.iter().map(|x| x.v).filter(|v| v.is_finite()).fold(f64::NAN, f64::max)
}

/// **§27 box + A1u** on the T7 real import: driver h_c = 0.5 (print
/// resolution, 2 c/r) and 0.25 (4 c/r), shipping `submodel::refine` at
/// refine 4 (box h = 0.125 / 0.0625 → 8 / 16 c/r), every reader on the box
/// field over the fillet triangles 2 coarse cells clear of the cut faces.
pub fn box_a1u(rows: &mut Rows, md: &mut String, case: &shaftcase::ShaftCase, hcs: &[f64]) {
    let nu = case.nu;
    let sh = case.shaft;
    let prof = Profile::shaft(sh.rb, sh.rs, sh.rf, sh.zs, sh.len);
    let work = working_mesh(&case.part);
    let opts = ShellOpts::new(E0, nu, None);
    let readers = ["painted", "cells", "shell", "shellS", "A1u", "A1u+tavg"];
    md.push_str(&format!("
### §27 box + A1u ({}, r_f = {}, refine 4, box ±8 coarse cells, nu = {nu})

", case.id, sh.rf));
    md.push_str("Signed peak error vs the axisymmetric reference (%) over the fillet triangles inside the box, 2 coarse cells clear of every cut face. Global columns: the same readers on the driver solve.\n\n");
    md.push_str(&format!("| LC | driver h_c (c/r) | box h (c/r) | box cells | box s | {} | global {} |\n|---|---|---|---|---|{}{}\n", readers.join(" | "), readers.join(" | global "), "---|".repeat(readers.len()), "---|".repeat(readers.len())));
    let mut imgs = String::new();
    for (lc, load) in case.loads.clone() {
        let rf = shaftcase::reference(case, load, 3);
        let bcs = shaftcase::bcs_for(&case.part, sh.len, load);
        for &hc in hcs {
            let refine = 4usize;
            let grid = VoxelGrid::voxelize(&case.part.mesh, hc);
            let sv = shaftcase::solve(&case.part, grid, 0.0, &bcs, nu);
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
                half_cells: 8,
                refine,
                cell_cap: 12_000_000,
            };
            let t0 = Instant::now();
            let (plan, run, _) = submodel::refine(&req).expect("refine");
            let box_s = t0.elapsed().as_secs_f64();
            let mut ff = Fields::new(&run.grid, &run.u, &run.eps, E0, nu);
            ff.set_free(&case.part, &bcs);
            let mut fc = Fields::new(&sv.grid, &sv.u, &sv.grid.scale, E0, nu);
            fc.set_free(&case.part, &bcs);
            let ftris: Vec<[f32; 9]> = (0..work.mesh.tris.len()).filter(|&i| work.face[i] == case.fillet_face).map(|i| work.mesh.tris[i]).collect();
            let keep = scored_tris(&run.grid, &ftris, plan.lo, plan.hi, plan.open, 2.0 * hc, None);
            let inbox = |t: &[f32; 9]| (0..3).all(|d| {
                let c = centroid(t)[d];
                c >= plan.lo[d] && c <= plan.hi[d]
            });
            let feature: Vec<usize> = (0..work.mesh.tris.len())
                .filter(|&i| work.face[i] == case.fillet_face)
                .enumerate()
                .filter(|&(k, i)| keep[k] && inbox(&work.mesh.tris[i]))
                .map(|(_, i)| i)
                .collect();
            // Comparison image of the box field at the print-resolution
            // driver (the first h_c): reference + every panel reader.
            if hc == hcs[0] {
                ff.a1u = crate::a1u::A1uParams::default();
                let file = format!("S1box_{}_{}_hc{hc}.png", case.id, lc);
                crate::shaftcase::image(
                    case,
                    &ff,
                    &work,
                    &feature,
                    &opts,
                    &prof,
                    &rf,
                    phi,
                    plan.h,
                    &crate::out_dir().join("stressbench-img").join(&file),
                    &format!("{} {lc}: SECTION-27 BOX (DRIVER H={hc}, BOX H={})", case.id, plan.h),
                    Some((plan.lo, plan.hi)),
                );
                imgs.push_str(&format!("
![{} {lc} box](stressbench-img/{file})
", case.id));
            }
            let mut boxed = Vec::new();
            let mut glob = Vec::new();
            for m in readers {
                // "A1u" here is the locked configuration, "A1u+tavg" the final
                // default (gated tangential average).
                let name = if m == "A1u+tavg" { "A1u" } else { m };
                let prm = if m == "A1u" { crate::a1u::A1uParams::locked() } else { crate::a1u::A1uParams::default() };
                ff.a1u = prm;
                fc.a1u = prm;
                let vb = pct(peak(&read(name, &ff, &work, &feature, &opts)), rf.s1);
                let vg = pct(peak(&read(name, &fc, &work, &feature, &opts)), rf.s1);
                rows.i(&format!("S1box.{}.{lc}.hc{hc}.{m}.box_pct", case.id), vb);
                rows.i(&format!("S1box.{}.{lc}.hc{hc}.{m}.global_pct", case.id), vg);
                boxed.push(format!("{vb:+.1}"));
                glob.push(format!("{vg:+.1}"));
            }
            rows.i(&format!("S1box.{}.{lc}.hc{hc}.box_s", case.id), box_s);
            rows.i(&format!("S1box.{}.{lc}.hc{hc}.box_cells", case.id), plan.cells as f64);
            md.push_str(&format!(
                "| {lc} | {hc} ({:.0}) | {} ({:.0}) | {} | {box_s:.1} | {} | {} |\n",
                sh.rf / hc,
                plan.h,
                sh.rf / plan.h,
                plan.cells,
                boxed.join(" | "),
                glob.join(" | ")
            ));
            println!("  box {} {lc} hc={hc}: {} tris scored, box {} cells in {box_s:.1} s", case.id, feature.len(), plan.cells);
        }
    }
    md.push_str(&imgs);
}

/// **A1u cost**: wall time of one A1u read of the T7 fillet (all fillet
/// vertices, context build included) on the global field at 4 and 8 c/r and
/// on the 8 c/r §27 box, with the evaluator thread count from
/// `STRESSBENCH_THREADS` (1 = the single-threaded wasm worker's budget).
pub fn a1u_cost(rows: &mut Rows, md: &mut String) {
    let Some(case) = crate::e0::t7_real(0.3) else { return };
    let nu = 0.3;
    let work = working_mesh(&case.part);
    let opts = ShellOpts::new(E0, nu, None);
    let feature: Vec<usize> = (0..work.mesh.tris.len()).filter(|&i| work.face[i] == case.fillet_face).collect();
    let load = case.loads[1].1;
    let bcs = shaftcase::bcs_for(&case.part, 60.0, load);
    let nt = crate::a1::threads();
    md.push_str(&format!("\n### A1u cost (T7 fillet, {} triangles, {nt} evaluator thread(s))\n\n| field | cells | A1u read s | shellS read s | A1u corners |\n|---|---|---|---|---|\n", feature.len()));
    for &h in &[0.25f64, 0.125] {
        let grid = VoxelGrid::voxelize(&case.part.mesh, h);
        let sv = shaftcase::solve(&case.part, grid, 0.0, &bcs, nu);
        let mut f = Fields::new(&sv.grid, &sv.u, &sv.grid.scale, E0, nu);
        f.set_free(&case.part, &bcs);
        let t0 = Instant::now();
        let a = read("A1u", &f, &work, &feature, &opts);
        let ta = t0.elapsed().as_secs_f64();
        let t1 = Instant::now();
        let _ = read("shellS", &f, &work, &feature, &opts);
        let ts = t1.elapsed().as_secs_f64();
        md.push_str(&format!("| global h={h} | {} | {ta:.2} | {ts:.2} | {} |\n", sv.grid.solid_count(), a.len()));
        rows.i(&format!("S1cost.t{nt}.global_h{h}.A1u_s"), ta);
    }
    md.push_str("\n(The box read is the same per-vertex work on fewer triangles: the fillet triangles inside the box.)\n");
}

/// Debug: the top A1u vertices on the T2 bore at two rungs (value, position,
/// angle from the load axis), to see what sets the reported maximum.
pub fn t2_debug() {
    use crate::platecase::classify;
    use filasim_core::attach::{assemble, BcKind, BcSpec};
    let Some(part) = crate::geom::load_krsh("target/stressbench-geom/kirsch-q.bin") else { return };
    let p = crate::plate3d::t2();
    // The plate runs (and their 3-D references) use ν = 0.35.
    let nu = 0.35;
    let faces = classify(&part, &p);
    let work = working_mesh(&part);
    let feature: Vec<usize> = (0..work.mesh.tris.len()).filter(|&i| work.face[i] == faces.bore).collect();
    let opts = ShellOpts::new(E0, nu, None);
    for &h in &[0.5f64, 0.25] {
        let grid = VoxelGrid::voxelize(&part.mesh, h);
        let bcs = vec![
            BcSpec { kind: BcKind::Frictionless, tris: faces.symy.clone() },
            BcSpec { kind: BcKind::Frictionless, tris: faces.symx.clone() },
            BcSpec { kind: BcKind::Frictionless, tris: faces.zlo.clone() },
            BcSpec { kind: BcKind::Pressure(-p.sigma), tris: faces.load.clone() },
        ];
        let s = SolveSettings { e0: E0, nu, tol: 1e-8, max_iter: 4000, ..Default::default() };
        let (pg, levels) = filasim_core::pad_for_levels(&grid, s.max_levels);
        let asm = assemble(&part.mesh, &pg, &bcs, None, &s).expect("assemble");
        let sol = filasim_core::solve_nodes(&pg, levels, &asm.problem, &s).expect("solve");
        let mut f = Fields::new(&pg, &sol.u, &pg.scale, E0, nu);
        f.set_free(&part, &bcs);
        let pmax = read("painted", &f, &work, &feature, &opts).iter().map(|x| x.v).fold(f64::MIN, f64::max);
        println!("h={h}: {} cells, {} iters, u-hash {}, painted max {pmax:.4}, {} feature tris", pg.cell_count(), sol.iterations, crate::metrics::hash_f32(&sol.u) % 1_000_000_007, feature.len());
        for m in crate::readers::METHODS {
            let sm = read(m, &f, &work, &feature, &opts);
            let mx = sm.iter().map(|x| x.v).filter(|v| v.is_finite()).fold(f64::MIN, f64::max);
            println!("   {m}: max {mx:.4} over {}", sm.len());
        }
        let mut smp = read("A1u", &f, &work, &feature, &opts);
        smp.retain(|x| x.v.is_finite());
        smp.sort_by(|a, b| b.v.partial_cmp(&a.v).unwrap());
        println!("h={h}: top A1u vertices (value, x, y, z, angle from +x deg)");
        for x in smp.iter().take(8) {
            println!("  {:.4}  {:.3} {:.3} {:.3}  {:.1}", x.v, x.p[0], x.p[1], x.p[2], x.p[1].atan2(x.p[0]).to_degrees());
        }
    }
}

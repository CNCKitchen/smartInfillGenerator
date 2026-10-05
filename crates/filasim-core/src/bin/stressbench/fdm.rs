// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 Stefan Hermann (CNC Kitchen) <stefan@cnckitchen.com>

//! The FDM arm: T9 — a two-material plate with a hole (a stiff WALL ring
//! around the bore and a stiff TOP SKIN, infill at 0.3 E elsewhere) against a
//! conforming body-fitted reference; and the CNCKTestHook sample model,
//! solid and as printed, where no external reference exists and the bench
//! grades ladder self-consistency, surface mottling and the `surface_band`
//! quality calibration (metrics 12 and 14).
//!
//! T9 uses ONE geometric material rule in both models (wall = r < a + w or
//! z > tz − w; the outer edges carry no wall so the reference mesh can conform
//! everywhere): the voxel side mixes it per cell from a 27-point supersample,
//! exactly as a composite skin cell does in production (`build_eps`).

use crate::fem2d::{arc, graded_line, line, BlockMesher, Mesh2};
use crate::fem3d::{self, ElemSpec, Kind, Quad};
use crate::geom::centroid;
use crate::metrics::{self, pct};
use crate::plate3d::{bore_hoop, solve_mesh, Plate};
use crate::readers::{read, working_mesh, Fields};
use crate::shaftcase::{stat, E0};
use crate::tsv::Rows;
use filasim_core::attach::{assemble, BcKind, BcSpec};
use filasim_core::surfshell::ShellOpts;
use filasim_core::{pad_for_levels, SolveSettings, VoxelGrid};
use std::f64::consts::PI;

const E_INF: f64 = 0.3;

/// O-grid of the quarter plate with an inner RING block layer a … a + w.
fn mesh2d_ring(p: &Plate, w: f64, level: u32) -> (Mesh2, usize) {
    let Plate { lx, wy, a, .. } = *p;
    let tc = wy.atan2(-lx);
    let na = 4usize;
    let na_a = ((tc - 0.5 * PI) / (0.5 * PI) * 2.0 * na as f64).round().max(1.0) as usize;
    let na_b = (2 * na).saturating_sub(na_a).max(1);
    let (nring, nr) = (2usize, 6usize);
    let b = a + w;
    let mut m = BlockMesher::new();
    let pt = |r: f64, t: f64| [r * t.cos(), r * t.sin()];
    let (p0, pd, p1) = (pt(a, 0.5 * PI), pt(a, tc), pt(a, PI));
    let (w0, wd, w1) = (pt(b, 0.5 * PI), pt(b, tc), pt(b, PI));
    let (q0, qc, q1) = ([0.0, wy], [-lx, wy], [-lx, 0.0]);
    let v: Vec<usize> = [p0, pd, p1, w0, wd, w1, q0, qc, q1].iter().map(|&x| m.vert(x)).collect();
    let arc_h = b * 0.5 * PI / (2 * na) as f64;
    let rad = |len: f64| crate::axiref::ratio_for_last(len, nr, arc_h).recip();
    let e_ia = m.edge(v[0], v[1], na_a, "bore", arc([0.0, 0.0], a, 0.5 * PI, tc));
    let e_ib = m.edge(v[1], v[2], na_b, "bore", arc([0.0, 0.0], a, tc, PI));
    let e_wa = m.edge(v[3], v[4], na_a, "int", arc([0.0, 0.0], b, 0.5 * PI, tc));
    let e_wb = m.edge(v[4], v[5], na_b, "int", arc([0.0, 0.0], b, tc, PI));
    let e_r0 = m.edge(v[0], v[3], nring, "symx", line(p0, w0));
    let e_rd = m.edge(v[1], v[4], nring, "int", line(pd, wd));
    let e_r1 = m.edge(v[2], v[5], nring, "symy", line(p1, w1));
    let e_s0 = m.edge(v[3], v[6], nr, "symx", graded_line(w0, q0, rad(wy - b)));
    let ld = ((qc[0] - wd[0]).powi(2) + (qc[1] - wd[1]).powi(2)).sqrt();
    let e_sd = m.edge(v[4], v[7], nr, "int", graded_line(wd, qc, rad(ld)));
    let e_s1 = m.edge(v[5], v[8], nr, "symy", graded_line(w1, q1, rad(lx - b)));
    let e_top = m.edge(v[6], v[7], na_a, "free", line(q0, qc));
    let e_load = m.edge(v[7], v[8], na_b, "load", line(qc, q1));
    let f = |e: usize| (e, false);
    // Ring blocks FIRST (so their elements are the first ones built).
    m.block(f(e_ia), f(e_rd), f(e_wa), f(e_r0));
    m.block(f(e_ib), f(e_r1), f(e_wb), f(e_rd));
    m.block(f(e_wa), f(e_sd), f(e_top), f(e_s0));
    m.block(f(e_wb), f(e_s1), f(e_load), f(e_sd));
    let ring_elems = ((na_a + na_b) * nring) << (2 * level);
    (m.build(level), ring_elems)
}

/// z nodes with a node layer exactly at tz − w.
fn zlayers_skin(tz: f64, w: f64, level: u32) -> Vec<f64> {
    let (n1, n2) = (3usize << level, 2usize << level);
    let mut z = Vec::new();
    for k in 0..2 * n1 {
        z.push((tz - w) * k as f64 / (2 * n1) as f64);
    }
    for k in 0..=2 * n2 {
        z.push(tz - w + w * k as f64 / (2 * n2) as f64);
    }
    z
}

pub fn t9(rows: &mut Rows, md: &mut String, img_dir: &std::path::Path, nu: f64) {
    let p = Plate { lx: 60.0, wy: 30.0, a: 3.0, tz: 2.0, sigma: 1.0 };
    let w = 0.8;
    // ---- reference ladder.
    let inside = |_: [f64; 3]| true;
    let spec = ElemSpec { gauss_n: 3, sub_m: 1, alpha: 1.0, inside: &inside };
    let mut peaks = Vec::new();
    let mut last = None;
    md.push_str(&format!(
        "\n### T9 two-material FDM plate (60×30 quarter, a = 3, t = {}, wall/skin w = {w} at E, infill {E_INF} E; nu = {nu})\n\nConforming body-fitted HEX27 reference (wall ring and skin layer meshed exactly):\n\n| level | elems | iters | σθθ peak on bore (wall) | σθθ at the wall/infill interface r = a + w |\n|---|---|---|---|---|\n",
        2.0 * p.tz
    ));
    for level in 0..=2u32 {
        let (m2, ring_n) = mesh2d_ring(&p, w, level);
        let zs = zlayers_skin(p.tz, w, level);
        let mut m = fem3d::extrude(Kind::Hex27, &m2, &zs);
        // Material per element: ring block elements (first ring_n 2-D quads,
        // times every layer) or skin layers → E; else 0.3 E.
        let nl = (zs.len() - 1) / 2;
        for el in 0..m.elems.len() {
            let e2 = el / nl;
            let zc = m.elems[el].iter().map(|&n| m.nodes[n as usize][2]).sum::<f64>() / m.elems[el].len() as f64;
            let wall = e2 < ring_n || zc > p.tz - w;
            m.quad[el] = Quad::Full(if wall { 1.0 } else { E_INF });
        }
        let ne = m.elems.len();
        let sol = solve_mesh(m, &p, E0, nu, &spec, false);
        let mut best = f64::MIN;
        for k in 0..=32 {
            let z = p.tz * k as f64 / 32.0;
            best = best.max(bore_hoop(&sol, &p, 0.5 * PI, z, E0, nu, None));
        }
        // Interface value at (0, a + w − ε, 0) inside the wall.
        let pi = [-1e-9, p.a + w - 1e-6, 1e-9];
        let mut vint = f64::NAN;
        for el in 0..sol.mesh.elems.len() {
            if let Some(xi) = fem3d::locate(&sol.mesh, el, pi) {
                vint = fem3d::stress_at(&sol.mesh, &sol.u, el, xi, E0, nu).0[0];
                break;
            }
        }
        md.push_str(&format!("| {level} | {ne} | {} | {best:.5} | {vint:.5} |\n", sol.iters));
        println!("  T9 ref level {level}: peak {best:.5}, interface {vint:.5}, {} iters", sol.iters);
        peaks.push(best);
        last = Some(sol);
    }
    let r = metrics::ladder_tail(&peaks, 2.0).unwrap();
    let rref = r.best();
    md.push_str(&format!("\nreference peak: {}\n\n", metrics::fmt_rich(&r)));
    rows.i("ref.T9.peak", rref);
    rows.i("ref.T9.gci_pct", 100.0 * r.uncertainty());

    // ---- voxel ladder (quarter plate, geometric wall rule mixed per cell).
    let part = crate::platecase::quarter_plate(&p, 120, 0.1);
    let faces = crate::platecase::classify(&part, &p);
    let work = working_mesh(&part);
    let feature: Vec<usize> = (0..work.mesh.tris.len()).filter(|&i| work.face[i] == faces.bore).collect();
    let opts = ShellOpts::new(E0, nu, None);
    let is_wall = |q: [f64; 3]| (q[0] * q[0] + q[1] * q[1]).sqrt() < p.a + w || q[2] > p.tz - w;
    md.push_str("| h (wall cells) | method | max | err % | p99.9 % |\n|---|---|---|---|---|\n");
    for &h in &[0.4f64, 0.2, 0.1] {
        let grid = crate::geom::voxelize_aligned(&part.mesh, h, [-p.lx, 0.0, 0.0]);
        let (pg, levels) = pad_for_levels(&grid, 5);
        // eps = occupancy × (f_wall + (1 − f_wall)·0.3), f_wall from 27 points.
        let mut eps = pg.scale.clone();
        for ci in 0..eps.len() {
            if pg.scale[ci] <= 0.0 {
                continue;
            }
            let (cx, cy, cz) = (ci % pg.nx, (ci / pg.nx) % pg.ny, ci / (pg.nx * pg.ny));
            let mut nw = 0;
            for a in 0..3 {
                for b in 0..3 {
                    for c in 0..3 {
                        let q = [
                            pg.origin[0] + (cx as f64 + (2 * a + 1) as f64 / 6.0) * pg.h,
                            pg.origin[1] + (cy as f64 + (2 * b + 1) as f64 / 6.0) * pg.h,
                            pg.origin[2] + (cz as f64 + (2 * c + 1) as f64 / 6.0) * pg.h,
                        ];
                        if is_wall(q) {
                            nw += 1;
                        }
                    }
                }
            }
            let fw = nw as f32 / 27.0;
            eps[ci] = pg.scale[ci] * (fw + (1.0 - fw) * E_INF as f32);
        }
        let s = SolveSettings { e0: E0, nu, tol: 1e-8, max_iter: 4000, ..Default::default() };
        let bcs = vec![
            BcSpec { kind: BcKind::Frictionless, tris: faces.symy.clone() },
            BcSpec { kind: BcKind::Frictionless, tris: faces.symx.clone() },
            BcSpec { kind: BcKind::Frictionless, tris: faces.zlo.clone() },
            BcSpec { kind: BcKind::Pressure(-p.sigma), tris: faces.load.clone() },
        ];
        let asm = assemble(&part.mesh, &pg, &bcs, None, &s).expect("assemble");
        let (sol, _) = filasim_core::simp::solve_with_eps(&pg, levels, &asm.problem, &s, eps.clone()).expect("solve");
        let mut f = Fields::new(&pg, &sol.u, &eps, E0, nu);
        f.set_free(&part, &bcs);
        for m in crate::readers::METHODS {
            let st = stat(&read(m, &f, &work, &feature, &opts));
            md.push_str(&format!("| {h} ({:.0}) | {m} | {:.4} | {:+.2} | {:+.2} |\n", w / h, st.max, pct(st.max, rref), pct(st.p999, rref)));
            rows.i(&format!("T9.h{h}.{m}.peak_err_pct"), pct(st.max, rref));
        }
        if let Some(rsol) = &last {
            let file = format!("T9_h{h}.png");
            crate::platecase::image(&f, &work, &feature, &opts, &p, rsol, rref, nu, &img_dir.join(&file), &format!("T9 TWO-MATERIAL PLATE H={h} ({:.0} WALL CELLS): S1 ON THE UNROLLED BORE", w / h));
            md.push_str(&format!("
![T9 h={h}](stressbench-img/{file})

| h (wall cells) | method | max | err % | p99.9 % |
|---|---|---|---|---|
"));
        }
        println!("  T9 h={h} done");
    }
    let _ = centroid;
}

/// CNCKTestHook (sample model, DESIGN §25): canned loads (elastic 100 N/mm³
/// on entity 1787, 250 N −Y on entity 1826), solid and as printed (0.9 mm
/// walls, 15 % infill, Gibson–Ashby 1.5), h ladder. No external reference:
/// ladder self-consistency of the hot-spot peak, painted-field mottling
/// (deviation from the 1.5 mm local mean) and the `surface_band` buckets.
pub fn hook(rows: &mut Rows, md: &mut String, nu: f64) {
    let Some(part) = crate::geom::load_krsh("target/stressbench-geom/hook.bin") else {
        eprintln!("hook.bin missing (scripts/stressbench/tess-variants.mjs CNCKTestHook.step target/stressbench-geom hook=auto)");
        return;
    };
    let ids: Vec<u32> = std::fs::read_to_string(std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../target/stressbench-geom/hook.faces"))
        .unwrap_or_default()
        .lines()
        .filter_map(|l| l.trim().parse().ok())
        .collect();
    let dense = |ent: u32| ids.iter().position(|&x| x == ent).map(|d| d as u32);
    let (Some(fe), Some(ff)) = (dense(1787), dense(1826)) else {
        eprintln!("hook face entities 1787/1826 not found");
        return;
    };
    let tris_of = |f: u32| -> Vec<u32> { (0..part.face.len() as u32).filter(|&i| part.face[i as usize] == f).collect() };
    let bcs = vec![
        BcSpec { kind: BcKind::Elastic(100.0), tris: tris_of(fe) },
        BcSpec { kind: BcKind::Force([0.0, -250.0, 0.0]), tris: tris_of(ff) },
    ];
    let work = working_mesh(&part);
    let opts = ShellOpts::new(E0, nu, None);
    md.push_str(&format!("\n### CNCKTestHook (sample model; canned loads; nu = {nu}) — self-consistency, mottling, band calibration\n\n"));
    md.push_str("| mode | h | hot-spot face | painted peak | shellS peak | cells peak | mottling RMS % (1.5 mm) | band | quality | recovered peak | raw bound |\n|---|---|---|---|---|---|---|---|---|---|---|\n");
    for printed in [false, true] {
        let mut hot_face: Option<u32> = None;
        for &h in &[0.6f64, 0.3, 0.15] {
            let grid = VoxelGrid::voxelize(&part.mesh, h);
            let (pg, levels) = pad_for_levels(&grid, 5);
            let eps = if printed {
                let split = filasim_core::simp::classify_cells(&pg, 0.9, 0.9, 0.9, false);
                let x = vec![0.15f64; split.design.len()];
                filasim_core::simp::build_eps(&pg, &split.skin, &split.design, &split.skin_frac, &x, 1.5, 1.0)
            } else {
                pg.scale.clone()
            };
            let s = SolveSettings { e0: E0, nu, tol: 1e-8, max_iter: 4000, ..Default::default() };
            let asm = assemble(&part.mesh, &pg, &bcs, None, &s).expect("assemble");
            let (sol, _) = filasim_core::simp::solve_with_eps(&pg, levels, &asm.problem, &s, eps.clone()).expect("solve");
            let mut f = Fields::new(&pg, &sol.u, &eps, E0, nu);
            f.set_free(&part, &bcs);
            // Hot-spot face: the CAD face holding the painted max (BC faces
            // excluded), fixed at the coarsest rung and reused down the ladder.
            if hot_face.is_none() {
                let mut best = (f64::MIN, 0u32);
                for (i, t) in work.mesh.tris.iter().enumerate() {
                    let fc = work.face[i];
                    if fc == fe || fc == ff {
                        continue;
                    }
                    for k in 0..3 {
                        let v = f.painted_at([t[3 * k] as f64, t[3 * k + 1] as f64, t[3 * k + 2] as f64]);
                        if v > best.0 {
                            best = (v, fc);
                        }
                    }
                }
                hot_face = Some(best.1);
            }
            let hf = hot_face.unwrap();
            let feature: Vec<usize> = (0..work.mesh.tris.len()).filter(|&i| work.face[i] == hf).collect();
            let pst = stat(&read("painted", &f, &work, &feature, &opts));
            let sst = stat(&read("shellS", &f, &work, &feature, &opts));
            let cst = stat(&read("cells", &f, &work, &feature, &opts));
            // Mottling: painted vertex values on the hot face vs their 1.5 mm
            // local mean (deterministic O(n²) over the face's vertices).
            let pts: Vec<([f64; 3], f64)> = read("painted", &f, &work, &feature, &opts).iter().map(|s| (s.p, s.v)).collect();
            let mut dev = Vec::new();
            for (pp, v) in &pts {
                let (mut sum, mut n) = (0.0, 0usize);
                for (q, w2) in &pts {
                    if (pp[0] - q[0]).powi(2) + (pp[1] - q[1]).powi(2) + (pp[2] - q[2]).powi(2) <= 1.5 * 1.5 {
                        sum += w2;
                        n += 1;
                    }
                }
                let mean = sum / n as f64;
                if mean.abs() > 1e-9 && (pp[0] - pst.at[0]).powi(2) + (pp[1] - pst.at[1]).powi(2) + (pp[2] - pst.at[2]).powi(2) < 25.0 {
                    dev.push(100.0 * (v - mean) / mean);
                }
            }
            let mot = metrics::rms(&dev);
            // surface_band on raw vs F3-recovered cell σ₁.
            let band = filasim_core::stress::surface_band(&pg, &f.s1_cells, &f.s1_cells_f3);
            let (bb, q, rp, rb) = match &band {
                Some(b) => (b.band, b.quality.as_str().to_string(), b.peak, b.bound),
                None => (f64::NAN, "-".into(), f64::NAN, f64::NAN),
            };
            let mode = if printed { "as printed" } else { "solid" };
            md.push_str(&format!(
                "| {mode} | {h} | {hf} | {:.2} | {:.2} | {:.2} | {mot:.1} | {:.3} | {q} | {:.2} | {:.2} |\n",
                pst.max, sst.max, cst.max, bb, rp, rb
            ));
            let k = format!("hook.{}.h{h}", if printed { "printed" } else { "solid" });
            rows.i(&format!("{k}.painted_peak"), pst.max);
            rows.i(&format!("{k}.shellS_peak"), sst.max);
            rows.i(&format!("{k}.cells_peak"), cst.max);
            rows.i(&format!("{k}.mottling_rms_pct"), mot);
            rows.i(&format!("{k}.band"), bb);
            println!("  hook {mode} h={h}: painted {:.2}, shellS {:.2}, cells {:.2}, mottling {mot:.1} %, band {bb:.3} {q}", pst.max, sst.max, cst.max);
        }
    }
    let _ = centroid;
}

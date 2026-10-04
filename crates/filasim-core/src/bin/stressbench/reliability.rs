// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 Stefan Hermann (CNC Kitchen) <stefan@cnckitchen.com>

//! Robustness arm (metrics 1, 2, 3, 4 on a corpus): every model of a KRSH
//! directory is voxelized at the Normal preset (~300 k active cells via the
//! production `pick_voxel_size`), loaded with the canonical solvebench case
//! (fix the lowest 6 % of boundary nodes in z, push the top 6 % down) and
//! solved at the app default tolerance; the §27.6 shell is then read on every
//! triangle to measure how much of the surface it can read. Each model gets a
//! success class — ok / invalid (empty grid, volume mismatch) / solve-diverged
//! / timeout — and the phase timings are reported as median / p90 / p99 / max
//! and fraction under 2 / 10 / 60 s, on the full set and the all-ok subset
//! (fTetWild protocol). The status quo is "100 % ok by construction" except
//! where the solver or the mesh say otherwise — this measures that claim.

use crate::geom;
use crate::metrics::percentile;
use crate::tsv::Rows;
use filasim_core::solve::{active_nodes, boundary_nodes};
use filasim_core::surfshell::{shell_stress, ShellOpts};
use filasim_core::{pad_for_levels, NodeProblem, SolveSettings, VoxelGrid};
use std::time::Instant;

#[cfg(windows)]
pub fn mem_now() -> (usize, usize) {
    #[repr(C)]
    struct Pmc {
        cb: u32,
        pfc: u32,
        peak_ws: usize,
        ws: usize,
        a: usize,
        b: usize,
        c: usize,
        d: usize,
        pagefile: usize,
        peak_pagefile: usize,
    }
    #[link(name = "psapi")]
    extern "system" {
        fn GetProcessMemoryInfo(h: isize, c: *mut Pmc, cb: u32) -> i32;
    }
    #[link(name = "kernel32")]
    extern "system" {
        fn GetCurrentProcess() -> isize;
    }
    let mut c = Pmc { cb: std::mem::size_of::<Pmc>() as u32, pfc: 0, peak_ws: 0, ws: 0, a: 0, b: 0, c: 0, d: 0, pagefile: 0, peak_pagefile: 0 };
    // SAFETY: plain FFI call with a correctly sized, initialized struct.
    let ok = unsafe { GetProcessMemoryInfo(GetCurrentProcess(), &mut c, c.cb) };
    if ok == 0 {
        return (0, 0);
    }
    (c.pagefile, c.peak_pagefile)
}

#[cfg(not(windows))]
pub fn mem_now() -> (usize, usize) {
    let s = std::fs::read_to_string("/proc/self/status").unwrap_or_default();
    let kb = |key: &str| -> usize {
        s.lines().find(|l| l.starts_with(key)).and_then(|l| l.split_whitespace().nth(1)).and_then(|v| v.parse::<usize>().ok()).unwrap_or(0) * 1024
    };
    (kb("VmData:"), kb("VmPeak:"))
}

/// The solvebench canonical load case on a padded grid.
pub fn canonical_problem(grid: &VoxelGrid) -> Option<NodeProblem> {
    let (mx, my, mz) = (grid.nx + 1, grid.ny + 1, grid.nz + 1);
    let active = active_nodes(grid);
    let bnd = boundary_nodes(grid);
    let (mut zlo, mut zhi) = (usize::MAX, 0usize);
    for n in 0..mx * my * mz {
        if active[n] {
            let z = n / (mx * my);
            zlo = zlo.min(z);
            zhi = zhi.max(z);
        }
    }
    if zlo == usize::MAX {
        return None;
    }
    let span = (zhi - zlo).max(1);
    let band = ((span as f64 * 0.06).ceil() as usize).max(1);
    let (mut fixed, mut load) = (Vec::new(), Vec::new());
    for &n in &bnd {
        let z = n as usize / (mx * my);
        if z <= zlo + band {
            fixed.push(n);
        } else if z + band >= zhi {
            load.push(n);
        }
    }
    if fixed.is_empty() || load.is_empty() {
        return None;
    }
    let f = -50.0 / load.len() as f64;
    Some(NodeProblem { fixed, springs: vec![], forces: load.into_iter().map(|n| (n, [0.0, 0.0, f])).collect(), rigid: vec![], prescribed: vec![] })
}

pub fn run(rows: &mut Rows, md: &mut String, dir: &str, target_cells: f64) {
    let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../..").join(dir);
    let mut names: Vec<String> = std::fs::read_dir(&root)
        .map(|rd| rd.filter_map(|e| e.ok()).map(|e| e.file_name().to_string_lossy().to_string()).filter(|n| n.ends_with(".bin")).collect())
        .unwrap_or_default();
    names.sort();
    let manifest = std::fs::read_to_string(root.join("manifest.tsv")).unwrap_or_default();
    let tess_ms = |name: &str| -> f64 {
        manifest.lines().find(|l| l.starts_with(name)).and_then(|l| l.split('\t').nth(6)).and_then(|v| v.parse().ok()).unwrap_or(f64::NAN)
    };
    let mut recs: Vec<(String, &'static str, f64, f64, f64, f64, usize, f64, f64)> = Vec::new(); // name, class, tess s, vox s, solve s, mem MB, iters, shell coverage, active cells
    for n in &names {
        let stem = n.trim_end_matches(".bin");
        let Some(part) = geom::load_krsh(root.join(n).to_str().unwrap()) else { continue };
        let vol = geom::signed_volume(&part.mesh).abs();
        let Some((lo, hi)) = part.mesh.bounds() else { continue };
        let bbox = (hi[0] - lo[0]) * (hi[1] - lo[1]) * (hi[2] - lo[2]);
        let h = filasim_core::voxel::pick_voxel_size(vol, bbox, target_cells, 0.0);
        let m0 = mem_now().0;
        let t0 = Instant::now();
        let grid = VoxelGrid::voxelize(&part.mesh, h);
        let tv = t0.elapsed().as_secs_f64();
        let solid = grid.solid_count();
        let vvox = grid.solid_volume();
        let class_vol = solid == 0 || (vvox - vol).abs() / vol.max(1e-12) > 0.10;
        if class_vol {
            recs.push((stem.into(), "invalid", tess_ms(stem) / 1e3, tv, f64::NAN, f64::NAN, 0, f64::NAN, solid as f64));
            continue;
        }
        // App default tolerance; a 600-iteration budget (the theory manual's
        // documented cap) — a part that has not converged by then is classed
        // solve-diverged either way, and the full 2000 only burns hours on
        // unsupported multi-body models.
        let s = SolveSettings { max_iter: 600, ..SolveSettings::default() };
        let (pg, levels) = pad_for_levels(&grid, s.max_levels);
        let Some(np) = canonical_problem(&pg) else {
            recs.push((stem.into(), "invalid", tess_ms(stem) / 1e3, tv, f64::NAN, f64::NAN, 0, f64::NAN, solid as f64));
            continue;
        };
        let t1 = Instant::now();
        let sol = filasim_core::solve_nodes(&pg, levels, &np, &s);
        let ts = t1.elapsed().as_secs_f64();
        let mem = (mem_now().0.saturating_sub(m0)) as f64 / 1e6;
        let (class, iters, cov) = match sol {
            Err(_) => ("solve-diverged", 0, f64::NAN),
            Ok(sol) => {
                let act = active_nodes(&pg);
                let opts = ShellOpts::new(s.e0, s.nu, None);
                let sh = shell_stress(&pg, &sol.u, &act, &part.mesh.tris, &opts);
                let cov = sh.quality.tris_ok as f64 / part.mesh.tris.len().max(1) as f64;
                let c = if !sol.converged { "solve-diverged" } else if ts > 60.0 { "timeout" } else { "ok" };
                (c, sol.iterations, cov)
            }
        };
        println!("  {stem}: {class}, {solid} solid cells, vox {tv:.2} s, solve {ts:.2} s, {iters} iters, shell coverage {:.1} %", 100.0 * cov);
        recs.push((stem.into(), class, tess_ms(stem) / 1e3, tv, ts, mem, iters, cov, solid as f64));
    }
    // Classes.
    let total = recs.len();
    let count = |c: &str| recs.iter().filter(|r| r.1 == c).count();
    md.push_str(&format!(
        "\n### Robustness arm: {dir} ({total} models, target {target_cells:.0} active cells, canonical load, tol 1e-5)\n\n| class | count | % |\n|---|---|---|\n"
    ));
    for c in ["ok", "invalid", "solve-diverged", "timeout"] {
        md.push_str(&format!("| {c} | {} | {:.1} |\n", count(c), 100.0 * count(c) as f64 / total.max(1) as f64));
        rows.i(&format!("robust.{c}_pct"), 100.0 * count(c) as f64 / total.max(1) as f64);
    }
    let dist = |sel: &dyn Fn(&(String, &'static str, f64, f64, f64, f64, usize, f64, f64)) -> f64, okonly: bool| -> String {
        let v: Vec<f64> = recs.iter().filter(|r| !okonly || r.1 == "ok").map(sel).filter(|x| x.is_finite()).collect();
        let frac = |t: f64| 100.0 * v.iter().filter(|&&x| x < t).count() as f64 / v.len().max(1) as f64;
        format!(
            "{:.2} | {:.2} | {:.2} | {:.2} | {:.0} / {:.0} / {:.0} %",
            percentile(&v, 0.5),
            percentile(&v, 0.9),
            percentile(&v, 0.99),
            v.iter().cloned().fold(f64::NAN, f64::max),
            frac(2.0),
            frac(10.0),
            frac(60.0)
        )
    };
    md.push_str("\n| phase (s) | set | median | p90 | p99 | max | < 2 / 10 / 60 s |\n|---|---|---|---|---|---|---|\n");
    for (name, okonly) in [("all", false), ("all-ok", true)] {
        md.push_str(&format!("| tessellate (meshStep, node) | {name} | {} |\n", dist(&|r| r.2, okonly)));
        md.push_str(&format!("| voxelize | {name} | {} |\n", dist(&|r| r.3, okonly)));
        md.push_str(&format!("| solve | {name} | {} |\n", dist(&|r| r.4, okonly)));
    }
    let okr: Vec<_> = recs.iter().filter(|r| r.1 == "ok").collect();
    let it: Vec<f64> = okr.iter().map(|r| r.6 as f64).collect();
    let mem: Vec<f64> = okr.iter().map(|r| r.5).collect();
    let cov: Vec<f64> = okr.iter().map(|r| 100.0 * r.7).collect();
    md.push_str(&format!(
        "\nok subset: MGCG iterations median {:.0} / p90 {:.0} / max {:.0}; solve memory (private bytes delta) median {:.0} MB / p90 {:.0} / max {:.0}; shell read coverage of all triangles median {:.1} % / p10 {:.1} % / min {:.1} %\n",
        percentile(&it, 0.5),
        percentile(&it, 0.9),
        it.iter().cloned().fold(f64::NAN, f64::max),
        percentile(&mem, 0.5),
        percentile(&mem, 0.9),
        mem.iter().cloned().fold(f64::NAN, f64::max),
        percentile(&cov, 0.5),
        percentile(&cov, 0.1),
        cov.iter().cloned().fold(f64::NAN, f64::min)
    ));
    rows.i("robust.iters_median", percentile(&it, 0.5));
    rows.i("robust.shell_coverage_median_pct", percentile(&cov, 0.5));
    rows.i("robust.shell_coverage_p10_pct", percentile(&cov, 0.1));
    md.push_str("\n<details><summary>per model</summary>\n\n| model | class | tess s | vox s | solve s | MB | iters | shell coverage % | solid cells |\n|---|---|---|---|---|---|---|---|---|\n");
    for r in &recs {
        md.push_str(&format!("| {} | {} | {:.2} | {:.2} | {:.2} | {:.0} | {} | {:.1} | {:.0} |\n", r.0, r.1, r.2, r.3, r.4, r.5, r.6, 100.0 * r.7, r.8));
    }
    md.push_str("\n</details>\n");
}

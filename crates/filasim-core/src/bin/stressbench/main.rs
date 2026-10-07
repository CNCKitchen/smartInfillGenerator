// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 Stefan Hermann (CNC Kitchen) <stefan@cnckitchen.com>

//! **stressbench** — local surface-stress accuracy benchmark (see
//! `reports/Local stress accuracy methods benchmark.md` and
//! `docs/stressbench-results.md`).
//!
//! ```bash
//! cargo run --release -p filasim-core --bin stressbench -- <command> [flags]
//! ```
//!
//! Commands:
//!   ref-validate        analytic checks of the axisymmetric reference solver
//!   ref-shaft           E0.1: extrapolated references for T7 / T8
//!   shaft [cases]       status-quo ladders on T7real / T7syn (and T8 once
//!                       generated): `--h 1,0.5,0.25,0.125 --lc LC1,LC2,LC3`
//!   hookansys           Stefan's Ansys hook study: `--h`, `--box`, `--place`, `--out`
//!
//! Flags common to all commands: `--save <tsv>` / `--check <tsv>` (regbench
//! contract: Q rows fail past `--tol`, I rows never fail).

mod a1;
mod a1u;
mod axiref;
mod cavity;
mod e0;
mod edges;
mod fem2d;
mod fdm;
mod fem3d;
mod geom;
mod groovecase;
mod hookcase;
mod le10;
mod metrics;
mod plate3d;
mod platecase;
mod readers;
mod reliability;
mod render;
mod s28;
mod s28stl;
mod s29;
mod shaftcase;
mod smooth;
mod stage1;
mod tsv;

use tsv::Rows;

fn arg_value(args: &[String], flag: &str) -> Option<String> {
    args.iter().position(|a| a == flag).and_then(|i| args.get(i + 1).cloned())
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let cmd = args.get(1).cloned().unwrap_or_default();
    let mut rows = Rows::new();
    match cmd.as_str() {
        "ref-validate" => {
            let worst = axiref::validate();
            rows.i("ref.validate.worst_rel", worst);
        }
        "ref-shaft" => {
            let max_level: u32 =
                arg_value(&args, "--levels").and_then(|v| v.parse().ok()).unwrap_or(3);
            refs_shaft(&mut rows, max_level);
        }
        "shaft" => cmd_shaft(&args, &mut rows),
        "a1shaft" => {
            use a1::A1Params as P;
            let hs: Vec<f64> = list_arg(&args, "--h", "0.5,0.25,0.125").iter().map(|s| s.parse().unwrap()).collect();
            let lcs = list_arg(&args, "--lc", "tension");
            let d = P::spec_initial();
            let cone = |deg: f64| deg.to_radians().cos();
            let v: Vec<(String, P)> = vec![
                ("beta 0".into(), P { beta: 0.0, ..d }),
                ("cone 30 c1 b1".into(), P { colloc_cos: cone(30.0), sigma_c: 1.0, beta: 1.0, ..d }),
            ];
            use a1u::A1uParams as U;
            let du = U::initial();
            let uv = a1u_round2();
            let mut md = String::new();
            for cid in positional(&args) {
                let Some(case) = shaft_case(&cid, 0.3) else { continue };
                for (lc, load) in case.loads.iter().filter(|(n, _)| lcs.iter().any(|x| x == n)) {
                    shaftcase::a1_variants(&case, lc, *load, &hs, &v, &uv, &mut md);
                }
            }
            print!("{md}");
            write_out(&format!("a1shaft_{}.md", positional(&args).join("_")), &md);
        }
        "a1sweep" => {
            use a1::A1Params as P;
            let d = P::spec_initial();
            let round = positional(&args).first().cloned().unwrap_or_else(|| "1".into());
            let g = P { sigma_c: 1.5, rank_quad: 0.5, ..d };
            let v2: Vec<(String, P)> = vec![
                ("default (round 1)".into(), d),
                ("sigma_c 1".into(), P { sigma_c: 1.0, ..d }),
                ("sigma_c 1.5".into(), P { sigma_c: 1.5, ..d }),
                ("sigma_c 2.5".into(), P { sigma_c: 2.5, ..d }),
                ("rank 0.5".into(), P { rank_quad: 0.5, ..d }),
                ("c1.5 k0.5".into(), g),
                ("c1.5 k0.5 beta 1".into(), P { beta: 1.0, ..g }),
                ("c1.5 k0.5 beta 100".into(), P { beta: 100.0, ..g }),
                ("c1.5 k0.5 depth 2".into(), P { clean_depth: 2, ..g }),
                ("c1.5 k0.5 reach 3".into(), P { reach: 3.0, ..g }),
                ("c1.5 k0.5 reach 3 w3".into(), P { reach: 3.0, sigma_w: 3.0, ..g }),
                ("c1 k0.5 b100 r3".into(), P { sigma_c: 1.0, beta: 100.0, reach: 3.0, ..g }),
            ];
            let v1: Vec<(String, P)> = vec![
                ("default QEC b10 d1 r2 w1.5".into(), d),
                ("QE (no compat)".into(), P { compat: false, ..d }),
                ("Q (no eq, no compat)".into(), P { equilibrium: false, compat: false, ..d }),
                ("LE linear".into(), P { quad: false, ..d }),
                ("L linear, no eq".into(), P { quad: false, equilibrium: false, ..d }),
                ("beta 0".into(), P { beta: 0.0, ..d }),
                ("beta 1".into(), P { beta: 1.0, ..d }),
                ("beta 100".into(), P { beta: 100.0, ..d }),
                ("beta 1000".into(), P { beta: 1000.0, ..d }),
                ("depth 0 (first layer in)".into(), P { clean_depth: 0, ..d }),
                ("depth 2".into(), P { clean_depth: 2, ..d }),
                ("reach 1.5".into(), P { reach: 1.5, ..d }),
                ("reach 3".into(), P { reach: 3.0, ..d }),
                ("sigma_w 1".into(), P { sigma_w: 1.0, ..d }),
                ("sigma_w 3".into(), P { sigma_w: 3.0, ..d }),
                ("no projection".into(), P { project: false, ..d }),
            ];
            let v = if round == "2" { v2 } else { v1 };
            let mut md = String::new();
            smooth::a1_sweep(&mut rows, &mut md, &v);
            write_out(&format!("a1_sweep{round}.md"), &md);
        }
        "e0" => cmd_e0(&args, &mut rows),
        "plate" => cmd_plate(&args, &mut rows),
        "cases" => cmd_cases(&args, &mut rows),
        "determinism" => cmd_determinism(&mut rows),
        "reliability" => {
            let dir = positional(&args).first().cloned().unwrap_or_else(|| "target/stressbench-geom/abc".into());
            let mut md = String::new();
            reliability::run(&mut rows, &mut md, &dir, 300_000.0);
            let path = out_dir().join("stressbench-out");
            let _ = std::fs::create_dir_all(&path);
            std::fs::write(path.join("reliability.md"), md).expect("write md");
        }
        "t1debug" => smooth::t1_debug(),
        "t2debug" => stage1::t2_debug(),
        "hookboxplace" => {
            let hs: Vec<f64> = arg_value(&args, "--h").map(|v| v.split(',').filter_map(|x| x.parse().ok()).collect()).unwrap_or_else(|| vec![0.5, 0.25]);
            let mut md = String::new();
            if args.iter().any(|a| a == "--edges") {
                // Stage 1.5: the crease-rule candidates on the hook.
                let glob = ["painted", "shellS", "A1u", "A1e", "A1es", "A1eq"];
                let boxr = ["cells", "painted", "shell", "shellS", "A1u", "A1e", "A1es", "A1eq"];
                hookcase::box_placement(&mut rows, &mut md, &hs, &glob, &boxr, "hookE.boxplace");
                write_out("s15_hook_boxplace.md", &md);
            } else {
                hookcase::box_placement(&mut rows, &mut md, &hs, &["painted", "shellS", "A1u"], &hookcase::BOX_READERS, "hookA.boxplace");
                write_out("hook_ansys_boxplace.md", &md);
            }
        }
        "t12" => {
            // Stage 1.5 held-out guard: bars in pure oblique bending, exact.
            let hs: Vec<f64> = arg_value(&args, "--h").map(|v| v.split(',').filter_map(|x| x.parse().ok()).collect()).unwrap_or_else(|| vec![0.5, 0.25]);
            let mut md = String::new();
            edges::t12(&mut rows, &mut md, &hs);
            write_out("s15_t12.md", &md);
        }
        "s15img" => {
            let mut md = String::new();
            hookcase::s15_images(&mut md);
            print!("{md}");
        }
        "s15shafts" => {
            let mut md = String::new();
            let cases: Vec<shaftcase::ShaftCase> = ["T7real", "T7syn", "T8r0.5", "T8r1", "T8r2"].iter().filter_map(|id| shaft_case(id, 0.3)).collect();
            edges::shafts_box(&mut rows, &mut md, &cases);
            write_out("s15_shafts_box.md", &md);
        }
        "hookcrease" => {
            let hcs: Vec<f64> = arg_value(&args, "--h").map(|v| v.split(',').filter_map(|x| x.parse().ok()).collect()).unwrap_or_else(|| vec![0.5, 0.35, 0.25]);
            let mut md = String::new();
            hookcase::crease_diag(&mut md, &hcs);
            print!("{md}");
            write_out("hook_ansys_crease.md", &md);
        }
        "hookansys" => {
            // Stefan's Ansys hook convergence study (docs/stressbench-results.md §11).
            let list = |flag: &str, d: &[f64]| -> Vec<f64> {
                arg_value(&args, flag).map(|v| v.split(',').filter_map(|x| x.parse().ok()).collect()).unwrap_or_else(|| d.to_vec())
            };
            let hs = list("--h", &[1.0, 0.7, 0.5, 0.35, 0.25, 0.18]);
            let box_hs = list("--box", &[0.5, 0.35, 0.25]);
            let place_hs = list("--place", &[0.5, 0.25]);
            let mut md = String::new();
            hookcase::run(&mut rows, &mut md, &hs, &box_hs, &place_hs);
            write_out(&arg_value(&args, "--out").unwrap_or_else(|| "hook_ansys.md".into()), &md);
        }
        "grooveref" => {
            // Stefan's grooved shaft: axisymmetric reference vs his Ansys meshes.
            let levels: u32 = arg_value(&args, "--levels").and_then(|v| v.parse().ok()).unwrap_or(4);
            let mut md = String::new();
            groovecase::reference_only(&mut rows, &mut md, levels);
            print!("{md}");
            write_out("groove_ref.md", &md);
        }
        "port" => {
            // §28.3 port fidelity: the bench's A1eq vs the production port
            // (`filasim_core::surfrecover`, reader `A1eqc`) on the same solves.
            let hs: Vec<f64> = arg_value(&args, "--h").map(|v| v.split(',').filter_map(|x| x.parse().ok()).collect()).unwrap_or_else(|| vec![0.5, 0.25]);
            let fams = arg_value(&args, "--fam").unwrap_or_else(|| "shafts,hook,t12,groove".into());
            let pair = ["A1eq", "A1eqc"];
            for fam in fams.split(',') {
                let mut md = String::new();
                match fam {
                    "shafts" => {
                        let cases: Vec<shaftcase::ShaftCase> = ["T7real", "T7syn", "T8r0.5", "T8r1", "T8r2"].iter().filter_map(|id| shaft_case(id, 0.3)).collect();
                        edges::shafts_box_with(&mut rows, &mut md, &cases, &pair);
                    }
                    "hook" => hookcase::box_placement(&mut rows, &mut md, &hs, &pair, &pair, "port.hook"),
                    "t12" => edges::t12_with(&mut rows, &mut md, &hs, &pair),
                    "groove" => groovecase::port_check(&mut rows, &mut md, &hs),
                    other => {
                        eprintln!("unknown family {other}");
                        continue;
                    }
                }
                write_out(&format!("port_{fam}.md"), &md);
            }
        }
        "s28" => {
            // DESIGN §28.3: the pre-registered validation of the deep probe.
            let fams: Vec<String> = arg_value(&args, "--fam").unwrap_or_else(|| "shafts,hook,t12,groove,unotch".into()).split(',').map(|x| x.to_string()).collect();
            let hs: Vec<f64> = arg_value(&args, "--h").map(|v| v.split(',').filter_map(|x| x.parse().ok()).collect()).unwrap_or_else(|| vec![0.5, 0.25]);
            let keys: Vec<String> = arg_value(&args, "--keys").map(|v| v.split(',').map(|x| x.to_string()).filter(|x| !x.is_empty()).collect()).unwrap_or_default();
            let levels: u32 = arg_value(&args, "--levels").and_then(|v| v.parse().ok()).unwrap_or(3);
            let mut md = String::new();
            s28::run(&mut rows, &mut md, &fams, &hs, &keys, levels);
            write_out(&arg_value(&args, "--out").unwrap_or_else(|| "s28_validation.md".into()), &md);
        }
        "s28diag" => {
            let h: f64 = arg_value(&args, "--h").and_then(|v| v.parse().ok()).unwrap_or(0.5);
            let keys: Vec<String> = arg_value(&args, "--keys").map(|v| v.split(',').map(|x| x.to_string()).filter(|x| !x.is_empty()).collect()).unwrap_or_default();
            let mut md = String::new();
            s28::diag_unotch(&mut md, h, &keys);
            print!("{md}");
            write_out(&arg_value(&args, "--out").unwrap_or_else(|| "s28_unotch_diag.md".into()), &md);
        }
        "vnotchref" => {
            // DESIGN §28.7: the 0° mesher check, the STEP volume, the reference.
            let levels: u32 = arg_value(&args, "--levels").and_then(|v| v.parse().ok()).unwrap_or(4);
            let mut md = String::new();
            s28::vnotch_reference(&mut md, levels);
            print!("{md}");
            write_out("s28_vnotch_ref.md", &md);
        }
        "s28stl" => {
            let hs: Vec<f64> = arg_value(&args, "--h").map(|v| v.split(',').filter_map(|x| x.parse().ok()).collect()).unwrap_or_else(|| vec![0.5, 0.25]);
            let mut md = String::new();
            let global = args.iter().any(|a| a == "--global");
            s28stl::run(&mut md, &hs, global);
            print!("{md}");
            write_out(if global { "s28_stl_hook_global.md" } else { "s28_stl_hook.md" }, &md);
        }
        "s29" => {
            // DESIGN §29: the surface shell on STL imports (stage A fits the
            // gate on the seen set, stage B grades P1 on the held-out set).
            let stage = arg_value(&args, "--stage").unwrap_or_else(|| "A".into());
            let def = if stage == "B" { "unotch,vnotch,exports" } else { "cant,t7,t8,groove,hook" };
            let fams: Vec<String> = arg_value(&args, "--fam").unwrap_or_else(|| def.into()).split(',').map(|x| x.to_string()).collect();
            let hs: Vec<f64> = arg_value(&args, "--h").map(|v| v.split(',').filter_map(|x| x.parse().ok()).collect()).unwrap_or_else(|| vec![0.5, 0.25]);
            let deep = !args.iter().any(|a| a == "--no-deep");
            let out = arg_value(&args, "--out").unwrap_or_else(|| format!("s29_{}.md", if stage == "B" { "held" } else { "seen" }));
            let tsv = format!("target/s29/{}.tsv", out.trim_end_matches(".md"));
            let mut md = String::new();
            s29::run(&mut rows, &mut md, &stage, &fams, &hs, deep, &tsv);
            write_out(&out, &md);
        }
        "s28bodies" => {
            let mut md = String::new();
            s28::bodies_check(&mut md);
            print!("{md}");
            write_out("s28_bodies.md", &md);
        }
        "unotchref" => {
            let levels: u32 = arg_value(&args, "--levels").and_then(|v| v.parse().ok()).unwrap_or(4);
            let mut md = String::new();
            s28::unotch_reference(&mut md, levels);
            print!("{md}");
            write_out("s28_unotch_ref.md", &md);
        }
        "s2gate" => {
            let mut md = String::new();
            hookcase::gate_signal(&mut md, &[0.5, 0.35, 0.25]);
            print!("{md}");
            write_out("s2_gate_hook.md", &md);
        }
        "s2groove" => {
            // Stage-2 feasibility, option 1: deeper §27 boxes on the groove (§14).
            let hs: Vec<f64> = arg_value(&args, "--h").map(|v| v.split(',').filter_map(|x| x.parse().ok()).collect()).unwrap_or_else(|| vec![0.5, 0.25]);
            let mut md = String::new();
            let geom = arg_value(&args, "--geom").unwrap_or_else(|| "groove".into());
            let keys: Vec<String> = arg_value(&args, "--keys").map(|v| v.split(',').map(|x| x.to_string()).filter(|x| !x.is_empty()).collect()).unwrap_or_default();
            groovecase::stage2_feasibility(&mut rows, &mut md, &hs, &geom, &keys);
            write_out(&arg_value(&args, "--out").unwrap_or_else(|| "s2_groove.md".into()), &md);
        }
        "groove" => {
            // Stefan's grooved-shaft Ansys study (docs/stressbench-results.md §13).
            let list = |flag: &str, d: &[f64]| -> Vec<f64> {
                arg_value(&args, flag).map(|v| v.split(',').filter_map(|x| x.parse().ok()).collect()).unwrap_or_else(|| d.to_vec())
            };
            let hs = list("--h", &[1.0, 0.7, 0.5, 0.35, 0.25, 0.18, 0.125]);
            let box_hs = list("--box", &[0.5, 0.35, 0.25]);
            let place_hs = list("--place", &[0.5, 0.25]);
            let levels: u32 = arg_value(&args, "--levels").and_then(|v| v.parse().ok()).unwrap_or(4);
            let mut md = String::new();
            groovecase::run(&mut rows, &mut md, &hs, &box_hs, &place_hs, levels);
            write_out(&arg_value(&args, "--out").unwrap_or_else(|| "groove_ansys.md".into()), &md);
        }
        "a1cost" => {
            let mut md = String::new();
            stage1::a1u_cost(&mut rows, &mut md);
            print!("{md}");
        }
        "s1box" => {
            let mut md = String::new();
            let ids = positional(&args);
            let ids = if ids.is_empty() { vec!["T7real".to_string()] } else { ids };
            for id in &ids {
                let Some(case) = shaft_case(id, 0.3) else { continue };
                let hcs: Vec<f64> = if id.starts_with("T8") { vec![0.4] } else { vec![0.5, 0.25] };
                stage1::box_a1u(&mut rows, &mut md, &case, &hcs);
            }
            print!("{md}");
            write_out(&format!("stage1_box_{}.md", ids.join("_")), &md);
        }
        "a1u" => {
            use a1u::A1uParams as U;
            let d = U::initial();
            let _ = d;
            let v = a1u_round2();
            let mut md = String::new();
            smooth::a1u_check(&mut md, &v);
            write_out("a1u_t1.md", &md);
        }
        "a1exact" => {
            use a1::A1Params as P;
            let d = P::spec_initial();
            let cone = 30f64.to_radians().cos();
            let v: Vec<(String, P)> = vec![
                ("default b10".into(), d),
                ("beta 0".into(), P { beta: 0.0, ..d }),
                ("beta 1".into(), P { beta: 1.0, ..d }),
                ("beta 100".into(), P { beta: 100.0, ..d }),
                ("cone30 c1 b10".into(), P { colloc_cos: cone, sigma_c: 1.0, ..d }),
                ("cone30 c1 b100".into(), P { colloc_cos: cone, sigma_c: 1.0, beta: 100.0, ..d }),
                ("no eq/compat b10".into(), P { equilibrium: false, compat: false, ..d }),
                ("no eq/compat b0".into(), P { equilibrium: false, compat: false, beta: 0.0, ..d }),
                ("linear E b10".into(), P { quad: false, ..d }),
            ];
            let mut md = String::new();
            smooth::a1_exact_check(&mut md, &v);
            print!("{md}");
            write_out("a1_exact.md", &md);
        }
        "a1audit" => {
            let mut md = String::new();
            smooth::a1_data_audit(&mut md);
            print!("{md}");
            write_out("a1_audit.md", &md);
        }
        _ => {
            eprintln!("usage: stressbench <ref-validate|ref-shaft|shaft> [--save tsv | --check tsv]");
            std::process::exit(2);
        }
    }
    let tol = arg_value(&args, "--tol").and_then(|v| v.parse().ok()).unwrap_or(0.005);
    if let Some(path) = arg_value(&args, "--save") {
        rows.save(&path);
    } else if let Some(path) = arg_value(&args, "--check") {
        std::process::exit(rows.check(&path, tol));
    }
}

/// E0.1 — the stepped-shaft references (T7 Ansys bar, T8 D/d = 1.5 family).
fn refs_shaft(rows: &mut Rows, max_level: u32) {
    use axiref::{shaft_ladder, Shaft, ShaftLoad};
    use std::f64::consts::PI;
    let e = 2400.0;
    let print = |name: &str, rungs: &[axiref::Rung], rs1: &metrics::Richardson, rvm: &metrics::Richardson| {
        println!("\n  {name}");
        println!(
            "    {:>3} {:>7} {:>8} {:>12} {:>12} {:>26} {:>7}",
            "lvl", "elems", "dofs", "S1", "SEQV", "S1 at (r, z, theta)", "s"
        );
        for r in rungs {
            println!(
                "    {:>3} {:>7} {:>8} {:>12.5} {:>12.5}   ({:.4}, {:.4}, {:.3}) {:>7.2}",
                r.level, r.elems, r.dofs, r.s1, r.seqv, r.at.0, r.at.1, r.at.2, r.secs
            );
        }
        println!("    S1   {}", metrics::fmt_rich(rs1));
        println!("    SEQV {}", metrics::fmt_rich(rvm));
    };
    let mut store = |key: &str, rungs: &[axiref::Rung], rs1: &metrics::Richardson, rvm: &metrics::Richardson, nom: f64| {
        rows.i(&format!("{key}.s1"), rs1.best());
        rows.i(&format!("{key}.s1_gci_pct"), 100.0 * rs1.uncertainty());
        rows.i(&format!("{key}.seqv"), rvm.best());
        rows.i(&format!("{key}.seqv_gci_pct"), 100.0 * rvm.uncertainty());
        rows.i(&format!("{key}.kt"), rs1.best() / nom);
        let last = rungs.last().unwrap();
        rows.i(&format!("{key}.at_r"), last.at.0);
        rows.i(&format!("{key}.at_z"), last.at.1);
    };

    // ---- T7: the Ansys bar. Fixed x=0, loads on x=60 as in the voxel bench.
    let t7 = Shaft { rb: 6.0, rs: 3.0, rf: 1.0, zs: 30.0, len: 60.0 };
    let d = 2.0 * t7.rs;
    println!("\n=== E0.1 T7 stepped bar (D=12, d=6, r=1): axisymmetric Q9 reference ===");
    // (lc, load, Ansys S1, Pilkey Kt, nominal stress at the fillet).
    let ansys = [65.83, 108.23, 29.92];
    let pilkey = [1.707, 1.550, 1.299];
    let mut summary = Vec::new();
    for &nu in &[0.3f64, 0.35] {
        for (i, (lc, load)) in [
            ("LC1 axial 1000N", ShaftLoad::Axial(1000.0)),
            ("LC2 bending 50N", ShaftLoad::Shear(50.0)),
            ("LC3 torsion 1000Nmm", ShaftLoad::Torque(1000.0)),
        ]
        .into_iter()
        .enumerate()
        {
            let (rungs, rs1, rvm) = shaft_ladder(&t7, load, e, nu, max_level);
            print(&format!("{lc}  nu={nu}"), &rungs, &rs1, &rvm);
            let zpk = rungs.last().unwrap().at.1;
            let nom = match load {
                ShaftLoad::Axial(f) => 4.0 * f / (PI * d * d),
                // Cantilever: the moment AT THE PEAK's own section.
                ShaftLoad::Shear(f) => 32.0 * f * (t7.len - zpk) / (PI * d * d * d),
                ShaftLoad::Torque(t) => 16.0 * t / (PI * d * d * d),
                ShaftLoad::Moment(m) => 32.0 * m / (PI * d * d * d),
            };
            store(&format!("ref.T7.LC{}.nu{nu}", i + 1), &rungs, &rs1, &rvm, nom);
            summary.push((lc, nu, rs1.best(), 100.0 * rs1.uncertainty(), nom, ansys[i], pilkey[i]));
        }
    }
    println!("\n  T7 summary (S1 peak on the fillet):");
    println!(
        "    {:<22} {:>5} {:>10} {:>8} {:>8} {:>10} {:>11} {:>8} {:>12}",
        "case", "nu", "ref S1", "GCI %", "Kt ref", "Ansys S1", "Ansys vs %", "Pilkey", "Pilkey vs %"
    );
    for (lc, nu, s1, gci, nom, an, pk) in &summary {
        println!(
            "    {lc:<22} {nu:>5} {s1:>10.3} {gci:>8.4} {:>8.4} {an:>10.2} {:>+10.2}% {pk:>8.3} {:>+11.2}%",
            s1 / nom,
            metrics::pct(*an, *s1),
            metrics::pct(pk * nom, *s1)
        );
    }

    // ---- T8: D/d = 1.5 family, tension and PURE bending (Pilkey's cases).
    println!("\n=== E0.1 T8 shoulder-fillet family D/d=1.5 (d=10): axisymmetric Q9 reference ===");
    let pk_t = [2.261, 1.860, 1.554];
    let pk_b = [2.169, 1.743, 1.467];
    let mut sum8 = Vec::new();
    for &nu in &[0.3f64, 0.35] {
        for (j, &rf) in [0.5f64, 1.0, 2.0].iter().enumerate() {
            let sh = Shaft { rb: 7.5, rs: 5.0, rf, zs: 30.0, len: 70.0 };
            let d = 10.0;
            for (lc, load, nom, pk) in [
                ("tension", ShaftLoad::Axial(1000.0), 4.0 * 1000.0 / (PI * d * d), pk_t[j]),
                ("bending", ShaftLoad::Moment(10000.0), 32.0 * 10000.0 / (PI * d * d * d), pk_b[j]),
            ] {
                let (rungs, rs1, rvm) = shaft_ladder(&sh, load, e, nu, max_level);
                print(&format!("r/d={:.2} {lc} nu={nu}", rf / d), &rungs, &rs1, &rvm);
                store(&format!("ref.T8.rd{:.2}.{lc}.nu{nu}", rf / d), &rungs, &rs1, &rvm, nom);
                sum8.push((rf / d, lc, nu, rs1.best() / nom, 100.0 * rs1.uncertainty(), pk));
            }
        }
    }
    println!("\n  T8 summary (Kt on the d-section nominal):");
    println!("    {:>6} {:<8} {:>5} {:>9} {:>8} {:>8} {:>12}", "r/d", "load", "nu", "Kt ref", "GCI %", "Pilkey", "Pilkey vs %");
    for (rd, lc, nu, kt, gci, pk) in &sum8 {
        println!("    {rd:>6.2} {lc:<8} {nu:>5} {kt:>9.4} {gci:>8.4} {pk:>8.3} {:>+11.2}%", metrics::pct(*pk, *kt));
    }
}

fn list_arg(args: &[String], flag: &str, def: &str) -> Vec<String> {
    arg_value(args, flag).unwrap_or_else(|| def.to_string()).split(',').map(|s| s.trim().to_string()).collect()
}

fn positional(args: &[String]) -> Vec<String> {
    const VALUED: [&str; 9] = ["--h", "--lc", "--nu", "--save", "--check", "--tol", "--levels", "--cases", "--out"];
    let mut out = Vec::new();
    let mut skip = false;
    for a in args.iter().skip(2) {
        if skip {
            skip = false;
            continue;
        }
        if a.starts_with("--") {
            skip = VALUED.contains(&a.as_str());
            continue;
        }
        out.push(a.clone());
    }
    out
}

pub fn out_dir() -> std::path::PathBuf {
    let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    root.join("docs")
}

/// Status-quo ladders on the stepped shafts.
fn cmd_shaft(args: &[String], rows: &mut Rows) {
    let hs: Vec<f64> = list_arg(args, "--h", "1,0.5,0.25,0.125").iter().map(|s| s.parse().unwrap()).collect();
    let lcs = list_arg(args, "--lc", "LC1,LC2,LC3,tension,bending");
    let nu: f64 = arg_value(args, "--nu").and_then(|v| v.parse().ok()).unwrap_or(0.3);
    let mut cases = positional(args);
    if cases.is_empty() {
        cases = vec!["T7real".into(), "T7syn".into()];
    }
    let img_dir = out_dir().join("stressbench-img");
    let mut md = String::new();
    for cid in &cases {
        let Some(case) = shaft_case(cid, nu) else { continue };
        let vol = geom::signed_volume(&case.part.mesh);
        println!("\n=== {} : {} tris, volume {:.2} mm^3, fillet face {} ({} tris) ===",
            case.id, case.part.mesh.tris.len(), vol, case.fillet_face,
            case.part.face.iter().filter(|&&f| f == case.fillet_face).count());
        md.push_str(&format!("\n### {} (nu = {nu})\n", case.id));
        for (lc, load) in case.loads.iter().filter(|(n, _)| lcs.iter().any(|x| x == n)) {
            let rf = shaftcase::reference(&case, *load, 3);
            println!("  {lc}: reference S1 {:.4} (GCI {:.4} %) at s={:.4}, theta={:.3}", rf.s1, rf.gci_pct, rf.at_s, rf.at_theta);
            md.push_str(&format!("\n**{lc}** reference S1 = {:.3} MPa (axisymmetric Q9, GCI {:.4} %)\n", rf.s1, rf.gci_pct));
            let mut ladder: Vec<Vec<(String, f64)>> = Vec::new();
            for &h in &hs {
                let t = std::time::Instant::now();
                let res = shaftcase::run_rung(&case, lc, *load, &rf, h, rows, &mut md, &img_dir);
                println!("    h={h}: {}  ({:.1} s)", res.iter().map(|(m, e)| format!("{m} {e:+.1}%")).collect::<Vec<_>>().join(" | "), t.elapsed().as_secs_f64());
                ladder.push(res);
            }
            // Observed order of each method's peak value over the ladder.
            if ladder.len() >= 3 {
                md.push_str("\n| method | errors coarse→fine (%) | observed p | Richardson limit err % | GCI % |\n|---|---|---|---|---|\n");
                for (mi, (m, _)) in ladder[0].iter().enumerate() {
                    let errs: Vec<f64> = ladder.iter().map(|r| r.get(mi).map(|x| x.1).unwrap_or(f64::NAN)).collect();
                    let vals: Vec<f64> = errs.iter().map(|e| rf.s1 * (1.0 + e / 100.0)).collect();
                    let rr = metrics::ladder_tail(&vals, 2.0).unwrap();
                    let lim = if rr.f_ext.is_finite() { metrics::pct(rr.f_ext, rf.s1) } else { f64::NAN };
                    md.push_str(&format!(
                        "| {m} | {} | {:.2} | {:+.2} | {:.2} |\n",
                        errs.iter().map(|e| format!("{e:+.1}")).collect::<Vec<_>>().join(" / "),
                        rr.p, lim, 100.0 * rr.gci_fine
                    ));
                    rows.i(&format!("{}.{lc}.{m}.order_p", case.id), rr.p);
                    rows.i(&format!("{}.{lc}.{m}.rich_err_pct", case.id), lim);
                }
            }
        }
    }
    let path = out_dir().join("stressbench-out");
    let _ = std::fs::create_dir_all(&path);
    let f = path.join(format!("shaft_{}.md", cases.join("_")));
    std::fs::write(&f, md).expect("write md");
    println!("\nwrote {}", f.display());
}

/// Stage 0 falsifiers: `stressbench e0 <2|3|4|5|6|7> [--nu 0.3]`.
fn cmd_e0(args: &[String], rows: &mut Rows) {
    let nu: f64 = arg_value(args, "--nu").and_then(|v| v.parse().ok()).unwrap_or(0.3);
    let which = positional(args);
    let img_dir = out_dir().join("stressbench-img");
    let mut md = String::new();
    for w in &which {
        match w.as_str() {
            "2" => e0::e02(rows, &mut md, &img_dir, nu),
            "3a" => smooth::e03_smooth(rows, &mut md, &img_dir, nu),
            "3b" => e0::e03_conventions(rows, &mut md, nu),
            "4" => {
                e0::e04(rows, &mut md, &img_dir, nu);
                smooth::t6_tilted(rows, &mut md, &img_dir, nu);
            }
            "6" => e0::e06(rows, &mut md, nu),
            "7" => plate3d::e07(rows, &mut md, 2400.0, nu),
            "5" => e0::e05(rows, &mut md, nu),
            other => eprintln!("unknown experiment E0.{other}"),
        }
    }
    let path = out_dir().join("stressbench-out");
    let _ = std::fs::create_dir_all(&path);
    let f = path.join(format!("e0_{}.md", which.join("_")));
    std::fs::write(&f, md).expect("write md");
    println!("wrote {}", f.display());
}

/// Status-quo ladders on the plates: `stressbench plate T2 T3t1.2 T4 ...`.
fn cmd_plate(args: &[String], rows: &mut Rows) {
    use plate3d::Plate;
    let nu: f64 = arg_value(args, "--nu").and_then(|v| v.parse().ok()).unwrap_or(0.35);
    let mut cases = positional(args);
    if cases.is_empty() {
        cases = vec!["T2".into()];
    }
    let img_dir = out_dir().join("stressbench-img");
    let mut md = String::new();
    for c in &cases {
        md.push_str(&format!("
### {c} (nu = {nu})
"));
        match c.as_str() {
            "T2" | "T2aligned" => {
                let Some(part) = geom::load_krsh("target/stressbench-geom/kirsch-q.bin") else {
                    eprintln!("kirsch-q.bin missing: node web/scripts/tessellate-step.mjs KischPlateWHole_quater.step target/stressbench-geom/kirsch-q.bin");
                    continue;
                };
                let p = plate3d::t2();
                platecase::run(c, &part, &p, nu, &[1.0, 0.5, 0.25, 0.125], c == "T2aligned", rows, &mut md, &img_dir);
            }
            s if s.starts_with("T3t") => {
                let t: f64 = s[3..].parse().unwrap();
                let p = Plate { lx: 60.0, wy: 30.0, a: 3.0, tz: 0.5 * t, sigma: 1.0 };
                let part = platecase::quarter_plate(&p, 120, 0.1);
                platecase::run(c, &part, &p, nu, &[0.4, 0.2, 0.1], true, rows, &mut md, &img_dir);
            }
            "T4" => {
                let p = Plate { lx: 60.0, wy: 30.0, a: 3.0, tz: 6.0, sigma: 1.0 };
                let part = platecase::quarter_plate(&p, 120, 0.25);
                platecase::run(c, &part, &p, nu, &[1.0, 0.5, 0.25], true, rows, &mut md, &img_dir);
            }
            other => eprintln!("unknown plate case {other}"),
        }
    }
    let path = out_dir().join("stressbench-out");
    let _ = std::fs::create_dir_all(&path);
    let f = path.join(format!("plate_{}.md", cases.join("_")));
    std::fs::write(&f, md).expect("write md");
    println!("wrote {}", f.display());
}

/// Determinism: the same solve + readers under rayon pools of 1, 2, 8 and 16
/// threads, twice at 16; FNV-1a of the displacement bits and of the painted /
/// shell fields must be identical (metric: determinism hash).
fn cmd_determinism(rows: &mut Rows) {
    use filasim_core::surfshell::ShellOpts;
    let Some(case) = e0::t7_real(0.3) else { return };
    let load = axiref::ShaftLoad::Shear(50.0);
    let bcs = shaftcase::bcs_for(&case.part, 60.0, load);
    let work = readers::working_mesh(&case.part);
    let feature: Vec<usize> = (0..work.mesh.tris.len()).filter(|&i| work.face[i] == case.fillet_face).collect();
    let opts = ShellOpts::new(shaftcase::E0, 0.3, None);
    println!("
=== determinism: T7real LC2, h = 0.5 and 0.25 ===");
    let mut md = String::from("
### Determinism (T7 real, LC2)

| h | threads | u hash | painted hash | shell hash | iters |
|---|---|---|---|---|---|
");
    for &h in &[0.5f64, 0.25] {
        let mut first: Option<(u64, u64, u64)> = None;
        let mut all_same = true;
        let mut u0: Option<Vec<f32>> = None;
        let mut pk0: Option<(f64, f64)> = None;
        let mut worst = (0f64, 0f64, 0f64);
        for &nt in &[1usize, 2, 8, 16, 16] {
            let pool = rayon::ThreadPoolBuilder::new().num_threads(nt).build().unwrap();
            let (hu, hp, hs, it, u, pp, ps) = pool.install(|| {
                let grid = filasim_core::VoxelGrid::voxelize(&case.part.mesh, h);
                // Attribute: hash the voxel grid and the ASSEMBLED problem on
                // their own, so a difference can be pinned on voxelize /
                // assemble vs the MGCG solve.
                {
                    let s = filasim_core::SolveSettings { e0: shaftcase::E0, nu: 0.3, tol: 1e-8, max_iter: 4000, ..Default::default() };
                    let (pg, _) = filasim_core::pad_for_levels(&grid, s.max_levels);
                    let asm = filasim_core::attach::assemble(&case.part.mesh, &pg, &bcs, None, &s).expect("assemble");
                    let mut bits: Vec<f32> = pg.scale.clone();
                    for &n in &asm.problem.fixed { bits.push(f32::from_bits(n)); }
                    for (n, f) in &asm.problem.forces { bits.push(f32::from_bits(*n)); for c in f { bits.push(*c as f32); bits.push(((c - (*c as f32) as f64) * 1e9) as f32); } }
                    for (n, d, k) in &asm.problem.springs { bits.push(f32::from_bits(*n)); for c in d { bits.push(*c as f32); } bits.push(*k as f32); }
                    println!("    grid+problem hash {:016x}", metrics::hash_f32(&bits));
                }
                let sv = shaftcase::solve(&case.part, grid, 0.0, &bcs, 0.3);
                let f = readers::Fields::new(&sv.grid, &sv.u, &sv.grid.scale, shaftcase::E0, 0.3);
                let p: Vec<f32> = readers::read("painted", &f, &work, &feature, &opts).iter().map(|s| s.v as f32).collect();
                let sh: Vec<f32> = readers::read("shell", &f, &work, &feature, &opts).iter().map(|s| s.v as f32).collect();
                let pmax = p.iter().cloned().fold(f32::MIN, f32::max) as f64;
                let smax = sh.iter().cloned().fold(f32::MIN, f32::max) as f64;
                (metrics::hash_f32(&sv.u), metrics::hash_f32(&p), metrics::hash_f32(&sh), sv.iters, sv.u, pmax, smax)
            });
            if let (Some(ref a), Some((p0, s0))) = (&u0, pk0) {
                let umax = a.iter().fold(0f32, |m, x| m.max(x.abs())) as f64;
                let du = a.iter().zip(&u).map(|(x, y)| (x - y).abs()).fold(0f32, f32::max) as f64 / umax;
                worst = (worst.0.max(du), worst.1.max(((pp - p0) / p0).abs()), worst.2.max(((ps - s0) / s0).abs()));
            } else {
                u0 = Some(u.clone());
                pk0 = Some((pp, ps));
            }
            md.push_str(&format!("| {h} | {nt} | {hu:016x} | {hp:016x} | {hs:016x} | {it} |
"));
            println!("  h={h} threads={nt}: u {hu:016x} painted {hp:016x} shell {hs:016x} iters {it} (painted peak {pp:.6}, shell peak {ps:.6})");
            match first {
                None => first = Some((hu, hp, hs)),
                Some(f) => all_same &= f == (hu, hp, hs),
            }
        }
        rows.i(&format!("determinism.T7real.LC2.h{h}.identical"), if all_same { 1.0 } else { 0.0 });
        rows.i(&format!("determinism.T7real.LC2.h{h}.max_rel_du"), worst.0);
        rows.i(&format!("determinism.T7real.LC2.h{h}.max_rel_dpeak_painted"), worst.1);
        md.push_str(&format!("
h = {h}: worst max|Δu|/max|u| = {:.2e}; worst relative change of the painted peak {:.2e}, of the shell peak {:.2e}
", worst.0, worst.1, worst.2));
        println!("  h={h}: worst rel du {:.2e}, painted peak {:.2e}, shell peak {:.2e}", worst.0, worst.1, worst.2);
        md.push_str(&format!("
**h = {h}: {}**

| h | threads | u hash | painted hash | shell hash | iters |
|---|---|---|---|---|---|
", if all_same { "bit-identical across 1/2/8/16 threads and repeated runs" } else { "NOT bit-identical" }));
    }
    let path = out_dir().join("stressbench-out");
    let _ = std::fs::create_dir_all(&path);
    std::fs::write(path.join("determinism.md"), md).expect("write md");
}

/// Further reference cases: `stressbench cases T5 T11`.
fn cmd_cases(args: &[String], rows: &mut Rows) {
    let nu: f64 = arg_value(args, "--nu").and_then(|v| v.parse().ok()).unwrap_or(0.35);
    let which = positional(args);
    let mut md = String::new();
    for w in &which {
        match w.as_str() {
            "T5" => cavity::t5(rows, &mut md, nu),
            "T11" => cavity::t11(rows, &mut md, nu),
            "T10" => le10::t10(rows, &mut md),
            "T9" => fdm::t9(rows, &mut md, &out_dir().join("stressbench-img"), nu),
            "hook" => fdm::hook(rows, &mut md, nu),
            other => eprintln!("unknown case {other}"),
        }
    }
    let path = out_dir().join("stressbench-out");
    let _ = std::fs::create_dir_all(&path);
    std::fs::write(path.join(format!("cases_{}.md", which.join("_"))), md).expect("write md");
}

/// Write one run's markdown to `docs/stressbench-out/<name>`.
pub fn write_out(name: &str, md: &str) {
    let path = out_dir().join("stressbench-out");
    std::fs::create_dir_all(&path).ok();
    std::fs::write(path.join(name), md).expect("write md");
    println!("wrote docs/stressbench-out/{name}");
}

/// The stepped-shaft cases by id: T7real (meshStep import of the repo STEP),
/// T7syn (synthetic), T8r<r> (generated STEP through meshStep).
pub(crate) fn shaft_case(cid: &str, nu: f64) -> Option<shaftcase::ShaftCase> {
    use axiref::{Shaft, ShaftLoad};
    use shaftcase::ShaftCase;
    let cid = cid.to_string();
    let t7 = Shaft { rb: 6.0, rs: 3.0, rf: 1.0, zs: 30.0, len: 60.0 };
    let t7_loads = vec![
        ("LC1", ShaftLoad::Axial(1000.0)),
        ("LC2", ShaftLoad::Shear(50.0)),
        ("LC3", ShaftLoad::Torque(1000.0)),
    ];
    let case = match cid.as_str() {
        "T7real" => {
            let Some(part) = geom::load_krsh("roundbar.bin") else {
                eprintln!("roundbar.bin missing: node web/scripts/tessellate-step.mjs roundbarwithstep.step roundbar.bin");
                return None;
            };
            let ff = geom::face_by_geometry(&part, |c| (30.02..=30.98).contains(&c[0]));
            ShaftCase { id: cid.clone(), shaft: t7, part, fillet_face: ff, nu, loads: t7_loads.clone() }
        }
        "T7syn" => {
            let part = geom::shaft(6.0, 3.0, 1.0, 30.0, 60.0, 240, 64, 0.0);
            ShaftCase { id: cid.clone(), shaft: t7, part, fillet_face: 3, nu, loads: t7_loads.clone() }
        }
        s if s.starts_with("T8r") => {
            // T8 D/d = 1.5 family through the meshStep path:
            // scripts/stressbench/gen-shaft-step.mjs → tessellate-step.mjs.
            let rf: f64 = s[3..].parse().unwrap();
            let Some(part) = geom::load_krsh(&format!("target/stressbench-geom/t8_r{}.bin", &s[3..])) else {
                eprintln!("t8 geometry missing (see docs/stressbench-results.md §0)");
                return None;
            };
            let (zs, len) = (20.0, 50.0);
            let ff = geom::face_by_geometry(&part, |c| (zs + 0.02 * rf..=zs + 0.98 * rf).contains(&c[0]));
            ShaftCase {
                id: cid.clone(),
                shaft: Shaft { rb: 7.5, rs: 5.0, rf, zs, len },
                part,
                fillet_face: ff,
                nu,
                loads: vec![("tension", ShaftLoad::Axial(1000.0)), ("bending", ShaftLoad::Moment(10000.0))],
            }
        }
        other => {
            eprintln!("unknown shaft case {other}");
            return None;
        }
    };
    Some(case)
}

/// A1u round-2 candidates, graded on BOTH tuning cases (T1, T8 r/d 0.2).
fn a1u_round2() -> Vec<(String, a1u::A1uParams)> {
    use a1u::A1uParams as U;
    let d = U::initial();
    vec![
        ("locked (occ4 adapt0.3 [2.5,4.5])".into(), U::locked()),
        ("locked + tavg 0.75 if rho >= 8 ring (final)".into(), U::default()),
    ]
}

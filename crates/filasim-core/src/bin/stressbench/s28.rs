// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 Stefan Hermann (CNC Kitchen) <stefan@cnckitchen.com>

//! **§28.3 validation** — the deep probe through the PRODUCTION entry point
//! (`filasim_core::deepprobe::deep_probe`) on every family, pre-registered in
//! DESIGN §28.3 before any of it ran:
//!
//! * seen: T7/T8 shaft fillets (σ₁, §10.6 configurations), Stefan's Ansys hook
//!   (von Mises, 15 placements × drivers 0.5 / 0.25), the exact T12 bars (σ₁,
//!   9 placements × 2 drivers), Stefan's grooved shaft (von Mises, 15
//!   placements × 2 drivers × 3 load cases);
//! * held out: the U-notched shaft (Ø16, depth 2, root r 0.4; von Mises, same
//!   arms as the groove).
//!
//! Pass rule: every run within −5 … +6 % of its reference.
//!
//! What runs is what the app runs: the global solve on the app tessellation;
//! the box surface is the WORKING mesh (`capped_edges`, as `Model::from_import`
//! builds it), or — for a STEP part whose curved faces the production
//! `retess_request` asks to refine — meshStep ≥ 0.1.2 re-tessellating exactly
//! those faces (`scripts/stressbench/retess.mjs`, the app's auto options),
//! placed like the part; BCs carried over by the production
//! `map_bcs_by_face`. The click is the placement's painted max (shafts: the
//! reference peak, as §10.6), the tier the default (refine 4, ±8), the gate the
//! pre-registered 10 box cells per radius.

use crate::axiref::{groove_ladder, AxiPart, GrooveRef, ShaftLoad, UNotch, VNotch};
use crate::geom::{centroid, load_krsh, rotate_part, rotate_point, voxelize_aligned, Part};
use crate::groovecase::GROOVE;
use crate::hookcase::OFFSETS;
use crate::metrics::pct;
use crate::readers::{read, working_mesh, Fields};
use crate::shaftcase::stat;
use crate::tsv::Rows;
use filasim_core::attach::{assemble, BcKind, BcSpec};
use filasim_core::deepprobe::{self, deep_probe, DeepRequest, PeakKind, GATE_CELLS};
use filasim_core::submodel::{self, RefineRequest};
use filasim_core::surfshell::ShellOpts;
use filasim_core::thingap::{self, GapSummary};
use filasim_core::{pad_for_levels, SolveSettings, VoxelGrid};
use std::collections::HashMap;
use std::f64::consts::PI;
use std::path::PathBuf;
use std::time::Instant;

const E_STEEL: f64 = 200_000.0;
const NU: f64 = 0.3;

/// The held-out part (DESIGN §28.3).
pub const UNOTCH: UNotch = UNotch { r: 8.0, rg: 0.4, depth: 2.0, zg: 25.0, len: 50.0 };
/// `gen-unotch-step.mjs` entity ids: end x = 0, end x = L, notch faces.
pub(crate) const UN_FIXED: u32 = 71;
pub(crate) const UN_LOAD: u32 = 135;
pub(crate) const UN_NOTCH: [u32; 3] = [102, 95, 114];
/// DESIGN §28.7's held-out part: Ø20, depth 3, root r 0.5, flanks 10° off radial.
pub const VNOTCH: VNotch = VNotch { r: 10.0, rg: 0.5, depth: 3.0, zg: 25.0, len: 50.0, alpha: 10.0 };
/// `gen-unotch-step.mjs … 10` entity ids (the same numbering as the U-notch).
pub(crate) const VN_FIXED: u32 = 71;
pub(crate) const VN_LOAD: u32 = 135;
pub(crate) const VN_NOTCH: [u32; 3] = [102, 95, 114];
pub(crate) const GR_FIXED: u32 = 54;
pub(crate) const GR_LOAD: u32 = 56;
pub(crate) const GR_NOTCH: [u32; 1] = [55];

pub(crate) fn root() -> PathBuf {
    std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../..")
}

/// A STEP part as the app imports it, plus its dense→entity table.
pub(crate) struct StepPart {
    name: &'static str,
    step: PathBuf,
    pub(crate) part: Part,
    pub(crate) ents: Vec<u32>,
    /// meshStep's global options for this file (`retess.mjs` prints them).
    max_edge: f64,
}

pub(crate) fn load_step_part(name: &'static str, step: &str) -> Option<StepPart> {
    let bin = format!("target/s28/geom/{name}.bin");
    let out = std::process::Command::new("node")
        .current_dir(root())
        .args(["scripts/stressbench/retess.mjs", step, &bin])
        .output()
        .ok()?;
    if !out.status.success() {
        eprintln!("retess {name}: {}", String::from_utf8_lossy(&out.stderr));
        return None;
    }
    let info = String::from_utf8_lossy(&out.stdout).to_string();
    let max_edge = json_num(&info, "\"maxEdge\":").unwrap_or(1.0);
    let part = load_krsh(&bin)?;
    let ents = std::fs::read_to_string(root().join(format!("target/s28/geom/{name}.faces")))
        .ok()?
        .lines()
        .filter_map(|l| l.trim().parse().ok())
        .collect();
    Some(StepPart { name, step: root().join(step), part, ents, max_edge })
}

fn json_num(s: &str, key: &str) -> Option<f64> {
    let i = s.find(key)? + key.len();
    let rest = &s[i..];
    let end = rest.find(|c: char| !(c.is_ascii_digit() || c == '.' || c == '-' || c == 'e' || c == 'E' || c == '+')).unwrap_or(rest.len());
    rest[..end].parse().ok()
}

/// Re-tessellations, cached by the exact override set.
#[derive(Default)]
struct Retess {
    cache: HashMap<String, Part>,
    calls: usize,
}

impl Retess {
    /// The re-tessellated part for `req` (unplaced: the STEP frame).
    fn get(&mut self, sp: &StepPart, req: &[deepprobe::FaceOverride]) -> Option<Part> {
        let mut items: Vec<(u32, f64, f64)> = req
            .iter()
            .map(|o| (sp.ents[o.face as usize], (o.normal_dev_deg * 100.0).round() / 100.0, (o.max_edge.min(sp.max_edge) * 1e4).round() / 1e4))
            .collect();
        items.sort_by(|a, b| a.0.cmp(&b.0));
        let json = format!(
            "{{{}}}",
            items.iter().map(|(e, nd, me)| format!("\"{e}\":{{\"normalDeviation\":{nd},\"maxEdge\":{me}}}")).collect::<Vec<_>>().join(",")
        );
        let key = format!("{}|{json}", sp.name);
        if let Some(p) = self.cache.get(&key) {
            return Some(Part { mesh: p.mesh.clone(), face: p.face.clone() });
        }
        let n = self.cache.len();
        let (jp, bp) = (format!("target/s28/geom/{}_rt{n}.json", sp.name), format!("target/s28/geom/{}_rt{n}.bin", sp.name));
        std::fs::write(root().join(&jp), &json).ok()?;
        let out = std::process::Command::new("node")
            .current_dir(root())
            .args(["scripts/stressbench/retess.mjs", sp.step.to_str()?, &bp, &jp])
            .output()
            .ok()?;
        self.calls += 1;
        if !out.status.success() {
            eprintln!("retess {}: {}", sp.name, String::from_utf8_lossy(&out.stderr));
            return None;
        }
        println!("    retess {} #{n}: {}", sp.name, String::from_utf8_lossy(&out.stdout).trim());
        let p = load_krsh(&bp)?;
        self.cache.insert(key, Part { mesh: p.mesh.clone(), face: p.face.clone() });
        Some(p)
    }
}

/// One deep-probe run.
struct Probe<'a> {
    /// The part as placed (rotated for a rotated placement).
    part: &'a Part,
    /// Working-mesh triangles the click is taken over (the scored feature).
    feature: &'a [usize],
    work: &'a Part,
    bcs: &'a [BcSpec],
    s: SolveSettings,
    kind: PeakKind,
    /// Explicit click (shafts: the reference peak); else the painted max.
    click: Option<[f64; 3]>,
    h: f64,
    origin: Option<[f64; 3]>,
    /// STEP source and the placement rotation (axis, angle) to re-tessellate.
    step: Option<(&'a StepPart, [f64; 3], f64)>,
}

struct Outcome {
    value: f64,
    gate: bool,
    rho: Vec<f64>,
    nested: bool,
    nest_err: Option<String>,
    cells: usize,
    secs: f64,
    surface: &'static str,
    on_feature: bool,
    retess_faces: usize,
    tris: usize,
    /// §28.6 thin-gap scan of the working mesh against the global grid, over
    /// the first box; flagged per dec. 18.
    gap: GapSummary,
    flagged: bool,
    /// Cells across the narrowest flagged gap, and the scan's time.
    gap_cells: f64,
    scan_secs: f64,
}

fn run_probe(p: &Probe, rt: &mut Retess) -> Outcome {
    let grid = match p.origin {
        Some(o) => voxelize_aligned(&p.part.mesh, p.h, o),
        None => VoxelGrid::voxelize(&p.part.mesh, p.h),
    };
    let (pg, levels) = pad_for_levels(&grid, p.s.max_levels);
    let asm = assemble(&p.part.mesh, &pg, p.bcs, None, &p.s).expect("assemble");
    let sol = filasim_core::solve_nodes(&pg, levels, &asm.problem, &p.s).expect("solve");
    let click = p.click.unwrap_or_else(|| {
        let mut f = match p.kind {
            PeakKind::S1 => Fields::new(&pg, &sol.u, &pg.scale, p.s.e0, p.s.nu),
            _ => Fields::new_vm(&pg, &sol.u, &pg.scale, p.s.e0, p.s.nu),
        };
        f.set_free(p.part, p.bcs);
        let opts = ShellOpts::new(p.s.e0, p.s.nu, None);
        stat(&read("painted", &f, p.work, p.feature, &opts)).at
    });
    let t0 = Instant::now();
    let plan0 = submodel::plan(&pg, click, 8, 4).expect("plan");
    // The box surface: the working mesh, or the production re-tessellation.
    let work_bcs = deepprobe::map_bcs_by_face(p.bcs, &p.part.mesh, &p.part.face, &p.work.face, plan0.lo, plan0.hi).expect("bcs to the working mesh");
    let mut surface = "imported";
    let mut retess_faces = 0;
    let mut rt_part: Option<(Part, Vec<BcSpec>)> = None;
    if let Some((sp, axis, ang)) = p.step {
        let req = deepprobe::retess_request(&p.work.mesh, &p.work.face, &plan0, GATE_CELLS, 15.0, sp.max_edge);
        if !req.is_empty() {
            if let Some(un) = rt.get(sp, &req) {
                let placed = if ang != 0.0 { rotate_part(&un, axis, ang) } else { un };
                match deepprobe::map_bcs_by_face(p.bcs, &p.part.mesh, &p.part.face, &placed.face, plan0.lo, plan0.hi) {
                    Ok(b) => {
                        surface = "retessellated";
                        retess_faces = req.len();
                        rt_part = Some((placed, b));
                    }
                    Err(e) => eprintln!("    retess refused: {e}"),
                }
            }
        }
    }
    let (mesh, face, bcs) = match &rt_part {
        Some((pt, b)) => (&pt.mesh, &pt.face[..], &b[..]),
        None => (&p.work.mesh, &p.work.face[..], &work_bcs[..]),
    };
    let req = DeepRequest {
        refine: RefineRequest {
            mesh,
            global: &pg,
            u_global: &sol.u,
            eps_global: None,
            bcs,
            settings: &p.s,
            accel: [0.0; 3],
            density: 7.85e-9,
            printed: None,
            center: click,
            half_cells: 8,
            refine: 4,
            cell_cap: 12_000_000,
        },
        face,
        kind: p.kind,
        gate: Some(GATE_CELLS),
    };
    let res = deep_probe(&req).expect("deep probe");
    // DESIGN §28.6: the production scan on what the app scans (the working
    // mesh against the global grid), summed over the first box.
    let ts = Instant::now();
    let bvh = filasim_core::bvh::WindingBvh::build(&p.work.mesh);
    let scan = thingap::scan(&p.work.mesh, &bvh, &pg);
    let gap = scan.summary_in(res.first.plan.lo, res.first.plan.hi);
    let scan_secs = ts.elapsed().as_secs_f64();
    let d = res.deepest();
    let feat_faces: Vec<u32> = {
        let mut v: Vec<u32> = p.feature.iter().map(|&i| p.work.face[i]).collect();
        v.sort_unstable();
        v.dedup();
        v
    };
    let (value, on_feature) = match d.reading.peak {
        Some((j, _, v, _)) => (v, feat_faces.binary_search(&face[d.reading.tris[j] as usize]).is_ok()),
        None => (f64::NAN, false),
    };
    let mut rho = vec![res.first.reading.rho_cells];
    if let Some(n) = &res.nested {
        rho.push(n.reading.rho_cells);
    }
    Outcome {
        value,
        gate: res.gate_fired,
        rho,
        nested: res.nested.is_some(),
        nest_err: res.nest_error.as_ref().map(|e| e.to_string()),
        cells: res.first.plan.cells + res.nested.as_ref().map_or(0, |n| n.plan.cells),
        secs: t0.elapsed().as_secs_f64(),
        surface,
        on_feature,
        retess_faces,
        tris: mesh.tris.len(),
        flagged: gap.flagged(pg.h),
        gap_cells: gap.cells_across(pg.h).unwrap_or(f64::NAN),
        gap,
        scan_secs,
    }
}

/// Collected results for the verdict table.
#[derive(Default)]
struct Tally {
    rows: Vec<(String, f64, bool, bool, bool)>, // (group, err %, gate, on feature, §28.6 flagged)
}

impl Tally {
    fn summary(&self, md: &mut String) {
        let mut groups: Vec<String> = self.rows.iter().map(|r| r.0.clone()).collect();
        groups.sort();
        groups.dedup();
        md.push_str("\n| group | runs | worst under | worst over | pass (−5 … +6) | gate fired | peak off the feature | flagged (§28.6) | unflagged outside −5 … +6 |\n|---|---|---|---|---|---|---|---|---|\n");
        let (mut all_n, mut all_fail) = (0usize, 0usize);
        let (mut unf_n, mut unf_fail) = (0usize, 0usize);
        let out = |e: f64| !(e >= -5.0 && e <= 6.0) || !e.is_finite();
        for g in &groups {
            let r: Vec<&(String, f64, bool, bool, bool)> = self.rows.iter().filter(|x| &x.0 == g).collect();
            let lo = r.iter().map(|x| x.1).fold(f64::MAX, f64::min);
            let hi = r.iter().map(|x| x.1).fold(f64::MIN, f64::max);
            let fail = r.iter().filter(|x| out(x.1)).count();
            let unf: Vec<&&(String, f64, bool, bool, bool)> = r.iter().filter(|x| !x.4).collect();
            let unf_out = unf.iter().filter(|x| out(x.1)).count();
            all_n += r.len();
            all_fail += fail;
            unf_n += unf.len();
            unf_fail += unf_out;
            md.push_str(&format!(
                "| {g} | {} | {lo:+.1} | {hi:+.1} | {} | {} | {} | {} | {} |\n",
                r.len(),
                if fail == 0 { "**pass**".to_string() } else { format!("**FAIL** ({fail})") },
                r.iter().filter(|x| x.2).count(),
                r.iter().filter(|x| !x.3).count(),
                r.len() - unf.len(),
                if unf_out == 0 { format!("0 of {}", unf.len()) } else { format!("**{unf_out} of {}**", unf.len()) }
            ));
        }
        md.push_str(&format!("\n**All: {all_n} runs, {all_fail} outside −5 … +6 %. Unflagged (§28.6): {unf_n} runs, {unf_fail} outside −5 … +6 %.**\n"));
    }
}

fn row_md(md: &mut String, label: &str, o: &Outcome, err: f64) {
    let flag = if o.flagged {
        format!("**flagged**: {:.1} cells across, {:.1} mm² in body{}", o.gap_cells, o.gap.in_body_area, if o.gap.mostly_bridged() { ", bridged" } else { ", open" })
    } else if o.gap.in_body_area > 0.0 || o.gap.between_area > 0.0 {
        format!("— ({:.2} mm² in body, {:.1} between)", o.gap.in_body_area, o.gap.between_area)
    } else {
        "—".into()
    };
    md.push_str(&format!(
        "| {label} | {err:+.1} | {flag} | {} | {} | {} | {} | {:.2} M | {:.1} | {}{} |\n",
        if o.gate { "fired" } else { "—" },
        o.rho.iter().map(|r| if r.is_finite() { format!("{r:.1}") } else { "∞".into() }).collect::<Vec<_>>().join(" → "),
        if o.surface == "retessellated" { format!("re-tess ({} faces, {} k tris)", o.retess_faces, o.tris / 1000) } else { "imported".into() },
        if o.on_feature { "yes" } else { "**no**" },
        o.cells as f64 / 1e6,
        o.secs,
        if o.nested { "nested" } else { "one box" },
        o.nest_err.as_ref().map(|e| format!(" (nest refused: {e})")).unwrap_or_default()
    ));
}

const HEAD: &str = "| run | error % | thin-gap flag (§28.6) | gate | ρ (box cells, first → nested) | surface | peak on feature | cells | s | levels |\n|---|---|---|---|---|---|---|---|---|---|\n";

/// The 15 placements of the groove / U-notch / hook studies.
fn placements(part: &Part, h: f64, rots: &[(&'static str, &'static str, [f64; 3], f64)]) -> Vec<(String, Part, Option<[f64; 3]>, [f64; 3], f64)> {
    let (lo, _) = part.mesh.bounds().expect("empty");
    let mut out = Vec::new();
    for (key, d) in OFFSETS {
        out.push((key.to_string(), Part { mesh: part.mesh.clone(), face: part.face.clone() }, Some([lo[0] - d[0] * h, lo[1] - d[1] * h, lo[2] - d[2] * h]), [1.0, 0.0, 0.0], 0.0));
    }
    for (key, _, axis, deg) in rots {
        let ang = deg.to_radians();
        out.push((key.to_string(), rotate_part(part, *axis, ang), None, *axis, ang));
    }
    out
}

fn shaft_rotations() -> Vec<(&'static str, &'static str, [f64; 3], f64)> {
    let n = (1.0f64 + 4.0 + 9.0).sqrt();
    vec![
        ("rx10", "", [1.0, 0.0, 0.0], 10.0),
        ("rx22", "", [1.0, 0.0, 0.0], 22.5),
        ("rx45", "", [1.0, 0.0, 0.0], 45.0),
        ("rz10", "", [0.0, 0.0, 1.0], 10.0),
        ("rz30", "", [0.0, 0.0, 1.0], 30.0),
        ("ry45", "", [0.0, 1.0, 0.0], 45.0),
        ("robl", "", [1.0 / n, 2.0 / n, 3.0 / n], 37.0),
    ]
}

/// A notched shaft family (groove or U-notch).
struct Notched<'a, G: AxiPart> {
    tag: &'static str,
    geom: &'a G,
    sp: StepPart,
    fixed: u32,
    load: u32,
    notch: &'a [u32],
    /// Net-section area for the 100 MPa pull: π·R².
    r: f64,
}

fn notched<G: AxiPart>(rows: &mut Rows, md: &mut String, n: &Notched<G>, hs: &[f64], keys: &[String], rt: &mut Retess, tally: &mut Tally, levels: u32) {
    let lcs: Vec<(&str, ShaftLoad)> = vec![("LC1", ShaftLoad::Shear(100.0)), ("LC2", ShaftLoad::Axial(100.0 * PI * n.r * n.r)), ("LC3", ShaftLoad::Torque(5000.0))];
    md.push_str(&format!("\n### {} — reference (axisymmetric Q9 ladder, levels 0…{levels})\n\n| LC | von Mises | GCI % | σ₁ | GCI % |\n|---|---|---|---|---|\n", n.tag));
    let refs: Vec<GrooveRef> = lcs
        .iter()
        .map(|(k, l)| {
            let r = groove_ladder(n.geom, *l, E_STEEL, NU, levels, &[[0.0, n.geom.r_load() * 0.0 + 45.0], [4.0, 45.0]]);
            md.push_str(&format!("| {k} | {:.3} | {:.3} | {:.3} | {:.3} |\n", r.vm.best(), 100.0 * r.vm.uncertainty(), r.s1.best(), 100.0 * r.s1.uncertainty()));
            rows.i(&format!("s28.{}.ref.{k}.vm", n.tag), r.vm.best());
            rows.i(&format!("s28.{}.ref.{k}.vm_gci_pct", n.tag), 100.0 * r.vm.uncertainty());
            println!("  {} ref {k}: vm {:.3} (GCI {:.3} %)", n.tag, r.vm.best(), 100.0 * r.vm.uncertainty());
            r
        })
        .collect();
    let dense = |e: u32| n.sp.ents.iter().position(|&x| x == e).map(|d| d as u32).expect("entity");
    let (fx, ld) = (dense(n.fixed), dense(n.load));
    let nf: Vec<u32> = n.notch.iter().map(|&e| dense(e)).collect();
    for &h in hs {
        md.push_str(&format!("\n#### {} — driver h = {h} mm (von Mises vs the reference)\n\n{HEAD}", n.tag));
        for (key, part, origin, axis, ang) in placements(&n.sp.part, h, &shaft_rotations()) {
            if !keys.is_empty() && !keys.iter().any(|k| *k == key) {
                continue;
            }
            let work = working_mesh(&part);
            let feature: Vec<usize> = (0..work.mesh.tris.len()).filter(|&i| nf.contains(&work.face[i])).collect();
            for (k, (lk, load)) in lcs.iter().enumerate() {
                let kind = match load {
                    ShaftLoad::Axial(f) => BcKind::Force(rotate_point([*f, 0.0, 0.0], axis, ang)),
                    ShaftLoad::Shear(f) => BcKind::Force(rotate_point([0.0, *f, 0.0], axis, ang)),
                    ShaftLoad::Torque(t) => BcKind::Moment(rotate_point([*t, 0.0, 0.0], axis, ang)),
                    ShaftLoad::Moment(m) => BcKind::Moment(rotate_point([0.0, 0.0, -*m], axis, ang)),
                };
                let tris_of = |f: u32| -> Vec<u32> { (0..part.face.len() as u32).filter(|&i| part.face[i as usize] == f).collect() };
                let bcs = vec![BcSpec { kind: BcKind::Fixed, tris: tris_of(fx) }, BcSpec { kind, tris: tris_of(ld) }];
                let probe = Probe {
                    part: &part,
                    feature: &feature,
                    work: &work,
                    bcs: &bcs,
                    s: crate::hookcase::settings(),
                    kind: PeakKind::VonMises,
                    click: None,
                    h,
                    origin,
                    step: Some((&n.sp, axis, ang)),
                };
                let o = run_probe(&probe, rt);
                let err = pct(o.value, refs[k].vm.best());
                let label = format!("{lk} {key}");
                row_md(md, &label, &o, err);
                let tag = format!("s28.{}.{lk}.h{h}.{key}", n.tag);
                rows.i(&format!("{tag}.pct"), err);
                rows.i(&format!("{tag}.rho0"), o.rho[0]);
                rows.i(&format!("{tag}.flag"), if o.flagged { 1.0 } else { 0.0 });
                tally.rows.push((format!("{} {lk} h{h}", n.tag), err, o.gate, o.on_feature, o.flagged));
                println!(
                    "  s28 {} {lk} h={h} {key}: {err:+.1} % (flag {} {:.2} cells, gate {}, rho {:?}, {}, {:.1} s, scan {:.2} s)",
                    n.tag, o.flagged, o.gap_cells, o.gate, o.rho, o.surface, o.secs, o.scan_secs
                );
            }
        }
    }
}

/// The hook: 15 placements × drivers, von Mises vs the extrapolated Ansys.
fn hook(rows: &mut Rows, md: &mut String, hs: &[f64], keys: &[String], rt: &mut Retess, tally: &mut Tally) {
    let Some(sp) = load_step_part("hook", "CNCKTestHook.step") else { return };
    let (rf, _, _) = crate::hookcase::ansys_reference();
    let dense = |e: u32| sp.ents.iter().position(|&x| x == e).map(|d| d as u32).expect("hook entity");
    let (fx, ld) = (dense(crate::hookcase::FIXED_ENT), dense(crate::hookcase::LOAD_ENT));
    let scope: Vec<u32> = crate::hookcase::SCOPE_ENTS.iter().map(|&e| dense(e)).collect();
    md.push_str(&format!("\n### hook — reference: Ansys extrapolated {rf:.3} MPa (von Mises)\n"));
    for &h in hs {
        md.push_str(&format!("\n#### hook — driver h = {h} mm\n\n{HEAD}"));
        for (key, part, origin, axis, ang) in placements(&sp.part, h, &crate::hookcase::rotations()) {
            if !keys.is_empty() && !keys.iter().any(|k| *k == key) {
                continue;
            }
            let work = working_mesh(&part);
            let feature: Vec<usize> = (0..work.mesh.tris.len()).filter(|&i| scope.contains(&work.face[i])).collect();
            let force = rotate_point([0.0, -crate::hookcase::FORCE, 0.0], axis, ang);
            let tris_of = |f: u32| -> Vec<u32> { (0..part.face.len() as u32).filter(|&i| part.face[i as usize] == f).collect() };
            let bcs = vec![BcSpec { kind: BcKind::Fixed, tris: tris_of(fx) }, BcSpec { kind: BcKind::Force(force), tris: tris_of(ld) }];
            let probe = Probe { part: &part, feature: &feature, work: &work, bcs: &bcs, s: crate::hookcase::settings(), kind: PeakKind::VonMises, click: None, h, origin, step: Some((&sp, axis, ang)) };
            let o = run_probe(&probe, rt);
            let err = pct(o.value, rf);
            row_md(md, &key, &o, err);
            rows.i(&format!("s28.hook.h{h}.{key}.pct"), err);
            tally.rows.push((format!("hook h{h}"), err, o.gate, o.on_feature, o.flagged));
            println!("  s28 hook h={h} {key}: {err:+.1} % (flag {}, gate {}, rho {:?}, {}, {:.1} s, scan {:.2} s)", o.flagged, o.gate, o.rho, o.surface, o.secs, o.scan_secs);
        }
    }
}

/// T12 bars (exact): 9 placements × drivers, σ₁ vs the exact section max.
fn t12(rows: &mut Rows, md: &mut String, hs: &[f64], rt: &mut Retess, tally: &mut Tally) {
    use crate::edges::{bar, load_cases, sections, tip_load};
    md.push_str("\n### T12 — exact pure oblique bending (σ₁)\n");
    let n3 = (1.0f64 + 4.0 + 9.0).sqrt();
    let rots: Vec<(&str, [f64; 3], f64)> = vec![("roll15", [1.0, 0.0, 0.0], 15.0), ("roll30", [1.0, 0.0, 0.0], 30.0), ("yaw10", [0.0, 0.0, 1.0], 10.0), ("obl37", [1.0 / n3, 2.0 / n3, 3.0 / n3], 37.0)];
    for sec in sections() {
        let base = bar(&sec.poly, 1.0, 0.25);
        for (lc, coef) in load_cases() {
            let sigma = |p: [f64; 3]| coef[0] * p[1] + coef[1] * p[2];
            let smax = sec.poly.iter().map(|q| coef[0] * q[0] + coef[1] * q[1]).fold(f64::MIN, f64::max);
            for &h in hs {
                md.push_str(&format!("\n#### T12 {} {lc}, driver h = {h} (σ_max {smax:.3})\n\n{HEAD}", sec.id));
                let mut pl: Vec<(String, [f64; 3], f64, Option<[f64; 3]>)> = Vec::new();
                for (key, d) in OFFSETS.iter().take(4).chain(OFFSETS.iter().skip(7)) {
                    pl.push((key.to_string(), [1.0, 0.0, 0.0], 0.0, Some(*d)));
                }
                for (key, axis, deg) in &rots {
                    pl.push((key.to_string(), *axis, *deg, None));
                }
                for (key, axis, deg, off) in pl {
                    let ang = deg.to_radians();
                    let part = if deg == 0.0 { Part { mesh: base.mesh.clone(), face: base.face.clone() } } else { rotate_part(&base, axis, ang) };
                    let rot = |q: [f64; 3]| rotate_point(q, axis, ang);
                    let body = |q: [f64; 3]| rotate_point(q, axis, -ang);
                    let bcs = tip_load(&part, &|q| sigma(body(q)), &rot);
                    let origin = off.map(|d| {
                        let (lo, _) = part.mesh.bounds().expect("empty");
                        [lo[0] - d[0] * h, lo[1] - d[1] * h, lo[2] - d[2] * h]
                    });
                    let work = working_mesh(&part);
                    let feature: Vec<usize> = (0..work.mesh.tris.len())
                        .filter(|&i| {
                            let c = body(centroid(&work.mesh.tris[i]));
                            work.face[i] >= 2 && c[0] > 27.0 && c[0] < 33.0 && sigma(c) > 0.5 * smax
                        })
                        .collect();
                    let probe = Probe { part: &part, feature: &feature, work: &work, bcs: &bcs, s: crate::hookcase::settings(), kind: PeakKind::S1, click: None, h, origin, step: None };
                    let o = run_probe(&probe, rt);
                    let err = pct(o.value, smax);
                    row_md(md, &key, &o, err);
                    rows.i(&format!("s28.T12.{}.{lc}.h{h}.{key}.pct", sec.id), err);
                    tally.rows.push((format!("T12 {} {lc} h{h}", sec.id), err, o.gate, o.on_feature, o.flagged));
                    println!("  s28 T12 {} {lc} h={h} {key}: {err:+.1} % (flag {}, gate {}, {:.1} s, scan {:.2} s)", sec.id, o.flagged, o.gate, o.secs, o.scan_secs);
                }
            }
        }
    }
}

/// Shaft fillets at the §10.6 configurations (σ₁ vs the axisymmetric
/// reference; click at the reference peak).
fn shafts(rows: &mut Rows, md: &mut String, rt: &mut Retess, tally: &mut Tally) {
    use crate::shaftcase::{bcs_for, reference, E0};
    md.push_str("\n### Shaft fillets (§10.6 cases, σ₁ vs the axisymmetric reference)\n\n");
    md.push_str(HEAD);
    let steps: [(&str, &'static str, &str); 4] =
        [("T7real", "t7real", "roundbarwithstep.step"), ("T8r0.5", "t8r0.5", "target/stressbench-geom/t8_r0.5.step"), ("T8r1", "t8r1", "target/stressbench-geom/t8_r1.step"), ("T8r2", "t8r2", "target/stressbench-geom/t8_r2.step")];
    for id in ["T7real", "T7syn", "T8r0.5", "T8r1", "T8r2"] {
        let Some(mut case) = crate::shaft_case(id, NU) else { continue };
        // STEP cases: the app tessellation through retess.mjs (same mesh, with
        // its dense→entity table), fillet face found by geometry again.
        let sp = steps.iter().find(|s| s.0 == id).and_then(|s| load_step_part(s.1, s.2));
        if let Some(sp) = &sp {
            let (zs, rf) = (case.shaft.zs, case.shaft.rf);
            case.part = Part { mesh: sp.part.mesh.clone(), face: sp.part.face.clone() };
            case.fillet_face = crate::geom::face_by_geometry(&case.part, |c| (zs + 0.02 * rf..=zs + 0.98 * rf).contains(&c[0]));
        }
        let sh = case.shaft;
        let prof = crate::geom::Profile::shaft(sh.rb, sh.rs, sh.rf, sh.zs, sh.len);
        let work = working_mesh(&case.part);
        let feature: Vec<usize> = (0..work.mesh.tris.len()).filter(|&i| work.face[i] == case.fillet_face).collect();
        let hcs: Vec<f64> = if id.starts_with("T8") { vec![0.4] } else { vec![0.5, 0.25] };
        for (lc, load) in case.loads.clone() {
            let rf = reference(&case, load, 3);
            let bcs = bcs_for(&case.part, sh.len, load);
            for &hc in &hcs {
                let phi = if rf.axisymmetric { PI } else { rf.at_theta };
                let q = prof.at(rf.at_s);
                let center = [q[0], q[1] * phi.cos(), q[1] * phi.sin()];
                let s = SolveSettings { e0: E0, nu: NU, tol: 1e-8, max_iter: 4000, ..Default::default() };
                let probe = Probe { part: &case.part, feature: &feature, work: &work, bcs: &bcs, s, kind: PeakKind::S1, click: Some(center), h: hc, origin: None, step: sp.as_ref().map(|p| (p, [1.0, 0.0, 0.0], 0.0)) };
                let o = run_probe(&probe, rt);
                let err = pct(o.value, rf.s1);
                row_md(md, &format!("{id} {lc} hc {hc}"), &o, err);
                rows.i(&format!("s28.shaft.{id}.{lc}.hc{hc}.pct"), err);
                tally.rows.push((format!("shafts {id}"), err, o.gate, o.on_feature, o.flagged));
                println!("  s28 shaft {id} {lc} hc={hc}: {err:+.1} % (flag {}, gate {}, rho {:?}, {}, {:.1} s, scan {:.2} s)", o.flagged, o.gate, o.rho, o.surface, o.secs, o.scan_secs);
            }
        }
    }
}

/// `stressbench s28 [--fam shafts,hook,t12,groove,unotch] [--h 0.5,0.25] [--keys ..] [--levels 3]`
pub fn run(rows: &mut Rows, md: &mut String, fams: &[String], hs: &[f64], keys: &[String], levels: u32) {
    let mut rt = Retess::default();
    let mut tally = Tally::default();
    let t0 = Instant::now();
    md.push_str("\n## §28.3 validation — the deep probe through the production entry point\n\nError % vs each family's reference. Pass rule (pre-registered): −5 … +6 % on every run. `peak on feature` = the headline corner lies on the family's scored feature faces (the reference's surface).\n");
    for fam in fams {
        match fam.as_str() {
            "shafts" => shafts(rows, md, &mut rt, &mut tally),
            "hook" => hook(rows, md, hs, keys, &mut rt, &mut tally),
            "t12" => t12(rows, md, hs, &mut rt, &mut tally),
            "groove" => {
                if let Some(sp) = load_step_part("groove", "shaftWithGroove.step") {
                    let n = Notched { tag: "groove", geom: &GROOVE, sp, fixed: GR_FIXED, load: GR_LOAD, notch: &GR_NOTCH, r: GROOVE.r };
                    notched(rows, md, &n, hs, keys, &mut rt, &mut tally, levels);
                }
            }
            "unotch" => {
                if let Some(sp) = load_step_part("unotch", "target/stressbench-geom/unotch.step") {
                    let n = Notched { tag: "unotch", geom: &UNOTCH, sp, fixed: UN_FIXED, load: UN_LOAD, notch: &UN_NOTCH, r: UNOTCH.r };
                    notched(rows, md, &n, hs, keys, &mut rt, &mut tally, levels);
                }
            }
            "vnotch" => {
                if let Some(sp) = load_step_part("vnotch", "target/stressbench-geom/vnotch.step") {
                    let n = Notched { tag: "vnotch", geom: &VNOTCH, sp, fixed: VN_FIXED, load: VN_LOAD, notch: &VN_NOTCH, r: VNOTCH.r };
                    notched(rows, md, &n, hs, keys, &mut rt, &mut tally, levels);
                }
            }
            other => eprintln!("unknown family {other}"),
        }
    }
    md.push_str("\n### Verdict by the pre-registered rule\n");
    tally.summary(md);
    md.push_str(&format!("\n{} re-tessellations, {:.0} s total.\n", rt.calls, t0.elapsed().as_secs_f64()));
}

/// `stressbench unotchref`: the held-out part's reference alone.
pub fn unotch_reference(md: &mut String, levels: u32) {
    md.push_str("\n### U-notch reference (axisymmetric Q9 ladder)\n\n| LC | level | elements | von Mises | σ₁ |\n|---|---|---|---|---|\n");
    for (k, load) in [("LC1", ShaftLoad::Shear(100.0)), ("LC2", ShaftLoad::Axial(100.0 * PI * 64.0)), ("LC3", ShaftLoad::Torque(5000.0))] {
        let r = groove_ladder(&UNOTCH, load, E_STEEL, NU, levels, &[[0.0, 45.0], [4.0, 45.0]]);
        for g in &r.rungs {
            md.push_str(&format!("| {k} | {} | {} | {:.4} | {:.4} |\n", g.level, g.elems, g.seqv, g.s1));
        }
        md.push_str(&format!("| {k} | **Richardson** | | **{:.4}** (GCI {:.3} %) | **{:.4}** (GCI {:.3} %) |\n", r.vm.best(), 100.0 * r.vm.uncertainty(), r.s1.best(), 100.0 * r.s1.uncertainty()));
        println!("  unotch ref {k}: vm {:.4} (GCI {:.3} %), s1 {:.4}", r.vm.best(), 100.0 * r.vm.uncertainty(), r.s1.best());
    }
}

/// `stressbench s28diag`: why the U-notch at driver 0.5 reads low — how much
/// of the notch GAP (x ∈ xg ± rg, r ∈ (rc, R): no material) the global voxel
/// grid fills, the global stiffness (axial tip displacement vs the reference,
/// LC2) and what the shipped box diagnostics (cut-face agreement, driver slip)
/// say, per placement.
pub fn diag_unotch(md: &mut String, h: f64, keys: &[String]) {
    let Some(sp) = load_step_part("unotch", "target/stressbench-geom/unotch.step") else { return };
    let un = UNOTCH;
    let rc = un.r - un.depth + un.rg;
    let f = 100.0 * PI * un.r * un.r;
    let rf = groove_ladder(&UNOTCH, ShaftLoad::Axial(f), E_STEEL, NU, 3, &[[0.0, 45.0], [4.0, 45.0]]);
    let (u_ref, vm_ref) = (rf.probes[0].1[1], rf.vm.best());
    let dense = |e: u32| sp.ents.iter().position(|&x| x == e).map(|d| d as u32).expect("entity");
    let (fx, ld) = (dense(UN_FIXED), dense(UN_LOAD));
    let nf: Vec<u32> = UN_NOTCH.iter().map(|&e| dense(e)).collect();
    md.push_str(&format!(
        "
### U-notch, driver h = {h}, LC2 (100 MPa pull): the notch gap in the global grid

Gap = x ∈ {:.1} ± {:.1}, r ∈ ({rc:.1}, {:.1}) — no material. `gap cells solid` = cells centred in the gap that the voxelizer kept; `mean occ` their occupancy. `u_x(45)` = axial displacement on the axis 5 mm from the loaded end vs the reference.

| placement | gap cells solid | mean occ | u_x(45) error % | A1eq error % | cut-face first / nested % | slip first / nested | bridged faces | §27 card (raw cells) % |
|---|---|---|---|---|---|---|---|---|
",
        un.zg, un.rg, un.r
    ));
    for (key, part, origin, axis, ang) in placements(&sp.part, h, &shaft_rotations()) {
        if !keys.is_empty() && !keys.iter().any(|k| *k == key) {
            continue;
        }
        let grid = match origin {
            Some(o) => voxelize_aligned(&part.mesh, h, o),
            None => VoxelGrid::voxelize(&part.mesh, h),
        };
        let back = |q: [f64; 3]| rotate_point(q, axis, -ang);
        let (mut n_gap, mut n_solid, mut occ) = (0usize, 0usize, 0f64);
        for cz in 0..grid.nz {
            for cy in 0..grid.ny {
                for cx in 0..grid.nx {
                    let c = back([grid.origin[0] + (cx as f64 + 0.5) * h, grid.origin[1] + (cy as f64 + 0.5) * h, grid.origin[2] + (cz as f64 + 0.5) * h]);
                    let r = (c[1] * c[1] + c[2] * c[2]).sqrt();
                    if (c[0] - un.zg).abs() < un.rg && r > rc && r < un.r {
                        n_gap += 1;
                        let s = grid.scale[grid.cell_index(cx, cy, cz)];
                        if s > 0.0 {
                            n_solid += 1;
                            occ += s as f64;
                        }
                    }
                }
            }
        }
        let work = working_mesh(&part);
        let feature: Vec<usize> = (0..work.mesh.tris.len()).filter(|&i| nf.contains(&work.face[i])).collect();
        let tris_of = |fc: u32| -> Vec<u32> { (0..part.face.len() as u32).filter(|&i| part.face[i as usize] == fc).collect() };
        let bcs = vec![BcSpec { kind: BcKind::Fixed, tris: tris_of(fx) }, BcSpec { kind: BcKind::Force(rotate_point([f, 0.0, 0.0], axis, ang)), tris: tris_of(ld) }];
        let s = crate::hookcase::settings();
        let (pg, levels) = pad_for_levels(&grid, s.max_levels);
        let asm = assemble(&part.mesh, &pg, &bcs, None, &s).expect("assemble");
        let sol = filasim_core::solve_nodes(&pg, levels, &asm.problem, &s).expect("solve");
        let mut fl = Fields::new_vm(&pg, &sol.u, &pg.scale, E_STEEL, NU);
        fl.set_free(&part, &bcs);
        let ux = crate::hookcase::u_at(&fl, rotate_point([45.0, 0.0, 0.0], axis, ang)).map(|u| {
            let v = rotate_point(u, axis, -ang);
            v[0]
        });
        let opts = ShellOpts::new(E_STEEL, NU, None);
        let click = stat(&read("painted", &fl, &work, &feature, &opts)).at;
        let plan0 = submodel::plan(&pg, click, 8, 4).expect("plan");
        let wb = deepprobe::map_bcs_by_face(&bcs, &part.mesh, &part.face, &work.face, plan0.lo, plan0.hi).expect("bcs");
        let req = DeepRequest {
            refine: RefineRequest { mesh: &work.mesh, global: &pg, u_global: &sol.u, eps_global: None, bcs: &wb, settings: &s, accel: [0.0; 3], density: 7.85e-9, printed: None, center: click, half_cells: 8, refine: 4, cell_cap: 12_000_000 },
            face: &work.face,
            kind: PeakKind::VonMises,
            gate: Some(GATE_CELLS),
        };
        let res = deep_probe(&req).expect("deep probe");
        let bridged = bridged_faces(&pg, &res.first.run.grid, &res.first.plan, 4);
        // Today's §27 card: the raw scored-cell max of the first (refine-4) box.
        let card = {
            use filasim_core::stress::{cell_field_cut, cut_normals, FieldKind};
            let r = &res.first.run;
            let mat = filasim_core::eps::material_factor(&r.grid, &r.eps);
            let c = cell_field_cut(&r.grid, &r.u, E_STEEL, NU, &mat, None, [0.0; 3], FieldKind::VonMises, Some(&cut_normals(&r.grid)));
            c.iter().zip(&r.score).filter(|(v, &k)| k && v.is_finite()).map(|(v, _)| *v as f64).fold(f64::NAN, f64::max)
        };
        let v = res.deepest().reading.peak.map_or(f64::NAN, |p| p.2);
        let fs = |l: &deepprobe::Level| 100.0 * l.run.diag.face_stress;
        let sl = |l: &deepprobe::Level| l.run.diag.driver_slip;
        md.push_str(&format!(
            "| {key} | {n_solid} / {n_gap} | {:.2} | {:+.1} | {:+.1} | {:.1} / {} | {:.1e} / {} | {bridged} | {:+.1} |
",
            if n_solid > 0 { occ / n_solid as f64 } else { 0.0 },
            ux.map_or(f64::NAN, |u| pct(u, u_ref)),
            pct(v, vm_ref),
            fs(&res.first),
            res.nested.as_ref().map_or("—".into(), |n| format!("{:.1}", fs(n))),
            sl(&res.first),
            res.nested.as_ref().map_or("—".into(), |n| format!("{:.1e}", sl(n))),
            pct(card, vm_ref)
        ));
        println!("  diag {key}: bridged {bridged}, gap {n_solid}/{n_gap} solid, ux {:+.1} %, A1eq {:+.1} %, face {:.1} %", ux.map_or(f64::NAN, |u| pct(u, u_ref)), pct(v, vm_ref), fs(&res.first));
    }
}

/// EXPLORATION (not shipped, not pre-registered): faces between two SOLID
/// global cells inside the box across which the box's fine grid has no
/// material on either side, i.e. the global model connects material the real
/// geometry separates (a gap narrower than ~2 global cells, bridged by two
/// partially occupied cells). Counted on the first box's own grid.
pub fn bridged_faces(global: &VoxelGrid, sub: &VoxelGrid, plan: &submodel::BoxPlan, refine: usize) -> usize {
    let g0: [i64; 3] = std::array::from_fn(|d| ((plan.lo[d] - global.origin[d]) / global.h).round() as i64);
    let n: [usize; 3] = [plan.nx / refine, plan.ny / refine, plan.nz / refine];
    let gsolid = |c: [i64; 3]| -> bool {
        c.iter().all(|&v| v >= 0)
            && (c[0] as usize) < global.nx
            && (c[1] as usize) < global.ny
            && (c[2] as usize) < global.nz
            && global.scale[global.cell_index(c[0] as usize, c[1] as usize, c[2] as usize)] > 0.0
    };
    let svoid = |i: usize, j: usize, k: usize| -> bool { i >= sub.nx || j >= sub.ny || k >= sub.nz || sub.scale[sub.cell_index(i, j, k)] <= 0.0 };
    let mut count = 0;
    for d in 0..3 {
        let (a, b) = ((d + 1) % 3, (d + 2) % 3);
        for x in 0..n[0] {
            for y in 0..n[1] {
                for z in 0..n[2] {
                    let c = [x, y, z];
                    if c[d] + 1 >= n[d] {
                        continue;
                    }
                    let gc: [i64; 3] = std::array::from_fn(|q| g0[q] + c[q] as i64);
                    let mut gn = gc;
                    gn[d] += 1;
                    if !gsolid(gc) || !gsolid(gn) {
                        continue;
                    }
                    let mut all_void = true;
                    'f: for ua in 0..refine {
                        for ub in 0..refine {
                            for side in [refine - 1, refine] {
                                let mut sc = [0usize; 3];
                                sc[d] = c[d] * refine + side;
                                sc[a] = c[a] * refine + ua;
                                sc[b] = c[b] * refine + ub;
                                if !svoid(sc[0], sc[1], sc[2]) {
                                    all_void = false;
                                    break 'f;
                                }
                            }
                        }
                    }
                    if all_void {
                        count += 1;
                    }
                }
            }
        }
    }
    count
}

/// `stressbench vnotchref`: DESIGN §28.7's reference work, in order.
/// 1. The tilted mesher at 0° against the U-notch mesher (must agree to the
///    printed digit before the V-notch reference counts).
/// 2. The V-notch STEP as the app imports it: closed, outward, and its volume
///    against the exact solid of revolution of the profile.
/// 3. The V-notch reference ladder.
pub fn vnotch_reference(md: &mut String, levels: u32) {
    let lcs = |r: f64| [("LC1", ShaftLoad::Shear(100.0)), ("LC2", ShaftLoad::Axial(100.0 * PI * r * r)), ("LC3", ShaftLoad::Torque(5000.0))];
    let un = UNOTCH;
    let v0 = VNotch { r: un.r, rg: un.rg, depth: un.depth, zg: un.zg, len: un.len, alpha: 0.0 };
    md.push_str(&format!("\n### Tilted mesher at 0° vs the U-notch mesher (levels 0…{levels})\n\n| LC | U-notch vM | tilted 0° vM | U-notch σ₁ | tilted 0° σ₁ | same to the printed digit |\n|---|---|---|---|---|---|\n"));
    for (k, load) in lcs(un.r) {
        let a = groove_ladder(&UNOTCH, load, E_STEEL, NU, levels, &[[0.0, 45.0], [4.0, 45.0]]);
        let b = groove_ladder(&v0, load, E_STEEL, NU, levels, &[[0.0, 45.0], [4.0, 45.0]]);
        let same = format!("{:.3}", a.vm.best()) == format!("{:.3}", b.vm.best()) && format!("{:.3}", a.s1.best()) == format!("{:.3}", b.s1.best());
        md.push_str(&format!("| {k} | {:.3} | {:.3} | {:.3} | {:.3} | {} |\n", a.vm.best(), b.vm.best(), a.s1.best(), b.s1.best(), if same { "yes" } else { "**NO**" }));
        println!("  0° check {k}: U {:.4} / tilted {:.4} (vM), same {same}", a.vm.best(), b.vm.best());
    }
    if let Some(sp) = load_step_part("vnotch", "target/stressbench-geom/vnotch.step") {
        let prof = VNOTCH.profile();
        let exact: f64 = prof.pts.windows(2).map(|w| PI * (w[1][0] - w[0][0]) * (w[0][1].powi(2) + w[0][1] * w[1][1] + w[1][1].powi(2)) / 3.0).sum();
        let vol = crate::geom::signed_volume(&sp.part.mesh);
        md.push_str(&format!(
            "\nV-notch STEP through meshStep: {} triangles, {} faces, signed volume {vol:.2} mm³ against the exact {exact:.2} ({:+.3} %).\n",
            sp.part.mesh.tris.len(),
            sp.ents.len(),
            100.0 * (vol / exact - 1.0)
        ));
        println!("  vnotch STEP volume {vol:.2} vs exact {exact:.2}");
    }
    md.push_str(&format!("\n### V-notch reference (axisymmetric Q9 ladder)\n\n| LC | level | elements | von Mises | σ₁ |\n|---|---|---|---|---|\n"));
    for (k, load) in lcs(VNOTCH.r) {
        let r = groove_ladder(&VNOTCH, load, E_STEEL, NU, levels, &[[0.0, 45.0], [4.0, 45.0]]);
        for g in &r.rungs {
            md.push_str(&format!("| {k} | {} | {} | {:.4} | {:.4} |\n", g.level, g.elems, g.seqv, g.s1));
        }
        md.push_str(&format!("| {k} | **Richardson** | | **{:.4}** (GCI {:.3} %) | **{:.4}** (GCI {:.3} %) |\n", r.vm.best(), 100.0 * r.vm.uncertainty(), r.s1.best(), 100.0 * r.s1.uncertainty()));
        println!("  vnotch ref {k}: vm {:.4} (GCI {:.3} %), s1 {:.4}", r.vm.best(), 100.0 * r.vm.uncertainty(), r.s1.best());
    }
}

/// `stressbench s28bodies`: §28.7 pass rule 2. A Ø6 pin through the Ø6.4
/// bore of a Ø20 × 20 sleeve (two bodies, 0.2 mm radial clearance) at h 0.5:
/// the clearance must come out as a gap BETWEEN bodies, none in a body.
pub fn bodies_check(md: &mut String) -> bool {
    let nt = 256;
    let ring = |x: f64, r: f64, i: usize| -> [f32; 3] {
        let a = 2.0 * PI * (i % nt) as f64 / nt as f64;
        [x as f32, (r * a.cos()) as f32, (r * a.sin()) as f32]
    };
    let mut tris: Vec<[f32; 9]> = Vec::new();
    let mut quad = |a: [f32; 3], b: [f32; 3], c: [f32; 3], d: [f32; 3]| {
        tris.push([a[0], a[1], a[2], b[0], b[1], b[2], c[0], c[1], c[2]]);
        tris.push([a[0], a[1], a[2], c[0], c[1], c[2], d[0], d[1], d[2]]);
    };
    // Sleeve x ∈ [0, 20]: outer r 10 (normal out), bore r 3.2 (normal in), annular ends.
    let (ro, ri) = (10.0, 3.2);
    for i in 0..nt {
        let j = i + 1;
        for k in 0..20 {
            let (x0, x1) = (k as f64, (k + 1) as f64);
            quad(ring(x0, ro, i), ring(x0, ro, j), ring(x1, ro, j), ring(x1, ro, i));
            quad(ring(x0, ri, i), ring(x1, ri, i), ring(x1, ri, j), ring(x0, ri, j));
        }
        quad(ring(0.0, ri, i), ring(0.0, ri, j), ring(0.0, ro, j), ring(0.0, ro, i));
        quad(ring(20.0, ri, i), ring(20.0, ro, i), ring(20.0, ro, j), ring(20.0, ri, j));
    }
    let sleeve = filasim_core::TriMesh::from_triangles(tris);
    // Pin x ∈ [−5, 25], r 3.
    let pin = crate::geom::revolve(&(0..=30).map(|k| (-5.0 + k as f64, 3.0)).collect::<Vec<_>>(), &[0u32; 30], (0, 0), nt);
    let mut all = sleeve.tris.clone();
    all.extend(pin.mesh.tris.iter().copied());
    let mesh = filasim_core::TriMesh::from_triangles(all);
    let h = 0.5;
    let grid = VoxelGrid::voxelize(&mesh, h);
    let t0 = Instant::now();
    let bvh = filasim_core::bvh::WindingBvh::build(&mesh);
    let scan = thingap::scan(&mesh, &bvh, &grid);
    let s = scan.summary();
    let secs = t0.elapsed().as_secs_f64();
    let shells = {
        let mut v = thingap::shell_of_tri(&mesh);
        v.sort_unstable();
        v.dedup();
        v.len()
    };
    let pass = s.in_body_area == 0.0 && s.between_area > 0.0;
    md.push_str(&format!(
        "\n### §28.7 rule 2: bodies (Ø6 pin in a Ø6.4 bore, h {h})\n\n{shells} shells, {} triangles, {} sites in {secs:.2} s. In-body narrow-gap area **{:.3} mm²**; between bodies **{:.1} mm²** ({:.1} bridged). Expected: bore wall + pin surface inside the sleeve = 2π·(3.2 + 3)·20 ≈ 779 mm². **{}**\n",
        mesh.tris.len(),
        scan.sites.len(),
        s.in_body_area,
        s.between_area,
        s.between_bridged_area,
        if pass { "pass" } else { "FAIL" }
    ));
    println!("  bodies: shells {shells}, in-body {:.3} mm², between {:.1} mm² ({:.1} bridged), {secs:.2} s → {}", s.in_body_area, s.between_area, s.between_bridged_area, if pass { "pass" } else { "FAIL" });
    pass
}

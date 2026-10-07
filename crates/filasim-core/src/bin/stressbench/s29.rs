// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 Stefan Hermann (CNC Kitchen) <stefan@cnckitchen.com>

//! **DESIGN §29 — the §27.6 surface shell on STL imports**, pre-registered
//! (§29.1–§29.2, implementation notes and dec. 9 fixed before any run).
//!
//! Per part: STL-like tessellation variants of its STEP (`tess-variants.mjs`,
//! cached under `target/s29/geom`), or real exporter STLs. Every variant goes
//! through the app's STL import (barycentric working mesh at diag/60, 10°
//! patches) and is solved on its own; T0, the STEP through meshStep auto, is
//! solved on its own working mesh. The CAD faces of every STL triangle are
//! known to the bench and used ONLY to place loads and supports and to define
//! the scored scope (dec. 7).
//!
//! Arms on each STL solve, sharing its displacement field:
//! * `raw` — the shell on the STL working mesh, what an STL would get today;
//! * `cond` — the shell on `surfshell::condition` of the imported triangles
//!   (dec. 3, graded by P1);
//! * `sliced` — the shell on `surfshell::condition_sliced` (dec. 9, reported).
//!
//! Readers (implementation note 7): `chip` (flat, max and 99.9th percentile
//! over the unmasked scope), `chipS` (smoothed corners, same scope), `card`
//! (§27.6 Surface method in a §27 box at the solve's painted max). P1 compares
//! every reading with T0's, in points of the reference.

use crate::axiref::{groove_ladder, ShaftLoad, UNotch};
use crate::geom::{centroid, face_by_geometry, load_krsh, revolve, voxelize_aligned, Part};
use crate::groovecase::GROOVE;
use crate::metrics::pct;
use crate::readers::{read, Fields};
use crate::s28::{self, root};
use crate::shaftcase::stat;
use crate::tsv::Rows;
use filasim_core::attach::{assemble, BcKind, BcSpec};
use filasim_core::deepprobe::{deep_probe, DeepRequest, PeakKind, GATE_CELLS};
use filasim_core::submodel::{self, RefineRequest};
use filasim_core::surfshell::{self as sh, MeshQuality, ShellOpts};
use filasim_core::{pad_for_levels, SolveSettings, TriMesh, VoxelGrid};
use std::f64::consts::PI;
use std::time::Instant;

/// §29.2 variants: (name, `dev,ndev,maxEdge,remesh` for tess-variants.mjs).
/// "No max edge" is 1000 mm (implementation note 5).
const VARIANTS: [(&str, &str); 4] = [("S5", "0.01,5,1000,0"), ("S15", "0.01,15,1000,0"), ("S30", "0.01,30,1000,0"), ("SC", "0.1,15,1000,0")];
const ARMS: [&str; 3] = ["raw", "cond", "sliced"];
const READERS: [&str; 3] = ["chip", "chipS", "card"];
/// Stage B's added placements (§29.2): the grid origin at the STEP's lower
/// bound minus d·h.
const OFFSETS_B: [(&str, [f64; 3]); 2] = [("offx50", [0.5, 0.0, 0.0]), ("off252525", [0.25, 0.25, 0.25])];
/// P1's band, points of the reference.
const PASS_PTS: f64 = 3.0;
/// The gate's five statistics (implementation note 4), in this order.
pub const GATE_STATS: [&str; 5] = ["1-Q1", "aspect p99", "θ max (°)", "sag/h max", "open+nonmanifold"];
/// The FROZEN gate (§29.3): accept when every statistic is at or under its
/// threshold. Fitted on stage A by implementation note 4: every passing seen
/// reading has a failing one at or below it on all five statistics, so the
/// fit accepts nothing and every threshold tightens to −∞.
pub const GATE: Option<[f64; 5]> = Some([f64::NEG_INFINITY; 5]);

/// One load case.
struct Lc {
    name: &'static str,
    kind: BcKind,
    reference: f64,
}

/// A part: its T0 tessellation (CAD faces, dense), the STL arms to compare,
/// where loads and supports go, and what is scored.
struct Family {
    tag: String,
    t0: Part,
    stls: Vec<(String, Part)>,
    fixed: Vec<u32>,
    load: Vec<u32>,
    scope: Box<dyn Fn(u32, [f64; 3]) -> bool>,
    vm: bool,
    s: SolveSettings,
    lcs: Vec<Lc>,
}

// ------------------------------------------------------------------ geometry

/// T0 and the four variants of a STEP, faces in T0's dense numbering, plus
/// T0's dense → entity table. Generated once into `target/s29/geom/<tag>`.
fn tess(tag: &str, step: &str) -> Option<(Part, Vec<u32>, Vec<(String, Part)>)> {
    let dir = format!("target/s29/geom/{tag}");
    let names: Vec<&str> = std::iter::once("T0").chain(VARIANTS.iter().map(|v| v.0)).collect();
    if !names.iter().all(|n| root().join(format!("{dir}/{n}.bin")).exists()) {
        let mut args = vec!["scripts/stressbench/tess-variants.mjs".to_string(), step.to_string(), dir.clone(), "T0=auto".to_string()];
        args.extend(VARIANTS.iter().map(|(n, spec)| format!("{n}={spec}")));
        let out = std::process::Command::new("node").current_dir(root()).args(&args).output().ok()?;
        print!("{}", String::from_utf8_lossy(&out.stdout));
        if !out.status.success() {
            eprintln!("tess-variants {tag}: {}", String::from_utf8_lossy(&out.stderr));
            return None;
        }
    }
    let load = |n: &str| -> Option<(Part, Vec<u32>)> {
        let p = load_krsh(&format!("{dir}/{n}.bin"))?;
        let ents: Vec<u32> = std::fs::read_to_string(root().join(format!("{dir}/{n}.faces"))).ok()?.lines().filter_map(|l| l.trim().parse().ok()).collect();
        Some((p, ents))
    };
    let (t0, ents) = load("T0")?;
    let mut out = Vec::new();
    for (n, _) in VARIANTS {
        let (p, e) = load(n)?;
        let face = p.face.iter().map(|&d| ents.iter().position(|&x| x == e[d as usize]).expect("variant face missing from T0") as u32).collect();
        out.push((n.to_string(), Part { mesh: p.mesh, face }));
    }
    Some((t0, ents, out))
}

/// `mesh.rs`'s `keep_triangle`: what `TriMesh::from_stl` drops.
fn keep_tri(t: &[f32; 9]) -> bool {
    if t.iter().any(|x| !x.is_finite()) {
        return false;
    }
    let e1 = [t[3] - t[0], t[4] - t[1], t[5] - t[2]];
    let e2 = [t[6] - t[0], t[7] - t[1], t[8] - t[2]];
    let a = [e1[1] * e2[2] - e1[2] * e2[1], e1[2] * e2[0] - e1[0] * e2[2], e1[0] * e2[1] - e1[1] * e2[0]];
    a != [0.0, 0.0, 0.0]
}

/// An import as the app holds it: the imported triangles (`mesh_orig`), the
/// working mesh and its parents, and the app's face ids per working triangle
/// (CAD faces on STEP, 10° patches on STL). `orig_face` is the bench's CAD
/// knowledge, never shown to an STL arm's reader.
struct Import {
    orig: Vec<[f32; 9]>,
    orig_face: Vec<u32>,
    orig_patch: Vec<u32>,
    work: TriMesh,
    wpar: Vec<u32>,
}

impl Import {
    fn new(p: &Part, step: bool) -> Import {
        let (orig, orig_face): (Vec<[f32; 9]>, Vec<u32>) = p.mesh.tris.iter().zip(&p.face).filter(|(t, _)| step || keep_tri(t)).map(|(t, &f)| (*t, f)).unzip();
        let mesh = TriMesh::from_triangles(orig.clone());
        let (lo, hi) = mesh.bounds().expect("empty");
        let diag = ((hi[0] - lo[0]).powi(2) + (hi[1] - lo[1]).powi(2) + (hi[2] - lo[2]).powi(2)).sqrt();
        let (work, wpar) = if step { mesh.capped_edges(diag / 60.0, 160_000) } else { mesh.subdivided_with_parents(diag / 60.0, 160_000) };
        let orig_patch = if step { orig_face.clone() } else { filasim_core::segment::segment(&mesh, 10.0).patch_of_tri };
        Import { orig, orig_face, orig_patch, work, wpar }
    }
    fn work_face(&self) -> Vec<u32> {
        self.wpar.iter().map(|&q| self.orig_face[q as usize]).collect()
    }
    fn work_patch(&self) -> Vec<u32> {
        self.wpar.iter().map(|&q| self.orig_patch[q as usize]).collect()
    }
}

/// Loads and supports on a triangle set whose CAD face per triangle is `face`.
fn bcs_on(face: &[u32], fam: &Family, lc: &Lc) -> Vec<BcSpec> {
    let tris = |fs: &[u32]| -> Vec<u32> { (0..face.len() as u32).filter(|&i| fs.contains(&face[i as usize])).collect() };
    vec![BcSpec { kind: BcKind::Fixed, tris: tris(&fam.fixed) }, BcSpec { kind: lc.kind.clone(), tris: tris(&fam.load) }]
}

// ------------------------------------------------------------------- solving

struct Solved {
    pg: VoxelGrid,
    u: Vec<f32>,
    active: Vec<bool>,
    /// §20 exclusion around the rigid supports (cells), as `surface_field`.
    excl: Vec<bool>,
    painted: Fields,
    iters: usize,
    converged: bool,
    secs: f64,
}

/// The default display's scalar field only (`readers::Fields` builds a dozen
/// more; the click needs this one): cell scalar → `recover_nodal`.
fn painted_fields(pg: &VoxelGrid, u: &[f32], e0: f64, nu: f64, vm: bool) -> Fields {
    use filasim_core::stress::{cell_field_cut, cut_normals, recover_nodal, FieldKind};
    let mat = filasim_core::eps::material_factor(pg, &pg.scale);
    let cells = cell_field_cut(pg, u, e0, nu, &mat, None, [0.0; 3], if vm { FieldKind::VonMises } else { FieldKind::S1 }, Some(&cut_normals(pg)));
    let nodal = recover_nodal(pg, &cells);
    Fields {
        grid: pg.clone(),
        u: Vec::new(),
        e0,
        nu,
        s1_cells: cells,
        s1_cells_f3: Vec::new(),
        s1_nodal: nodal,
        nodal6: Vec::new(),
        nodal6_f3: Vec::new(),
        active: Vec::new(),
        cells6: Vec::new(),
        mat,
        free: None,
        a1: crate::a1::A1Params::default(),
        a1u: crate::a1u::A1uParams::default(),
        vm,
    }
}

fn solve(work: &TriMesh, bcs: &[BcSpec], h: f64, origin: Option<[f64; 3]>, s: &SolveSettings, vm: bool) -> Solved {
    let t0 = Instant::now();
    let grid = match origin {
        Some(o) => voxelize_aligned(work, h, o),
        None => VoxelGrid::voxelize(work, h),
    };
    let (pg, levels) = pad_for_levels(&grid, s.max_levels);
    let asm = assemble(work, &pg, bcs, None, s).expect("assemble");
    let sol = filasim_core::solve_nodes(&pg, levels, &asm.problem, s).expect("solve");
    let patches: Vec<&[u32]> = bcs.iter().zip(&asm.bc_nodes).filter(|(b, n)| matches!(b.kind, BcKind::Fixed) && !n.is_empty()).map(|(_, n)| &n[..]).collect();
    let excl = if patches.is_empty() { Vec::new() } else { filasim_core::strength::bc_exclusion(&pg, &patches) };
    let active = filasim_core::solve::active_nodes(&pg);
    let painted = painted_fields(&pg, &sol.u, s.e0, s.nu, vm);
    Solved { pg, u: sol.u, active, excl, painted, iters: sol.iterations, converged: sol.converged, secs: t0.elapsed().as_secs_f64() }
}

/// The painted max over the scope: where the user clicks.
fn click(sv: &Solved, imp: &Import, fam: &Family, opts: &ShellOpts) -> [f64; 3] {
    let wface = imp.work_face();
    let wpart = Part { mesh: imp.work.clone(), face: wface.clone() };
    let feat: Vec<usize> = (0..wface.len()).filter(|&i| (fam.scope)(wface[i], centroid(&imp.work.tris[i]))).collect();
    stat(&read("painted", &sv.painted, &wpart, &feat, opts)).at
}

// ------------------------------------------------------------------- reading

/// The element mesh one arm's shell reads, with its parent in the import.
struct Arm<'a> {
    els: &'a [[f32; 9]],
    par: &'a [u32],
    imp: &'a Import,
}

/// One graded reading.
#[derive(Clone)]
struct Reading {
    max: f64,
    p999: f64,
    n: usize,
    /// Elements Q1–Q2 are over, and the import facets Q3–Q5 are over.
    q_el: MeshQuality,
    q_fac: MeshQuality,
}

impl Reading {
    fn gate(&self) -> [f64; 5] {
        if self.q_el.elements == 0 {
            return [f64::NAN; 5];
        }
        [1.0 - self.q_el.q1_in_window, self.q_el.aspect_p99, self.q_fac.theta_max, self.q_fac.sag_h_max, (self.q_fac.open_edges + self.q_fac.nonmanifold_edges) as f64]
    }
}

/// Max and 99.9th percentile by the card's index rule.
fn max_p999(mut v: Vec<f64>) -> (f64, f64, usize) {
    v.retain(|x| x.is_finite());
    if v.is_empty() {
        return (f64::NAN, f64::NAN, 0);
    }
    v.sort_by(|a, b| a.partial_cmp(b).unwrap());
    let n = v.len();
    (v[n - 1], v[((n as f64 * 0.999) as usize).min(n - 1)], n)
}

fn quality(arm: &Arm, keep: &[bool], h: f64) -> (MeshQuality, MeshQuality) {
    let q_el = sh::mesh_quality_in(arm.els, keep, h);
    let mut kp = vec![false; arm.imp.orig.len()];
    for (e, &k) in keep.iter().enumerate() {
        if k {
            kp[arm.par[e] as usize] = true;
        }
    }
    (q_el, sh::mesh_quality_in(&arm.imp.orig, &kp, h))
}

/// The three readings of one arm: chip, chipS, card.
fn read_arm(arm: &Arm, sv: &Solved, fam: &Family, plan: &submodel::BoxPlan, opts: &ShellOpts) -> [Reading; 3] {
    let g = &sv.pg;
    let kind = if fam.vm { "vm" } else { "s1" };
    let n = arm.els.len();
    let field = sh::shell_stress(g, &sv.u, &sv.active, arm.els, opts);
    let face = |e: usize| arm.imp.orig_face[arm.par[e] as usize];
    let cell_of = |c: [f64; 3]| -> Option<usize> {
        let f = |d: usize, m: usize| -> Option<usize> {
            let x = ((c[d] - g.origin[d]) / g.h).floor();
            (x >= 0.0 && (x as usize) < m).then_some(x as usize)
        };
        Some((f(2, g.nz)? * g.ny + f(1, g.ny)?) * g.nx + f(0, g.nx)?)
    };
    // Chip mask: BC triangles and the singularity zone (`surface_field`).
    let masked: Vec<bool> = (0..n)
        .map(|e| {
            let f = face(e);
            fam.fixed.contains(&f) || fam.load.contains(&f) || (!sv.excl.is_empty() && cell_of(centroid(&arm.els[e])).map_or(false, |c| sv.excl[c]))
        })
        .collect();
    let chip_keep: Vec<bool> = (0..n).map(|e| !masked[e] && (fam.scope)(face(e), centroid(&arm.els[e]))).collect();
    let vals = field.values(kind, opts);
    let (cmax, cp, cn) = max_p999((0..n).filter(|&e| chip_keep[e]).map(|e| vals[e] as f64).collect());
    let mut retired = field.clone();
    for (e, &m) in masked.iter().enumerate() {
        if m {
            retired.tris[e] = sh::ShellTri { sigma: [f32::NAN; 6], area: 0.0, normal: [0.0; 3], ok: false };
        }
    }
    let cv = sh::corner_values(&sh::smooth_to_corners(arm.els, &retired, sh::CREASE_COS), kind, opts);
    let (smax, sp, sn) = max_p999((0..n).filter(|&e| chip_keep[e]).flat_map(|e| (0..3).map(move |k| 3 * e + k)).map(|c| cv[c] as f64).collect());
    let (qe, qf) = quality(arm, &chip_keep, g.h);
    let chip = Reading { max: cmax, p999: cp, n: cn, q_el: qe, q_fac: qf };
    let chip_s = Reading { max: smax, p999: sp, n: sn, q_el: qe, q_fac: qf };
    // Card (§27.6 Surface, no submodel): whole elements reaching the box,
    // `scored_tris` with no cut faces and the support exclusion.
    let sel: Vec<usize> = (0..n)
        .filter(|&e| {
            let t = &arm.els[e];
            (0..3).all(|d| {
                let lo = (t[d] as f64).min(t[3 + d] as f64).min(t[6 + d] as f64);
                let hi = (t[d] as f64).max(t[3 + d] as f64).max(t[6 + d] as f64);
                hi >= plan.lo[d] && lo <= plan.hi[d]
            })
        })
        .collect();
    let sel_tris: Vec<[f32; 9]> = sel.iter().map(|&e| arm.els[e]).collect();
    let scored = sh::scored_tris(g, &sel_tris, plan.lo, plan.hi, [false; 6], 2.0 * g.h, (!sv.excl.is_empty()).then_some(&sv.excl[..]));
    let mut card_keep = vec![false; n];
    for (i, &e) in sel.iter().enumerate() {
        card_keep[e] = scored[i];
    }
    let (kmax, kp, kn) = max_p999((0..n).filter(|&e| card_keep[e]).map(|e| vals[e] as f64).collect());
    let (qe, qf) = quality(arm, &card_keep, g.h);
    [chip, chip_s, Reading { max: kmax, p999: kp, n: kn, q_el: qe, q_fac: qf }]
}

/// The §28 deep probe's headline (report only).
#[allow(clippy::too_many_arguments)]
fn deep(sv: &Solved, mesh: &TriMesh, face: &[u32], bcs: &[BcSpec], at: [f64; 3], s: &SolveSettings, vm: bool) -> (f64, bool) {
    let req = DeepRequest {
        refine: RefineRequest { mesh, global: &sv.pg, u_global: &sv.u, eps_global: None, bcs, settings: s, accel: [0.0; 3], density: 7.85e-9, printed: None, center: at, half_cells: 8, refine: 4, cell_cap: 12_000_000 },
        face,
        kind: if vm { PeakKind::VonMises } else { PeakKind::S1 },
        gate: Some(GATE_CELLS),
    };
    match deep_probe(&req) {
        Ok(r) => (r.deepest().reading.peak.map_or(f64::NAN, |p| p.2), r.nested.is_some()),
        Err(e) => {
            eprintln!("    deep probe refused: {e}");
            (f64::NAN, false)
        }
    }
}

// ------------------------------------------------------------------- records

#[derive(Clone)]
struct Rec {
    fam: String,
    lc: String,
    h: f64,
    place: String,
    variant: String,
    arm: String,
    reader: &'static str,
    reference: f64,
    r: Reading,
    t0: Reading,
}

impl Rec {
    fn d(&self) -> (f64, f64) {
        (100.0 * (self.r.max - self.t0.max) / self.reference, 100.0 * (self.r.p999 - self.t0.p999) / self.reference)
    }
    /// P1's pass: both statistics within ±3 points of T0. A reading where the
    /// arm reads nothing while T0 does fails.
    fn pass(&self) -> bool {
        let (a, b) = self.d();
        a.is_finite() && b.is_finite() && a.abs() <= PASS_PTS && b.abs() <= PASS_PTS
    }
    fn graded(&self) -> bool {
        self.t0.max.is_finite() && self.t0.p999.is_finite()
    }
}

struct DeepRec {
    fam: String,
    lc: String,
    h: f64,
    place: String,
    variant: String,
    reference: f64,
    step: f64,
    raw: f64,
    cond: f64,
}

fn accept(g: &[f64; 5], t: &[f64; 5]) -> bool {
    g.iter().zip(t).all(|(a, b)| a.is_finite() && a <= b)
}

// ------------------------------------------------------------------ families

fn hook_settings() -> SolveSettings {
    crate::hookcase::settings()
}

fn shaft_settings() -> SolveSettings {
    SolveSettings { e0: crate::shaftcase::E0, nu: 0.3, tol: 1e-8, max_iter: 4000, ..Default::default() }
}

fn dense_of(ents: &[u32], e: u32) -> u32 {
    ents.iter().position(|&x| x == e).expect("entity not in the tessellation") as u32
}

/// The faces with a triangle whose centroid satisfies `pick`.
fn faces_where(p: &Part, pick: impl Fn([f64; 3]) -> bool) -> Vec<u32> {
    let mut v: Vec<u32> = p.mesh.tris.iter().zip(&p.face).filter(|(t, _)| pick(centroid(t))).map(|(_, &f)| f).collect();
    v.sort_unstable();
    v.dedup();
    v
}

/// Implementation note 6: the synthetic round cantilever.
fn cantilever() -> Family {
    let (r, len, m) = (5.0f64, 60.0f64, 1000.0f64);
    let bar = |nt: usize, step: Option<f64>| -> Part {
        let n = step.map_or(1, |s| (len / s).round() as usize);
        let prof: Vec<(f64, f64)> = (0..=n).map(|i| (len * i as f64 / n as f64, r)).collect();
        revolve(&prof, &vec![1; n], (0, 2), nt)
    };
    Family {
        tag: "cantilever".into(),
        t0: bar(72, Some(0.5)),
        stls: vec![("S5".into(), bar(72, None)), ("S15".into(), bar(24, None)), ("S30".into(), bar(12, None))],
        fixed: vec![0],
        load: vec![2],
        scope: Box::new(|f, c| f == 1 && c[0] > 18.0 && c[0] < 39.0),
        vm: false,
        s: shaft_settings(),
        lcs: vec![Lc { name: "M", kind: BcKind::Moment([0.0, 0.0, -m]), reference: 4.0 * m / (PI * r.powi(3)) }],
    }
}

fn shaft_family(id: &str) -> Option<Family> {
    use crate::axiref::Shaft;
    use crate::shaftcase::{reference, ShaftCase};
    let (tag, step, shaft, loads): (String, String, Shaft, Vec<(&'static str, ShaftLoad)>) = match id {
        "T7real" => ("t7real".into(), "roundbarwithstep.step".into(), Shaft { rb: 6.0, rs: 3.0, rf: 1.0, zs: 30.0, len: 60.0 }, vec![("LC1", ShaftLoad::Axial(1000.0)), ("LC2", ShaftLoad::Shear(50.0)), ("LC3", ShaftLoad::Torque(1000.0))]),
        s if s.starts_with("T8r") => {
            let rf: f64 = s[3..].parse().ok()?;
            (format!("t8r{}", &s[3..]), format!("target/stressbench-geom/t8_r{}.step", &s[3..]), Shaft { rb: 7.5, rs: 5.0, rf, zs: 20.0, len: 50.0 }, vec![("tension", ShaftLoad::Axial(1000.0)), ("bending", ShaftLoad::Moment(10000.0))])
        }
        _ => return None,
    };
    let (t0, _, stls) = tess(&tag, &step)?;
    let ff = face_by_geometry(&t0, |c| (shaft.zs + 0.02 * shaft.rf..=shaft.zs + 0.98 * shaft.rf).contains(&c[0]));
    let len = shaft.len;
    let case = ShaftCase { id: id.into(), shaft, part: t0.clone(), fillet_face: ff, nu: 0.3, loads: loads.clone() };
    let lcs = loads
        .iter()
        .map(|&(name, load)| {
            let rf = reference(&case, load, 3);
            println!("  {id} {name}: reference σ₁ {:.3} (GCI {:.3} %)", rf.s1, rf.gci_pct);
            Lc { name, kind: shaft_kind(load), reference: rf.s1 }
        })
        .collect();
    Some(Family {
        tag: id.into(),
        fixed: faces_where(&t0, |c| c[0] <= 1e-3),
        load: faces_where(&t0, |c| c[0] >= len - 1e-3),
        t0,
        stls,
        scope: Box::new(move |f, _| f == ff),
        vm: false,
        s: shaft_settings(),
        lcs,
    })
}

/// `shaftcase::bcs_for`'s load mapping.
fn shaft_kind(load: ShaftLoad) -> BcKind {
    match load {
        ShaftLoad::Axial(f) => BcKind::Force([f, 0.0, 0.0]),
        ShaftLoad::Shear(f) => BcKind::Force([0.0, f, 0.0]),
        ShaftLoad::Torque(t) => BcKind::Moment([t, 0.0, 0.0]),
        ShaftLoad::Moment(m) => BcKind::Moment([0.0, 0.0, -m]),
    }
}

/// A notched shaft (groove, U-notch, V-notch, the new part) with its
/// axisymmetric reference; faces by entity id, or by geometry for `None`.
fn notched<G: crate::axiref::AxiPart>(tag: &str, step: &str, geom: &G, r: f64, ents: Option<(u32, u32, &[u32])>) -> Option<Family> {
    use crate::hookcase::{E_STEEL, NU};
    let (t0, table, stls) = tess(tag, step)?;
    let (fixed, load, notch) = match ents {
        Some((f, l, n)) => (vec![dense_of(&table, f)], vec![dense_of(&table, l)], n.iter().map(|&e| dense_of(&table, e)).collect::<Vec<u32>>()),
        None => {
            let (_, hi) = t0.mesh.bounds()?;
            let zg = 25.0;
            (
                faces_where(&t0, |c| c[0] <= 1e-3),
                faces_where(&t0, |c| c[0] >= hi[0] - 1e-3),
                faces_where(&t0, |c| (c[0] - zg).abs() < 0.3 && (c[1] * c[1] + c[2] * c[2]).sqrt() < r - 0.05),
            )
        }
    };
    println!("  {tag}: fixed faces {fixed:?}, load {load:?}, notch {notch:?}");
    let loads = [("LC1", ShaftLoad::Shear(100.0)), ("LC2", ShaftLoad::Axial(100.0 * PI * r * r)), ("LC3", ShaftLoad::Torque(5000.0))];
    let lcs = loads
        .iter()
        .map(|&(name, l)| {
            let rf = groove_ladder(geom, l, E_STEEL, NU, 3, &[[0.0, 45.0], [4.0, 45.0]]);
            println!("  {tag} {name}: reference vM {:.3} (GCI {:.3} %)", rf.vm.best(), 100.0 * rf.vm.uncertainty());
            Lc { name, kind: shaft_kind(l), reference: rf.vm.best() }
        })
        .collect();
    Some(Family { tag: tag.into(), t0, stls, fixed, load, scope: Box::new(move |f, _| notch.contains(&f)), vm: true, s: hook_settings(), lcs })
}

fn hook() -> Option<Family> {
    use crate::hookcase::{ansys_reference, FIXED_ENT, FORCE, LOAD_ENT, SCOPE_ENTS};
    let (t0, table, stls) = tess("hook", "CNCKTestHook.step")?;
    let scope: Vec<u32> = SCOPE_ENTS.iter().map(|&e| dense_of(&table, e)).collect();
    Some(Family {
        tag: "hook".into(),
        fixed: vec![dense_of(&table, FIXED_ENT)],
        load: vec![dense_of(&table, LOAD_ENT)],
        t0,
        stls,
        scope: Box::new(move |f, _| scope.contains(&f)),
        vm: true,
        s: hook_settings(),
        lcs: vec![Lc { name: "Ansys", kind: BcKind::Force([0.0, -FORCE, 0.0]), reference: ansys_reference().0 }],
    })
}

/// Stage B's real exports replace a family's variants: each STL read the way
/// the app reads it, its CAD faces by proximity to T0 (dec. 7).
fn with_exports(mut fam: Family, files: &[&str]) -> Family {
    fam.stls = files
        .iter()
        .filter_map(|f| {
            let bytes = std::fs::read(root().join(f)).map_err(|e| eprintln!("{f}: {e}")).ok()?;
            let mesh = TriMesh::from_stl(&bytes).ok()?;
            let t = Instant::now();
            let face = crate::s28stl::faces_by_proximity(&mesh, &fam.t0);
            println!("  {f}: {} triangles, faces by proximity in {:.1} s", mesh.tris.len(), t.elapsed().as_secs_f64());
            let name = std::path::Path::new(f).file_name().unwrap().to_string_lossy().to_string();
            Some((name, Part { mesh, face }))
        })
        .collect();
    fam.tag = format!("{}·exports", fam.tag);
    fam
}

fn family(name: &str) -> Vec<Family> {
    use s28::{GR_FIXED, GR_LOAD, GR_NOTCH, UNOTCH, UN_FIXED, UN_LOAD, UN_NOTCH, VNOTCH, VN_FIXED, VN_LOAD, VN_NOTCH};
    let groove = || notched("groove", "shaftWithGroove.step", &GROOVE, GROOVE.r, Some((GR_FIXED, GR_LOAD, &GR_NOTCH[..])));
    match name {
        "cant" => vec![cantilever()],
        "t7" => shaft_family("T7real").into_iter().collect(),
        "t8" => ["T8r0.5", "T8r1", "T8r2"].iter().filter_map(|id| shaft_family(id)).collect(),
        "groove" => groove().into_iter().collect(),
        "hook" => hook().into_iter().collect(),
        "unotch" => notched("unotch", "target/stressbench-geom/unotch.step", &UNOTCH, UNOTCH.r, Some((UN_FIXED, UN_LOAD, &UN_NOTCH[..]))).into_iter().collect(),
        "vnotch" => notched("vnotch", "target/stressbench-geom/vnotch.step", &VNOTCH, VNOTCH.r, Some((VN_FIXED, VN_LOAD, &VN_NOTCH[..]))).into_iter().collect(),
        "exports" => {
            let mut v = Vec::new();
            if let Some(g) = groove() {
                v.push(with_exports(g, &["testparts/roudnbarwithnotchcoarse.stl", "testparts/roundbarwithnotch_medium.stl", "testparts/roundBarWithNotch.stl"]));
            }
            if let Some(hk) = hook() {
                v.push(with_exports(hk, &["hook5 v3.stl", "testparts/CNCKTestHook_coarse.stl", "testparts/CNCKTestHook_fine.stl"]));
            }
            let un2 = UNotch { r: 6.0, rg: 0.2, depth: 2.0, zg: 25.0, len: 50.0 };
            if let Some(n) = notched("unotch2", "testparts/shaftWithGroove (1).step", &un2, 6.0, None) {
                v.push(with_exports(n, &["testparts/shaftWithGroove (1).stl"]));
            }
            v
        }
        other => {
            eprintln!("unknown family {other}");
            Vec::new()
        }
    }
}

// ------------------------------------------------------------------- the run

/// Tessellation statistics of every variant (whole mesh).
fn tess_table(md: &mut String, fam: &Family) {
    md.push_str(&format!(
        "\n#### {}: tessellations\n\n| variant | triangles | longest edge mm | aspect p50 / p99 / max | θ max ° | open / non-manifold | volume vs T0 % |\n|---|---|---|---|---|---|---|\n",
        fam.tag
    ));
    let v0 = crate::geom::signed_volume(&fam.t0.mesh);
    for (name, p) in std::iter::once(("T0".to_string(), &fam.t0)).chain(fam.stls.iter().map(|(n, p)| (n.clone(), p))) {
        let q = sh::mesh_quality(&p.mesh.tris, 1.0);
        md.push_str(&format!(
            "| {name} | {} | {:.2} | {:.2} / {:.1} / {:.0} | {:.1} | {} / {} | {:+.3} |\n",
            p.mesh.tris.len(),
            q.edge_h_max,
            q.aspect_p50,
            q.aspect_p99,
            q.aspect_max,
            q.theta_max,
            q.open_edges,
            q.nonmanifold_edges,
            pct(crate::geom::signed_volume(&p.mesh), v0)
        ));
    }
}

/// One family, all load cases, h and placements.
fn run_family(fam: &Family, hs: &[f64], places: &[(&str, Option<[f64; 3]>)], deep_on: bool, recs: &mut Vec<Rec>, deeps: &mut Vec<DeepRec>) {
    let opts = ShellOpts::new(fam.s.e0, fam.s.nu, None);
    let t0imp = Import::new(&fam.t0, true);
    let t0face = t0imp.work_face();
    let stl_imps: Vec<(String, Import)> = fam.stls.iter().map(|(n, p)| (n.clone(), Import::new(p, false))).collect();
    let (lo0, _) = fam.t0.mesh.bounds().expect("empty");
    for lc in &fam.lcs {
        for &h in hs {
            for &(place, off) in places {
                let origin = off.map(|d| [lo0[0] - d[0] * h, lo0[1] - d[1] * h, lo0[2] - d[2] * h]);
                // T0.
                let bcs0 = bcs_on(&t0face, fam, lc);
                let sv0 = solve(&t0imp.work, &bcs0, h, origin, &fam.s, fam.vm);
                let at0 = click(&sv0, &t0imp, fam, &opts);
                let plan0 = submodel::plan(&sv0.pg, at0, 8, 4).expect("plan");
                let wpar0: Vec<u32> = t0imp.wpar.clone();
                let r0 = read_arm(&Arm { els: &t0imp.work.tris, par: &wpar0, imp: &t0imp }, &sv0, fam, &plan0, &opts);
                let d0 = if deep_on { deep(&sv0, &t0imp.work, &t0face, &bcs0, at0, &fam.s, fam.vm).0 } else { f64::NAN };
                println!(
                    "  {} {} h={h} {place} T0: {} iters {:.1} s; chip {:+.1} %, chipS {:+.1} %, card {:+.1} %, deep {:+.1} %",
                    fam.tag,
                    lc.name,
                    sv0.iters,
                    sv0.secs,
                    pct(r0[0].max, lc.reference),
                    pct(r0[1].max, lc.reference),
                    pct(r0[2].max, lc.reference),
                    pct(d0, lc.reference)
                );
                if !sv0.converged {
                    eprintln!("    T0 solve did not converge");
                }
                for (k, rd) in READERS.iter().enumerate() {
                    recs.push(Rec { fam: fam.tag.clone(), lc: lc.name.into(), h, place: place.into(), variant: "T0".into(), arm: "T0".into(), reader: rd, reference: lc.reference, r: r0[k].clone(), t0: r0[k].clone() });
                }
                for (vname, imp) in &stl_imps {
                    let wface = imp.work_face();
                    let bcs = bcs_on(&wface, fam, lc);
                    let sv = solve(&imp.work, &bcs, h, origin, &fam.s, fam.vm);
                    let at = click(&sv, imp, fam, &opts);
                    let plan = submodel::plan(&sv.pg, at, 8, 4).expect("plan");
                    let (ce, cp) = sh::condition(&imp.orig, sv.pg.h);
                    let (se, sp) = sh::condition_sliced(&imp.orig, sv.pg.h);
                    let arms: [(&str, &[[f32; 9]], &[u32]); 3] = [("raw", &imp.work.tris, &imp.wpar), ("cond", &ce, &cp), ("sliced", &se, &sp)];
                    let mut line = format!("  {} {} h={h} {place} {vname}: {} iters {:.1} s, click Δ {:.2} mm;", fam.tag, lc.name, sv.iters, sv.secs, (0..3).map(|d| (at[d] - at0[d]).powi(2)).sum::<f64>().sqrt());
                    for (aname, els, par) in arms {
                        let rr = read_arm(&Arm { els, par, imp }, &sv, fam, &plan, &opts);
                        for (k, rd) in READERS.iter().enumerate() {
                            let rec = Rec { fam: fam.tag.clone(), lc: lc.name.into(), h, place: place.into(), variant: vname.clone(), arm: aname.into(), reader: rd, reference: lc.reference, r: rr[k].clone(), t0: r0[k].clone() };
                            if k != 1 {
                                let (a, b) = rec.d();
                                line.push_str(&format!(" {aname}/{rd} {a:+.1}/{b:+.1}"));
                            }
                            recs.push(rec);
                        }
                    }
                    // EXPLORATORY (added after stage A, never graded or fitted):
                    // T0's own elements read on this STL solve, in its box.
                    // T0x − T0 is the solve's share of a Δ (another
                    // voxelization of other facets); arm − T0x the element
                    // mesh's, on one field.
                    let rx = read_arm(&Arm { els: &t0imp.work.tris, par: &wpar0, imp: &t0imp }, &sv, fam, &plan, &opts);
                    for (k, rd) in READERS.iter().enumerate() {
                        recs.push(Rec { fam: fam.tag.clone(), lc: lc.name.into(), h, place: place.into(), variant: vname.clone(), arm: "T0x".into(), reader: rd, reference: lc.reference, r: rx[k].clone(), t0: r0[k].clone() });
                    }
                    let dx = 100.0 * (rx[0].max - r0[0].max) / lc.reference;
                    println!("{line} | T0x/chip {dx:+.1}");
                    if !sv.converged {
                        eprintln!("    {vname} solve did not converge");
                    }
                    if deep_on {
                        let (raw, _) = deep(&sv, &imp.work, &imp.work_patch(), &bcs, at, &fam.s, fam.vm);
                        let cmesh = TriMesh::from_triangles(ce.clone());
                        let cface: Vec<u32> = cp.iter().map(|&q| imp.orig_face[q as usize]).collect();
                        let cpatch: Vec<u32> = cp.iter().map(|&q| imp.orig_patch[q as usize]).collect();
                        let cbcs = bcs_on(&cface, fam, lc);
                        let (cond, _) = deep(&sv, &cmesh, &cpatch, &cbcs, at, &fam.s, fam.vm);
                        println!("    deep: STEP {:+.1} %, raw {:+.1} %, cond {:+.1} %", pct(d0, lc.reference), pct(raw, lc.reference), pct(cond, lc.reference));
                        deeps.push(DeepRec { fam: fam.tag.clone(), lc: lc.name.into(), h, place: place.into(), variant: vname.clone(), reference: lc.reference, step: d0, raw, cond });
                    }
                }
            }
        }
    }
}

fn cell(r: &Rec) -> String {
    if r.arm == "T0" {
        format!("{:+.1} / {:+.1}", pct(r.r.max, r.reference), pct(r.r.p999, r.reference))
    } else {
        let (a, b) = r.d();
        let s = format!("{a:+.1} / {b:+.1}");
        if r.pass() {
            s
        } else {
            format!("**{s}**")
        }
    }
}

fn gate_str(g: &[f64; 5]) -> String {
    format!("{:.3} · {:.1} · {:.1} · {:.4} · {:.0}", g[0], g[1], g[2], g[3], g[4])
}

/// Per family: T0's error vs the reference, every arm's Δ vs T0 (points,
/// max / p99.9), and the gate statistics of the reading regions.
fn table(md: &mut String, recs: &[Rec], gate: Option<&[f64; 5]>) {
    // Records arrive as: per (part, LC, h, place) the three T0 readers, then
    // per variant the three arms' three readers, in that order.
    let mut fam_now = String::new();
    for row in recs.chunks(3) {
        let r = &row[0];
        if r.fam != fam_now {
            fam_now = r.fam.clone();
            md.push_str(&format!(
                "\n#### {}\n\nT0 rows: error % vs the reference (max / 99.9th). Arm rows: Δ vs T0 in points of the reference (max / 99.9th), **bold** outside ±{PASS_PTS}. Gate statistics ({}) over the chip / card regions{}.\n\n| LC | h | place | variant | arm | chip | chipS | card | gate stats, chip region | gate stats, card region |\n|---|---|---|---|---|---|---|---|---|---|\n",
                r.fam,
                GATE_STATS.join(" · "),
                if gate.is_some() { "; ✓ = the frozen gate accepts" } else { "" }
            ));
        }
        let acc = |g: &[f64; 5]| match gate {
            Some(t) if r.arm != "T0" => if accept(g, t) { " ✓" } else { " ✗" },
            _ => "",
        };
        md.push_str(&format!(
            "| {} | {} | {} | {} | {} | {} | {} | {} | {}{} | {}{} |\n",
            r.lc,
            r.h,
            r.place,
            r.variant,
            r.arm,
            cell(&row[0]),
            cell(&row[1]),
            cell(&row[2]),
            gate_str(&row[0].r.gate()),
            acc(&row[0].r.gate()),
            gate_str(&row[2].r.gate()),
            acc(&row[2].r.gate())
        ));
    }
}

/// Implementation note 4: the exhaustive fit.
fn fit(cond: &[&Rec]) -> ([f64; 5], usize, usize, usize) {
    let n = cond.len();
    let words = n.div_ceil(64);
    let stats: Vec<[f64; 5]> = cond.iter().map(|r| r.r.gate()).collect();
    let pass: Vec<bool> = cond.iter().map(|r| r.pass()).collect();
    let mut passm = vec![0u64; words];
    let mut failm = vec![0u64; words];
    for i in 0..n {
        if pass[i] {
            passm[i / 64] |= 1 << (i % 64);
        } else {
            failm[i / 64] |= 1 << (i % 64);
        }
    }
    // Candidate thresholds per statistic: just under each failure's value
    // ("accept when s < c"), plus off; loosest first.
    let mut cands: Vec<Vec<f64>> = (0..5)
        .map(|k| {
            let mut v: Vec<f64> = (0..n).filter(|&i| !pass[i] && stats[i][k].is_finite()).map(|i| stats[i][k]).collect();
            v.sort_by(|a, b| b.partial_cmp(a).unwrap());
            v.dedup();
            std::iter::once(f64::INFINITY).chain(v).collect()
        })
        .collect();
    let total: f64 = cands.iter().map(|c| c.len() as f64).product();
    if total > 2e7 {
        for c in cands.iter_mut() {
            if c.len() > 26 {
                let m = c.len() - 1;
                let picked: Vec<f64> = std::iter::once(f64::INFINITY).chain((1..=25).map(|j| c[1 + (j * (m - 1)) / 25])).collect();
                *c = picked;
                c.dedup();
            }
        }
        println!("  fit: candidate grid reduced to {:?}", cands.iter().map(|c| c.len()).collect::<Vec<_>>());
    }
    let masks: Vec<Vec<Vec<u64>>> = (0..5)
        .map(|k| {
            cands[k]
                .iter()
                .map(|&c| {
                    let mut m = vec![0u64; words];
                    for i in 0..n {
                        let s = stats[i][k];
                        if s.is_finite() && (c.is_infinite() || s < c) {
                            m[i / 64] |= 1 << (i % 64);
                        }
                    }
                    m
                })
                .collect()
        })
        .collect();
    let mut best: (usize, Vec<u64>) = (0, vec![0u64; words]);
    let mut acc = vec![vec![0u64; words]; 6];
    acc[0] = vec![u64::MAX; words];
    fn rec(k: usize, masks: &[Vec<Vec<u64>>], acc: &mut Vec<Vec<u64>>, failm: &[u64], passm: &[u64], best: &mut (usize, Vec<u64>)) {
        if k == 5 {
            let cnt: usize = acc[5].iter().zip(passm).map(|(a, p)| (a & p).count_ones() as usize).sum();
            if cnt > best.0 {
                *best = (cnt, acc[5].clone());
            }
            return;
        }
        for m in &masks[k] {
            let next: Vec<u64> = acc[k].iter().zip(m).map(|(a, b)| a & b).collect();
            // Prune: failures already all excluded is not required yet, but
            // nothing tighter can admit more passes than this.
            let ub: usize = next.iter().zip(passm).map(|(a, p)| (a & p).count_ones() as usize).sum();
            if ub <= best.0 {
                continue;
            }
            if k == 4 && next.iter().zip(failm).any(|(a, f)| a & f != 0) {
                continue;
            }
            acc[k + 1] = next;
            rec(k + 1, masks, acc, failm, passm, best);
        }
    }
    rec(0, &masks, &mut acc, &failm, &passm, &mut best);
    // Tighten to the worst value among the accepted readings.
    let mut t = [f64::NEG_INFINITY; 5];
    for i in 0..n {
        if best.1[i / 64] >> (i % 64) & 1 == 1 {
            for k in 0..5 {
                t[k] = t[k].max(stats[i][k]);
            }
        }
    }
    (t, best.0, pass.iter().filter(|&&p| p).count(), pass.iter().filter(|&&p| !p).count())
}

/// Acceptance and pass counts by a grouping key.
fn rates(md: &mut String, title: &str, recs: &[&Rec], gate: &[f64; 5], key: impl Fn(&Rec) -> String) {
    let mut keys: Vec<String> = recs.iter().map(|r| key(r)).collect();
    keys.sort();
    keys.dedup();
    md.push_str(&format!("\n{title}\n\n| group | readings | accepted | accepted and pass | accepted and FAIL | not accepted: pass / fail |\n|---|---|---|---|---|---|\n"));
    for k in keys {
        let g: Vec<&&Rec> = recs.iter().filter(|r| key(r) == k).collect();
        let acc: Vec<&&&Rec> = g.iter().filter(|r| accept(&r.r.gate(), gate)).collect();
        let ap = acc.iter().filter(|r| r.pass()).count();
        let na: Vec<&&&Rec> = g.iter().filter(|r| !accept(&r.r.gate(), gate)).collect();
        md.push_str(&format!(
            "| {k} | {} | {} ({:.0} %) | {ap} | {} | {} / {} |\n",
            g.len(),
            acc.len(),
            100.0 * acc.len() as f64 / g.len().max(1) as f64,
            if acc.len() - ap > 0 { format!("**{}**", acc.len() - ap) } else { "0".into() },
            na.iter().filter(|r| r.pass()).count(),
            na.iter().filter(|r| !r.pass()).count()
        ));
    }
}

fn deep_table(md: &mut String, deeps: &[DeepRec]) {
    if deeps.is_empty() {
        return;
    }
    md.push_str("\n### Deep-probe arm (dec. 8, report only)\n\nA1eq's deepest reading, error % vs the reference; Δ = STL − STEP in points.\n\n| part | LC | h | place | variant | STEP | raw STL | Δ raw | conditioned | Δ cond |\n|---|---|---|---|---|---|---|---|---|---|\n");
    for d in deeps {
        let e = |v: f64| pct(v, d.reference);
        md.push_str(&format!(
            "| {} | {} | {} | {} | {} | {:+.1} | {:+.1} | {:+.1} | {:+.1} | {:+.1} |\n",
            d.fam,
            d.lc,
            d.h,
            d.place,
            d.variant,
            e(d.step),
            e(d.raw),
            e(d.raw) - e(d.step),
            e(d.cond),
            e(d.cond) - e(d.step)
        ));
    }
}

fn save_tsv(path: &str, recs: &[Rec]) {
    let mut s = String::from("fam\tlc\th\tplace\tvariant\tarm\treader\tref\tmax\tp999\tn\tt0max\tt0p999\tdmax\tdp999\tpass\tq1\taspect_p50\taspect_p99\taspect_max\taspect_over\ttheta_p95\ttheta_max\tsag_p95\tsag_max\topen\tnonmanifold\tcrease\tedge_h_min\tedge_h_max\n");
    for r in recs {
        let (a, b) = r.d();
        let (e, f) = (&r.r.q_el, &r.r.q_fac);
        s.push_str(&format!(
            "{}\t{}\t{}\t{}\t{}\t{}\t{}\t{:.6}\t{:.6}\t{:.6}\t{}\t{:.6}\t{:.6}\t{:.4}\t{:.4}\t{}\t{:.5}\t{:.4}\t{:.4}\t{:.4}\t{:.5}\t{:.4}\t{:.4}\t{:.6}\t{:.6}\t{}\t{}\t{}\t{:.4}\t{:.4}\n",
            r.fam, r.lc, r.h, r.place, r.variant, r.arm, r.reader, r.reference, r.r.max, r.r.p999, r.r.n, r.t0.max, r.t0.p999, a, b, r.pass() as u8,
            e.q1_in_window, e.aspect_p50, e.aspect_p99, e.aspect_max, e.aspect_over_max, f.theta_p95, f.theta_max, f.sag_h_p95, f.sag_h_max, f.open_edges, f.nonmanifold_edges, f.crease_edges, e.edge_h_min, e.edge_h_max
        ));
    }
    let p = root().join(path);
    std::fs::create_dir_all(p.parent().unwrap()).ok();
    std::fs::write(&p, s).expect("write tsv");
    println!("wrote {path}");
}

/// `stressbench s29 --stage A|B [--fam ..] [--h 0.5,0.25] [--no-deep]`.
/// EXPLORATORY (after stage A): each Δ split into the solve's share
/// (T0x − T0: T0's elements on the STL field vs on their own) and the element
/// mesh's (arm − T0x: two element meshes on one field), points of the
/// reference, chip and card max. Median [min … max] per part and variant.
fn decomposition(md: &mut String, recs: &[Rec]) {
    let find = |r: &Rec, arm: &str| recs.iter().find(|x| x.arm == arm && x.fam == r.fam && x.lc == r.lc && x.h == r.h && x.place == r.place && x.variant == r.variant && x.reader == r.reader);
    let mut keys: Vec<(String, String)> = Vec::new();
    for r in recs.iter().filter(|r| r.arm == "T0x") {
        let k = (r.fam.clone(), r.variant.clone());
        if !keys.contains(&k) {
            keys.push(k);
        }
    }
    if keys.is_empty() {
        return;
    }
    let span = |mut v: Vec<f64>| -> String {
        v.retain(|x| x.is_finite());
        if v.is_empty() {
            return "—".into();
        }
        v.sort_by(|a, b| a.partial_cmp(b).unwrap());
        format!("{:+.1} [{:+.1} … {:+.1}]", v[v.len() / 2], v[0], v[v.len() - 1])
    };
    md.push_str("\n### Where a Δ comes from (exploratory, added after stage A; not pre-registered)\n\nT0x = T0's own working-mesh elements read on the STL solve's field, in the STL solve's box. **Solve** = T0x − T0: the same elements on another voxelization of other facets. **Mesh** = arm − T0x: two element meshes on one field. Points of the reference, max of the chip and card readers, median [min … max] over load cases and h.\n\n| part | variant | solve | mesh: raw | mesh: cond | mesh: sliced |\n|---|---|---|---|---|---|\n");
    for (fam, var) in keys {
        let base: Vec<&Rec> = recs.iter().filter(|r| r.arm == "T0x" && r.fam == fam && r.variant == var && r.reader != "chipS").collect();
        let solve: Vec<f64> = base.iter().map(|r| 100.0 * (r.r.max - r.t0.max) / r.reference).collect();
        let mesh = |arm: &str| -> Vec<f64> { base.iter().filter_map(|x| find(x, arm).map(|a| 100.0 * (a.r.max - x.r.max) / x.reference)).collect() };
        md.push_str(&format!("| {fam} | {var} | {} | {} | {} | {} |\n", span(solve), span(mesh("raw")), span(mesh("cond")), span(mesh("sliced"))));
    }
}

pub fn run(rows: &mut Rows, md: &mut String, stage: &str, fams: &[String], hs: &[f64], deep_on: bool, tsv: &str) {
    let t_all = Instant::now();
    let places: Vec<(&str, Option<[f64; 3]>)> = if stage == "B" { std::iter::once(("app", None)).chain(OFFSETS_B.iter().map(|(k, d)| (*k, Some(*d)))).collect() } else { vec![("app", None)] };
    md.push_str(&format!(
        "\n## §29 stage {stage}: the surface shell on STL imports\n\nh = {hs:?}, placements {:?}. Arms: raw (STL working mesh), cond (dec. 3, graded), sliced (dec. 9, reported), each against T0 (STEP, meshStep auto).\n",
        places.iter().map(|p| p.0).collect::<Vec<_>>()
    ));
    let (mut recs, mut deeps) = (Vec::new(), Vec::new());
    for name in fams {
        for fam in family(name) {
            tess_table(md, &fam);
            run_family(&fam, hs, &places, deep_on, &mut recs, &mut deeps);
        }
    }
    save_tsv(tsv, &recs);
    md.push_str("\n### Readings\n");
    table(md, &recs, GATE.as_ref());
    let graded = |arm: &str| -> Vec<&Rec> { recs.iter().filter(|r| r.arm == arm && r.graded()).collect() };
    let cond = graded("cond");
    // Raw and sliced against P1's band, reported.
    md.push_str("\n### P1's band on every arm (no gate)\n\n| arm | readings | within ±3 points (max and 99.9th) | worst Δ max | worst Δ 99.9th | reads nothing |\n|---|---|---|---|---|---|\n");
    for arm in ARMS {
        let g = graded(arm);
        let worst = |f: &dyn Fn(&Rec) -> f64| g.iter().map(|r| f(r)).filter(|x| x.is_finite()).fold(0.0f64, |m, x| if x.abs() > m.abs() { x } else { m });
        md.push_str(&format!(
            "| {arm} | {} | {} | {:+.1} | {:+.1} | {} |\n",
            g.len(),
            g.iter().filter(|r| r.pass()).count(),
            worst(&|r| r.d().0),
            worst(&|r| r.d().1),
            g.iter().filter(|r| !r.r.max.is_finite()).count()
        ));
        rows.i(&format!("s29.{stage}.{arm}.pass_frac"), g.iter().filter(|r| r.pass()).count() as f64 / g.len().max(1) as f64);
    }
    if stage == "A" {
        let (t, acc, np, nf) = fit(&cond);
        md.push_str(&format!(
            "\n### Gate fit (implementation note 4) on the {} graded cond readings ({np} pass, {nf} fail)\n\nThresholds after tightening: {}. Accepts {acc} of {np} passing readings and none of the failing ones.\n",
            cond.len(),
            GATE_STATS.iter().zip(t).map(|(s, v)| format!("{s} ≤ {v:.4}")).collect::<Vec<_>>().join(", ")
        ));
        println!("  FIT: {t:?} accepts {acc}/{np} passes, 0/{nf} failures");
        for (k, v) in t.iter().enumerate() {
            rows.i(&format!("s29.A.gate.{k}"), *v);
        }
        rates(md, "**The fitted gate on the seen set, cond arm, by variant:**", &cond, &t, |r| r.variant.clone());
        rates(md, "**By part and reader:**", &cond, &t, |r| format!("{} {}", r.fam, r.reader));
        rates(md, "**Sliced arm under the same thresholds (information):**", &graded("sliced"), &t, |r| r.variant.clone());
        md.push_str("\n**Failing cond readings and the statistic that rejects each:**\n\n| part | LC | h | variant | reader | Δ max / 99.9th | gate stats | rejected by |\n|---|---|---|---|---|---|---|---|\n");
        for r in cond.iter().filter(|r| !r.pass()) {
            let g = r.r.gate();
            let by: Vec<&str> = (0..5).filter(|&k| !(g[k].is_finite() && g[k] <= t[k])).map(|k| GATE_STATS[k]).collect();
            let (a, b) = r.d();
            md.push_str(&format!("| {} | {} | {} | {} | {} | {a:+.1} / {b:+.1} | {} | {} |\n", r.fam, r.lc, r.h, r.variant, r.reader, gate_str(&g), by.join(", ")));
        }
    } else if let Some(t) = GATE {
        let acc: Vec<&&Rec> = cond.iter().filter(|r| accept(&r.r.gate(), &t)).collect();
        let bad: Vec<&&&Rec> = acc.iter().filter(|r| !r.pass()).collect();
        let worst = acc.iter().map(|r| r.d()).fold((0.0f64, 0.0f64), |m, (a, b)| (if a.abs() > m.0.abs() { a } else { m.0 }, if b.abs() > m.1.abs() { b } else { m.1 }));
        md.push_str(&format!(
            "\n### P1 (held-out, frozen gate)\n\n**{}**: {} of {} graded cond readings accepted; {} accepted readings outside ±{PASS_PTS} points. Worst accepted Δ: max {:+.2}, 99.9th {:+.2} points.\n",
            if acc.is_empty() { "VACUOUS (the gate accepts no reading)" } else if bad.is_empty() { "PASS" } else { "FAIL" },
            acc.len(),
            cond.len(),
            bad.len(),
            worst.0,
            worst.1
        ));
        rows.i(&format!("s29.B.p1_pass"), if bad.is_empty() { 1.0 } else { 0.0 });
        for r in &bad {
            let (a, b) = r.d();
            md.push_str(&format!("* accepted and outside: {} {} h {} {} {} {}: {a:+.1} / {b:+.1}\n", r.fam, r.lc, r.h, r.place, r.variant, r.reader));
        }
        rates(md, "**Acceptance, cond arm, by variant:**", &cond, &t, |r| r.variant.clone());
        rates(md, "**By part and reader:**", &cond, &t, |r| format!("{} {}", r.fam, r.reader));
        rates(md, "**Sliced arm under the frozen gate (information):**", &graded("sliced"), &t, |r| r.variant.clone());
    } else {
        md.push_str("\n**No frozen gate in this build (`s29::GATE` is None): P1 not evaluated.**\n");
    }
    decomposition(md, &recs);
    deep_table(md, &deeps);
    md.push_str(&format!("\n{} readings, {:.0} s.\n", recs.len(), t_all.elapsed().as_secs_f64()));
}

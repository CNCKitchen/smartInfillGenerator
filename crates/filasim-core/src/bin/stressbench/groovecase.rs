// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 Stefan Hermann (CNC Kitchen) <stefan@cnckitchen.com>

//! **Ansys grooved-shaft study** (Stefan, 2026-10-05, `convergenceStudy.pdf`)
//! recreated on the voxel solver: `shaftWithGroove.step`, a Ø12 × 50 mm shaft
//! along x with a semicircular groove of radius 0.5 mm centred on the surface
//! at x = 25 (root Ø11), solid structural steel (E = 200 GPa, ν = 0.3). Fixed
//! Support on the x = 0 face (STEP entity 54); three separate load cases on
//! the x = 50 face (entity 56): LC1 100 N transverse force +Y, LC2 −100 MPa
//! pressure (a 100 MPa pull = 11 309.7 N), LC3 5000 N·mm torque about x.
//! Scored: max von Mises and σ₁ over the groove torus (entity 55).
//!
//! The reference is the in-house axisymmetric-harmonic Q9 ladder
//! ([`crate::axiref::Groove`], exact arcs, Richardson), set beside Stefan's
//! two Ansys meshes. The arms are the hook study's (§11): a ladder at the app
//! grid, the §27 box at the painted hot spot, and sub-cell offsets and
//! rotations through the box. A1eq is FROZEN as committed in §12, so this is
//! its first held-out part.

use crate::axiref::{groove_ladder, Groove, GrooveRef, ShaftLoad};
use crate::geom::{cyl_x, load_krsh, rotate_part, rotate_point, voxelize_aligned, Part, Profile};
use crate::hookcase::{box_at, box_solve, richardson3, solve, u_at, Run, E_STEEL, NU, OFFSETS};
use crate::metrics::{fmt_rich, pct};
use crate::readers::{read, surface_values, working_mesh, Fields};
use crate::render::{self, Canvas, Panel};
use crate::shaftcase::{stat, Stat};
use crate::tsv::Rows;
use filasim_core::attach::{BcKind, BcSpec};
use filasim_core::surfshell::ShellOpts;
use filasim_core::VoxelGrid;
use std::f64::consts::PI;
use std::time::Instant;

pub const GROOVE: Groove = Groove { r: 6.0, rg: 0.5, zg: 25.0, len: 50.0 };
const R_ROOT: f64 = 5.5;
const FIXED_ENT: u32 = 54;
const LOAD_ENT: u32 = 56;
const GROOVE_ENT: u32 = 55;
/// Displacement probes (r, z) in the reference frame: on the axis and at
/// r = 4, both 5 mm inboard of the loaded face (clear of its load spreading).
const PROBES: [[f64; 2]; 2] = [[0.0, 45.0], [4.0, 45.0]];

/// Stefan's Ansys meshes (PDF): label, max von Mises LC1..3, max σ₁ LC1..3
/// (MPa, whole body, nodal-averaged).
pub const ANSYS: [(&str, [f64; 3], [f64; 3]); 2] = [
    ("hex, 2 mm", [42.626, 293.85, 57.608], [56.021, 326.5, 33.26]),
    ("tet, 1.5 mm global / 0.2 mm local", [40.978, 289.06, 56.141], [45.487, 319.72, 32.423]),
];

/// Every reader graded on the global field; `BOX_READERS` in the §27 box.
const READERS: [&str; 8] = ["cells", "nearest", "painted", "mapT", "shell", "shellS", "A1u", "A1eq"];
const BOX_READERS: [&str; 7] = ["cells", "painted", "mapT", "shell", "shellS", "A1u", "A1eq"];
const PANELS: [&str; 6] = ["painted", "mapT", "shell", "shellS", "A1u", "A1eq"];
/// Placement arm: global readers, then box readers.
const PLACE_GLOB: [&str; 4] = ["painted", "shellS", "A1u", "A1eq"];
const PLACE_BOX: [&str; 6] = ["cells", "painted", "shell", "shellS", "A1u", "A1eq"];

pub struct Lc {
    pub key: &'static str,
    pub label: &'static str,
    pub load: ShaftLoad,
}

pub fn lcs() -> Vec<Lc> {
    vec![
        Lc { key: "LC1", label: "LC1 bending: 100 N +Y on x = 50", load: ShaftLoad::Shear(100.0) },
        Lc { key: "LC2", label: "LC2 tension: −100 MPa pressure on x = 50 (11 309.7 N)", load: ShaftLoad::Axial(100.0 * PI * 36.0) },
        Lc { key: "LC3", label: "LC3 torsion: 5000 N·mm about x on x = 50", load: ShaftLoad::Torque(5000.0) },
    ]
}

/// Net-section nominal stress at the groove (d = 11): bending σ = 32 M/πd³
/// with M = F·(len − zg), tension σ = 4F/πd², torsion τ = 16T/πd³.
fn nominal(load: ShaftLoad) -> f64 {
    let d = 2.0 * R_ROOT;
    match load {
        ShaftLoad::Shear(f) => 32.0 * f * (GROOVE.len - GROOVE.zg) / (PI * d.powi(3)),
        ShaftLoad::Axial(f) => 4.0 * f / (PI * d * d),
        ShaftLoad::Torque(t) => 16.0 * t / (PI * d.powi(3)),
        ShaftLoad::Moment(m) => 32.0 * m / (PI * d.powi(3)),
    }
}

/// The voxel BC that applies the same load the reference applies: reference
/// θ = 0 is +y (model φ = atan2(z, y)).
fn bc_kind(load: ShaftLoad) -> BcKind {
    match load {
        ShaftLoad::Axial(f) => BcKind::Force([f, 0.0, 0.0]),
        ShaftLoad::Shear(f) => BcKind::Force([0.0, f, 0.0]),
        ShaftLoad::Torque(t) => BcKind::Moment([t, 0.0, 0.0]),
        ShaftLoad::Moment(m) => BcKind::Moment([0.0, 0.0, -m]),
    }
}

fn rotate_kind(k: &BcKind, axis: [f64; 3], ang: f64) -> BcKind {
    match k {
        BcKind::Force(v) => BcKind::Force(rotate_point(*v, axis, ang)),
        BcKind::Moment(v) => BcKind::Moment(rotate_point(*v, axis, ang)),
        other => other.clone(),
    }
}

struct Shaft {
    part: Part,
    fixed: u32,
    load: u32,
    groove: u32,
}

/// The meshStep tessellation, bound by STEP entity id like the app binds its
/// BCs, then checked against the geometry.
fn load_shaft() -> Option<Shaft> {
    load_shaft_named("groove")
}

/// [`load_shaft`] for a named tessellation in `target/stressbench-geom/`
/// (`groove` = meshStep auto, as the app imports it).
fn load_shaft_named(name: &str) -> Option<Shaft> {
    let part = load_krsh(&format!("target/stressbench-geom/{name}.bin"))?;
    let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    let ids: Vec<u32> = std::fs::read_to_string(root.join(format!("target/stressbench-geom/{name}.faces")))
        .ok()?
        .lines()
        .filter_map(|l| l.trim().parse().ok())
        .collect();
    let dense = |ent: u32| ids.iter().position(|&x| x == ent).map(|d| d as u32);
    let s = Shaft { fixed: dense(FIXED_ENT)?, load: dense(LOAD_ENT)?, groove: dense(GROOVE_ENT)?, part };
    let mean_x = |f: u32| {
        let xs: Vec<f64> = (0..s.part.face.len()).filter(|&i| s.part.face[i] == f).map(|i| crate::geom::centroid(&s.part.mesh.tris[i])[0]).collect();
        xs.iter().sum::<f64>() / xs.len().max(1) as f64
    };
    assert!(mean_x(s.fixed).abs() < 1e-3 && (mean_x(s.load) - GROOVE.len).abs() < 1e-3 && (mean_x(s.groove) - GROOVE.zg).abs() < 0.05, "groove.bin faces do not match shaftWithGroove.step");
    Some(s)
}

fn bcs(s: &Shaft, part: &Part, kind: BcKind) -> Vec<BcSpec> {
    let tris_of = |f: u32| -> Vec<u32> { (0..part.face.len() as u32).filter(|&i| part.face[i as usize] == f).collect() };
    vec![BcSpec { kind: BcKind::Fixed, tris: tris_of(s.fixed) }, BcSpec { kind, tris: tris_of(s.load) }]
}

fn groove_tris(s: &Shaft, work: &Part) -> Vec<usize> {
    (0..work.mesh.tris.len()).filter(|&i| work.face[i] == s.groove).collect()
}

/// von Mises and σ₁ readers on one solution, traction-free mask set.
fn fields_pair(grid: &VoxelGrid, u: &[f32], eps: &[f32], part: &Part, bc: &[BcSpec]) -> (Fields, Fields) {
    let mut fv = Fields::new_vm(grid, u, eps, E_STEEL, NU);
    fv.set_free(part, bc);
    let mut fs = Fields::new(grid, u, eps, E_STEEL, NU);
    fs.set_free(part, bc);
    (fv, fs)
}

fn peak(f: &Fields, work: &Part, tris: &[usize], opts: &ShellOpts, m: &str) -> f64 {
    read(m, f, work, tris, opts).iter().map(|x| x.v).filter(|v| v.is_finite()).fold(f64::NAN, f64::max)
}

/// Displacement error (%) at the load case's probe: lateral u_y on the axis
/// (bending), u_x on the axis (tension), tangential u_z at (r = 4, φ = 0)
/// (torsion) — each against the reference's nodal amplitude there.
fn disp_err(f: &Fields, load: ShaftLoad, r: &GrooveRef) -> f64 {
    let (k, comp, amp) = match load {
        ShaftLoad::Shear(_) | ShaftLoad::Moment(_) => (0, 1, 0),
        ShaftLoad::Axial(_) => (0, 0, 1),
        ShaftLoad::Torque(_) => (1, 2, 2),
    };
    let (rz, a) = r.probes[k];
    let u = u_at(f, [rz[1], rz[0], 0.0]).map(|u| u[comp]).unwrap_or(f64::NAN);
    pct(u, a[amp])
}

/// The axisymmetric references, set beside Ansys.
fn references(rows: &mut Rows, md: &mut String, levels: u32) -> Vec<GrooveRef> {
    md.push_str(&format!(
        "\n#### Reference: axisymmetric-harmonic Q9 ladder (exact arcs, levels 0…{levels}, r = 2)\n\nPeak over the groove arc (θ swept for bending). Richardson on the three finest rungs; GCI with Fs = 1.25.\n"
    ));
    let mut out = Vec::new();
    for lc in lcs() {
        let t0 = Instant::now();
        let r = groove_ladder(&GROOVE, lc.load, E_STEEL, NU, levels, &PROBES);
        md.push_str(&format!("\n{} ({:.1} s)\n\n| level | elements | DOF | σ₁ max | von Mises max | σ₁ at (r, z, θ°) |\n|---|---|---|---|---|---|\n", lc.label, t0.elapsed().as_secs_f64()));
        for g in &r.rungs {
            md.push_str(&format!("| {} | {} | {} | {:.4} | {:.4} | ({:.4}, {:.4}, {:.1}) |\n", g.level, g.elems, g.dofs, g.s1, g.seqv, g.at.0, g.at.1, g.at.2.to_degrees()));
        }
        md.push_str(&format!("\nσ₁ {}; von Mises {}\n", fmt_rich(&r.s1), fmt_rich(&r.vm)));
        println!("  ref {}: vm {} | s1 {}", lc.key, fmt_rich(&r.vm), fmt_rich(&r.s1));
        let key = format!("groove.ref.{}", lc.key);
        rows.i(&format!("{key}.vm"), r.vm.best());
        rows.i(&format!("{key}.vm_gci_pct"), 100.0 * r.vm.uncertainty());
        rows.i(&format!("{key}.s1"), r.s1.best());
        rows.i(&format!("{key}.s1_gci_pct"), 100.0 * r.s1.uncertainty());
        rows.i(&format!("{key}.kt_s1"), r.s1.best() / nominal(lc.load));
        out.push(r);
    }
    md.push_str("\n#### Reference vs Ansys (MPa; Ansys error vs the reference in brackets)\n\n| load case | ref von Mises (GCI) | hex 2 mm | tet 1.5 / 0.2 mm | ref σ₁ (GCI) | hex 2 mm | tet 1.5 / 0.2 mm | net nominal | Kt (σ₁) |\n|---|---|---|---|---|---|---|---|---|\n");
    for (k, lc) in lcs().iter().enumerate() {
        let r = &out[k];
        let (v, s) = (r.vm.best(), r.s1.best());
        md.push_str(&format!(
            "| {} | **{v:.3}** (±{:.3} %) | {:.3} ({:+.2}) | {:.3} ({:+.2}) | **{s:.3}** (±{:.3} %) | {:.3} ({:+.2}) | {:.3} ({:+.2}) | {:.3} | {:.3} |\n",
            lc.key,
            100.0 * r.vm.uncertainty(),
            ANSYS[0].1[k],
            pct(ANSYS[0].1[k], v),
            ANSYS[1].1[k],
            pct(ANSYS[1].1[k], v),
            100.0 * r.s1.uncertainty(),
            ANSYS[0].2[k],
            pct(ANSYS[0].2[k], s),
            ANSYS[1].2[k],
            pct(ANSYS[1].2[k], s),
            nominal(lc.load),
            s / nominal(lc.load)
        ));
        for (j, a) in ANSYS.iter().enumerate() {
            rows.i(&format!("groove.ansys{j}.{}.vm_pct", lc.key), pct(a.1[k], v));
            rows.i(&format!("groove.ansys{j}.{}.s1_pct", lc.key), pct(a.2[k], s));
        }
    }
    out
}

/// Unrolled groove chart: u = circumferential arc length at the root radius
/// from the meridian `phi_c`, v = profile arc length from the root (negative
/// toward x = 0). Valid for the UNROTATED part only.
struct Chart {
    prof: Profile,
    s_root: f64,
    phi_c: f64,
}

fn wrap(a: f64) -> f64 {
    let mut a = a;
    while a > PI {
        a -= 2.0 * PI;
    }
    while a < -PI {
        a += 2.0 * PI;
    }
    a
}

impl Chart {
    fn new(phi_c: f64) -> Self {
        let prof = GROOVE.profile();
        let s_root = prof.arclen(GROOVE.zg, R_ROOT);
        Self { prof, s_root, phi_c }
    }
    fn uv(&self, p: [f64; 3]) -> [f64; 2] {
        let (rho, ph) = cyl_x(p);
        [R_ROOT * wrap(ph - self.phi_c), self.prof.arclen(p[0], rho) - self.s_root]
    }
    fn reference(&self, r: &GrooveRef, vm: bool, u: f64, v: f64) -> f64 {
        let th = self.phi_c + u / R_ROOT;
        if vm {
            r.surf.vm(self.s_root + v, th)
        } else {
            r.surf.s1(self.s_root + v, th)
        }
    }
}

fn vert(t: &[f32; 9], k: usize) -> [f64; 3] {
    [t[3 * k] as f64, t[3 * k + 1] as f64, t[3 * k + 2] as f64]
}

/// What a box (or any triangle set) CAN show at best, as % of the global
/// reference peak: (1) the reference maximum across the groove section at
/// every angle its vertices cover (below 0: the click put the box off the
/// true peak); (2) the reference at the vertices themselves (what an exact
/// vertex reader would print). `back` maps a placed point to the part's own
/// frame.
fn cover(r: &GrooveRef, vm: bool, work: &Part, tris: &[usize], back: &dyn Fn([f64; 3]) -> [f64; 3]) -> (f64, f64) {
    let prof = GROOVE.profile();
    let s_lo = prof.arclen(GROOVE.zg - GROOVE.rg, GROOVE.r);
    let s_hi = prof.arclen(GROOVE.zg + GROOVE.rg, GROOVE.r);
    let val = |s: f64, th: f64| if vm { r.surf.vm(s, th) } else { r.surf.s1(s, th) };
    let peak = if vm { r.vm.best() } else { r.s1.best() };
    let (mut sec, mut at) = (f64::MIN, f64::MIN);
    for &i in tris {
        for k in 0..3 {
            let p = back(vert(&work.mesh.tris[i], k));
            let (rho, th) = cyl_x(p);
            at = at.max(val(prof.arclen(p[0], rho), th));
            for j in 0..=40 {
                sec = sec.max(val(s_lo + (s_hi - s_lo) * j as f64 / 40.0, th));
            }
        }
    }
    (pct(sec, peak), pct(at, peak))
}

/// Comparison image on the unrolled groove: the reference and every panel
/// reader on ONE banded colour scale (strips stacked, the meridional axis
/// stretched), a marker at each strip's max, and the section maximum around
/// the circumference per reader beside the reference.
#[allow(clippy::too_many_arguments)]
fn image(f: &Fields, work: &Part, tris: &[usize], opts: &ShellOpts, r: &GrooveRef, vm: bool, path: &std::path::Path, title: &str) {
    let pst = stat(&read("painted", f, work, tris, opts));
    let chart = Chart::new(cyl_x(pst.at).1);
    let mut fmask = vec![false; work.mesh.tris.len()];
    for &i in tris {
        fmask[i] = true;
    }
    // Skip triangles that straddle the unroll seam.
    let keep: Vec<usize> = tris
        .iter()
        .copied()
        .filter(|&i| {
            let q: [[f64; 2]; 3] = std::array::from_fn(|k| chart.uv(vert(&work.mesh.tris[i], k)));
            (q[0][0] - q[1][0]).abs() < PI * R_ROOT && (q[1][0] - q[2][0]).abs() < PI * R_ROOT && (q[0][0] - q[2][0]).abs() < PI * R_ROOT
        })
        .collect();
    let vals: Vec<Vec<[f64; 3]>> = PANELS.iter().map(|m| surface_values(m, f, work, &keep, &fmask, opts)).collect();
    let uv: Vec<[[f64; 2]; 3]> = keep.iter().map(|&i| std::array::from_fn(|k| chart.uv(vert(&work.mesh.tris[i], k)))).collect();
    let (mut u0, mut u1, mut v0, mut v1) = (f64::MAX, f64::MIN, f64::MAX, f64::MIN);
    for q in uv.iter().flatten() {
        u0 = u0.min(q[0]);
        u1 = u1.max(q[0]);
        v0 = v0.min(q[1]);
        v1 = v1.max(q[1]);
    }
    let refpk = if vm { r.vm.best() } else { r.s1.best() };
    let mut all: Vec<f64> = vals.iter().flatten().flatten().copied().filter(|x| x.is_finite()).collect();
    all.sort_by(|a, b| a.partial_cmp(b).unwrap());
    let hi = all.last().copied().unwrap_or(refpk).max(refpk);
    let lo = all.get(all.len() / 50).copied().unwrap_or(0.0).max(0.0).min(0.9 * hi);
    let bands = 12;
    let color = |x: f64| -> [u8; 3] {
        if x.is_finite() {
            render::fea_color((x - lo) / (hi - lo), bands)
        } else {
            render::MASK
        }
    };
    let ph = 90i64;
    let pw = ((ph as f64 * (u1 - u0) / (v1 - v0)) as i64).clamp(760, 1100);
    let n = PANELS.len() as i64 + 1;
    let (top, gap, plot_h) = (40i64, 30i64, 300i64);
    let w = 20 + pw + 130;
    let hgt = top + n * (ph + gap) + plot_h + 70;
    let mut cv = Canvas::new(w as usize, hgt as usize);
    let tscale = if Canvas::text_width(title, 2) <= w - 40 { 2 } else { 1 };
    cv.text(20, 10, title, tscale, render::BLACK);
    let panel = |k: i64| Panel { x0: 20, y0: top + gap + k * (ph + gap) - 14, w: pw, h: ph, u0, u1, v0, v1 };
    // Reference strip, per pixel.
    let p0 = panel(0);
    for y in p0.y0..p0.y0 + p0.h {
        for x in p0.x0..p0.x0 + p0.w {
            let q = p0.world(x as f64 + 0.5, y as f64 + 0.5);
            cv.set(x, y, color(chart.reference(r, vm, q[0], q[1])));
        }
    }
    cv.frame(p0.x0, p0.y0, p0.x0 + p0.w, p0.y0 + p0.h, render::BLACK);
    cv.text(p0.x0, p0.y0 - 12, &format!("REFERENCE (AXISYMMETRIC) {refpk:.2}"), 1, render::BLACK);
    let colors: [[u8; 3]; 6] = [[200, 0, 0], [0, 120, 220], [0, 160, 0], [140, 0, 180], [230, 120, 0], [0, 170, 170]];
    // Bins about one tessellation step wide (the groove's circumferential
    // edges are ≤ 0.5 mm), so every bin holds a vertex column.
    let nb = (((u1 - u0) / 0.3).round() as usize).clamp(6, 240);
    let mut secmax: Vec<Vec<f64>> = vec![vec![f64::NAN; nb]; PANELS.len()];
    let bin = |u: f64| (((u - u0) / (u1 - u0) * nb as f64).floor() as i64).clamp(0, nb as i64 - 1) as usize;
    for (k, m) in PANELS.iter().enumerate() {
        let p = panel(k as i64 + 1);
        cv.rect(p.x0, p.y0, p.x0 + p.w, p.y0 + p.h, render::GREY);
        let mut best = (f64::MIN, [0.0; 2]);
        for (j, q) in uv.iter().enumerate() {
            let px = [p.px(q[0][0], q[0][1]), p.px(q[1][0], q[1][1]), p.px(q[2][0], q[2][1])];
            let v = vals[k][j];
            cv.tri(px, v, p.clip(), &color);
            for c in 0..3 {
                if v[c].is_finite() {
                    if v[c] > best.0 {
                        best = (v[c], q[c]);
                    }
                    let b = bin(q[c][0]);
                    if !(secmax[k][b] >= v[c]) {
                        secmax[k][b] = v[c];
                    }
                }
            }
        }
        if best.0 > f64::MIN {
            p.marker(&mut cv, best.1[0], best.1[1]);
        }
        cv.frame(p.x0, p.y0, p.x0 + p.w, p.y0 + p.h, render::BLACK);
        cv.text(p.x0, p.y0 - 12, &format!("{} {:.2} ({:+.1}%)", m.to_uppercase(), best.0, pct(best.0, refpk)), 1, colors[k]);
    }
    let unit = if vm { "VM MPA" } else { "S1 MPA" };
    render::legend(&mut cv, w - 100, top + gap, n * (ph + gap) - gap, lo, hi, bands, unit);
    let ly = top + n * (ph + gap) - 8;
    cv.text(20, ly, &format!("U = ARC AROUND THE ROOT (R {R_ROOT}) FROM THE PAINTED HOT SPOT, V = ARC ACROSS THE GROOVE FROM THE ROOT (STRETCHED). CELL H={}", f.grid.h), 1, render::BLACK);
    // Section maximum around the circumference.
    let pl = Panel { x0: 70, y0: ly + 26, w: pw - 50, h: plot_h - 40, u0, u1, v0: lo * 0.95, v1: hi * 1.04 };
    cv.frame(pl.x0, pl.y0, pl.x0 + pl.w, pl.y0 + pl.h, render::BLACK);
    for k in 0..=4 {
        let v = pl.v0 + (pl.v1 - pl.v0) * k as f64 / 4.0;
        cv.text(20, pl.px(u0, v)[1] as i64 - 3, &format!("{v:.1}"), 1, render::BLACK);
        let u = u0 + (u1 - u0) * k as f64 / 4.0;
        cv.text(pl.px(u, pl.v0)[0] as i64 - 12, pl.y0 + pl.h + 4, &format!("{u:.1}"), 1, render::BLACK);
    }
    let mut prev: Option<[f64; 2]> = None;
    for i in 0..=400 {
        let u = u0 + (u1 - u0) * i as f64 / 400.0;
        let mx = (0..=40).map(|j| chart.reference(r, vm, u, v0 + (v1 - v0) * j as f64 / 40.0)).fold(f64::MIN, f64::max);
        let q = pl.px(u, mx.clamp(pl.v0, pl.v1));
        if let Some(pq) = prev {
            for d in [-1.0, 0.0, 1.0] {
                cv.line([pq[0], pq[1] + d], [q[0], q[1] + d], render::BLACK);
            }
        }
        prev = Some(q);
    }
    for (k, sm) in secmax.iter().enumerate() {
        let mut prev: Option<[f64; 2]> = None;
        for (b, &v) in sm.iter().enumerate() {
            if !v.is_finite() {
                prev = None;
                continue;
            }
            let u = u0 + (u1 - u0) * (b as f64 + 0.5) / nb as f64;
            let q = pl.px(u, v.clamp(pl.v0, pl.v1));
            if let Some(pq) = prev {
                cv.line(pq, q, colors[k]);
            }
            prev = Some(q);
        }
    }
    cv.text(pl.x0, pl.y0 + pl.h + 18, "MAX ACROSS THE GROOVE SECTION VS ARC AROUND THE ROOT (BLACK = REFERENCE, COLOURS = STRIP TITLES)", 1, render::BLACK);
    cv.save_png(path);
}

/// The full study. `hs` = ladder, `box_hs` ⊂ `hs` = §27 drivers,
/// `place_hs` = placement-arm resolutions, `levels` = reference depth.
pub fn run(rows: &mut Rows, md: &mut String, hs: &[f64], box_hs: &[f64], place_hs: &[f64], levels: u32) {
    let Some(sh) = load_shaft() else {
        eprintln!("groove.bin missing: node scripts/stressbench/tess-variants.mjs shaftWithGroove.step target/stressbench-geom groove=auto");
        return;
    };
    md.push_str("\n### Grooved shaft (Stefan's Ansys case): Ø12 × 50, groove r 0.5 at x = 25, steel, fixed x = 0, three load cases on x = 50\n");
    let refs = references(rows, md, levels);
    let part = &sh.part;
    let work = working_mesh(part);
    let feature = groove_tris(&sh, &work);
    let opts = ShellOpts::new(E_STEEL, NU, None);
    let img_dir = crate::out_dir().join("stressbench-img");
    let _ = std::fs::create_dir_all(&img_dir);
    md.push_str(&format!("\nWorking mesh: {} triangles, {} on the groove.\n", work.mesh.tris.len(), feature.len()));
    let lcs = lcs();
    let nlc = lcs.len();
    let mut tab_vm = vec![String::new(); nlc];
    let mut tab_s1 = vec![String::new(); nlc];
    let mut box_md = vec![String::new(); nlc];
    let mut locs = vec![String::new(); nlc];
    let mut ladder: Vec<Vec<(f64, Vec<Stat>)>> = (0..nlc).map(|_| Vec::new()).collect();
    let mut imgs = String::new();
    for &h in hs {
        let grid = VoxelGrid::voxelize(&part.mesh, h);
        for (k, lc) in lcs.iter().enumerate() {
            let t0 = Instant::now();
            let bc = bcs(&sh, part, bc_kind(lc.load));
            let run = solve(part, grid.clone(), &bc);
            let (fv, fs) = fields_pair(&run.grid, &run.u, &run.grid.scale, part, &bc);
            let sv: Vec<Stat> = READERS.iter().map(|m| stat(&read(m, &fv, &work, &feature, &opts))).collect();
            let ss: Vec<f64> = READERS.iter().map(|m| peak(&fs, &work, &feature, &opts, m)).collect();
            let ue = disp_err(&fv, lc.load, &refs[k]);
            let (rv, rs) = (refs[k].vm.best(), refs[k].s1.best());
            let tag = format!("groove.ladder.{}.h{h}", lc.key);
            rows.i(&format!("{tag}.u_pct"), ue);
            rows.i(&format!("{tag}.solve_s"), run.secs);
            for (j, m) in READERS.iter().enumerate() {
                rows.i(&format!("{tag}.{m}.vm_pct"), pct(sv[j].max, rv));
                rows.i(&format!("{tag}.{m}.s1_pct"), pct(ss[j], rs));
            }
            tab_vm[k].push_str(&format!(
                "| {h} | {:.1} | {} | {}{} | {:.1} | {:+.2} | {} |\n",
                GROOVE.rg / h,
                run.solid,
                run.iters,
                if run.converged { "" } else { " (NC)" },
                run.secs,
                ue,
                sv.iter().map(|s| format!("{:.2} ({:+.1})", s.max, pct(s.max, rv))).collect::<Vec<_>>().join(" | ")
            ));
            tab_s1[k].push_str(&format!("| {h} | {} |\n", ss.iter().map(|&v| format!("{v:.2} ({:+.1})", pct(v, rs))).collect::<Vec<_>>().join(" | ")));
            let c = Chart::new(0.0);
            locs[k].push_str(&format!(
                "| {h} | {} |\n",
                sv.iter()
                    .map(|s| {
                        let q = c.uv(s.at);
                        format!("{:+.2}, {:.0}°", q[1], cyl_x(s.at).1.to_degrees())
                    })
                    .collect::<Vec<_>>()
                    .join(" | ")
            ));
            println!(
                "  {} h={h}: {} solid, {} it, {:.0} s, u {:+.2} %, vM {}",
                lc.key,
                run.solid,
                run.iters,
                run.secs,
                ue,
                READERS.iter().zip(&sv).map(|(m, s)| format!("{m} {:+.1}", pct(s.max, rv))).collect::<Vec<_>>().join(", ")
            );
            if [0.5, 0.25].iter().any(|&x| (x - h).abs() < 1e-9) {
                let file = format!("GR_{}_h{h}.png", lc.key);
                image(&fv, &work, &feature, &opts, &refs[k], true, &img_dir.join(&file), &format!("GROOVED SHAFT {}: VON MISES ON THE GROOVE, VOXEL H={h}", lc.key));
                imgs.push_str(&format!("\n![groove {} h={h}](stressbench-img/{file})\n", lc.key));
            }
            if box_hs.iter().any(|&x| (x - h).abs() < 1e-9) {
                box_arm(rows, &mut box_md[k], &mut imgs, &sh, &work, &feature, &opts, &fv, &fs, &run, &bc, h, lc, &refs[k]);
            }
            println!("  {} h={h} total {:.0} s", lc.key, t0.elapsed().as_secs_f64());
            ladder[k].push((h, sv));
        }
    }
    for (k, lc) in lcs.iter().enumerate() {
        let (rv, rs) = (refs[k].vm.best(), refs[k].s1.best());
        md.push_str(&format!("\n#### {} — ladder at the app grid\n\nPeak von Mises over the groove, MPa (signed error vs the reference {rv:.3}, %). u = displacement error at the probe vs the reference (%).\n\n", lc.label));
        md.push_str(&format!("| h (mm) | cells / groove r | solid cells | MG it | solve s | u % | {} |\n|---|---|---|---|---|---|{}\n", READERS.join(" | "), "---|".repeat(READERS.len())));
        md.push_str(&tab_vm[k]);
        md.push_str(&format!("\nσ₁, same solves (reference {rs:.3}):\n\n| h | {} |\n|---|{}\n", READERS.join(" | "), "---|".repeat(READERS.len())));
        md.push_str(&tab_s1[k]);
        let l = &ladder[k];
        if l.len() >= 3 {
            let n = l.len();
            let hh = [l[n - 3].0, l[n - 2].0, l[n - 1].0];
            md.push_str(&format!("\nRichardson through h = {} / {} / {} (von Mises):\n\n| reader | limit | p | limit err % |\n|---|---|---|---|\n", hh[0], hh[1], hh[2]));
            for (j, m) in READERS.iter().enumerate() {
                let ff = [l[n - 3].1[j].max, l[n - 2].1[j].max, l[n - 1].1[j].max];
                match richardson3(hh, ff) {
                    Some((lim, p)) => {
                        md.push_str(&format!("| {m} | {lim:.3} | {p:.2} | {:+.2} |\n", pct(lim, rv)));
                        rows.i(&format!("groove.ladder.{}.rich.{m}.vm_pct", lc.key), pct(lim, rv));
                    }
                    None => md.push_str(&format!("| {m} | non-monotone ({:.3} / {:.3} / {:.3}) | – | – |\n", ff[0], ff[1], ff[2])),
                }
            }
        }
        let g = refs[k].rungs.last().unwrap();
        md.push_str(&format!(
            "\nHot-spot location per reader (arc from the root across the groove, mm; angle φ = atan2(z, y)). Reference: root, θ = {:.0}° (von Mises peak{}).\n\n| h | {} |\n|---|{}\n",
            g.at.2.to_degrees(),
            if matches!(lc.load, ShaftLoad::Shear(_)) { "; equal at θ + 180°" } else { "; any θ" },
            READERS.join(" | "),
            "---|".repeat(READERS.len())
        ));
        md.push_str(&locs[k]);
        if !box_md[k].is_empty() {
            md.push_str("\n§27 box at the painted hot spot (shipping refine 4, ±8 coarse cells); peak over the groove triangles inside the box, 2 coarse cells clear of every cut face. von Mises MPa (error %), then the σ₁ errors. `ref covered` = the reference maximum over the angles the scored patch covers (below 0: the click put the box off the true peak); `at vertices` = the reference at the patch's vertices (what an exact vertex reader would print).\n\n");
            md.push_str(&format!(
                "| driver h | box h | box c/r | box cells | box s | ref covered / at vertices % | {} | σ₁ errors % (σ₁ box clicked at the σ₁ hot spot; covered %) |\n|---|---|---|---|---|---|{}---|\n",
                BOX_READERS.join(" | "),
                "---|".repeat(BOX_READERS.len())
            ));
            md.push_str(&box_md[k]);
        }
    }
    md.push_str(&imgs);
    for &h in place_hs {
        placement(rows, md, &sh, &refs, h);
    }
}

#[allow(clippy::too_many_arguments)]
fn box_arm(rows: &mut Rows, md: &mut String, imgs: &mut String, sh: &Shaft, work: &Part, feature: &[usize], opts: &ShellOpts, fv: &Fields, fs: &Fields, run: &Run, bc: &[BcSpec], hc: f64, lc: &Lc, r: &GrooveRef) {
    let t0 = Instant::now();
    let (brun, bfeat, plan, _) = box_solve(&sh.part, work, feature, opts, fv, run, bc, hc);
    let box_s = t0.elapsed().as_secs_f64();
    let (bv, _) = fields_pair(&brun.grid, &brun.u, &brun.eps, &sh.part, bc);
    // σ₁ is clicked at ITS painted hot spot: in bending the von Mises one may
    // sit on the compression side, where σ₁ is the small hoop stress.
    let (brun_s, bfeat_s, _, _) = box_solve(&sh.part, work, feature, opts, fs, run, bc, hc);
    let (_, bs) = fields_pair(&brun_s.grid, &brun_s.u, &brun_s.eps, &sh.part, bc);
    let id = |p: [f64; 3]| p;
    let (cov_v, atv_v) = cover(r, true, work, &bfeat, &id);
    let (cov_s, _) = cover(r, false, work, &bfeat_s, &id);
    rows.i(&format!("groove.box.{}.hc{hc}.cover_vm_pct", lc.key), cov_v);
    rows.i(&format!("groove.box.{}.hc{hc}.atvert_vm_pct", lc.key), atv_v);
    rows.i(&format!("groove.box.{}.hc{hc}.cover_s1_pct", lc.key), cov_s);
    let (rv, rs) = (r.vm.best(), r.s1.best());
    let mut cols = Vec::new();
    let mut s1e = Vec::new();
    for m in BOX_READERS {
        let v = peak(&bv, work, &bfeat, opts, m);
        let s = peak(&bs, work, &bfeat_s, opts, m);
        rows.i(&format!("groove.box.{}.hc{hc}.{m}.vm_pct", lc.key), pct(v, rv));
        rows.i(&format!("groove.box.{}.hc{hc}.{m}.s1_pct", lc.key), pct(s, rs));
        cols.push(format!("{v:.2} ({:+.1})", pct(v, rv)));
        s1e.push(format!("{:+.1}", pct(s, rs)));
    }
    rows.i(&format!("groove.box.{}.hc{hc}.box_s", lc.key), box_s);
    md.push_str(&format!(
        "| {hc} | {} | {:.0} | {} | {box_s:.1} | {cov_v:+.1} / {atv_v:+.1} | {} | {} ({cov_s:+.1}) |\n",
        plan.h,
        GROOVE.rg / plan.h,
        plan.cells,
        cols.join(" | "),
        s1e.join(" / ")
    ));
    println!("  {} box hc={hc}: {} scored tris, {} cells, {box_s:.1} s", lc.key, bfeat.len(), plan.cells);
    if (hc - 0.5).abs() < 1e-9 || (hc - 0.25).abs() < 1e-9 {
        let file = format!("GR_{}_box_hc{hc}.png", lc.key);
        image(&bv, work, &bfeat, opts, r, true, &crate::out_dir().join("stressbench-img").join(&file), &format!("GROOVED SHAFT {}: SECTION-27 BOX AT THE PAINTED HOT SPOT, DRIVER H={hc}, BOX H={}", lc.key, plan.h));
        imgs.push_str(&format!("\n![groove {} box hc={hc}](stressbench-img/{file})\n", lc.key));
    }
}

fn rotations() -> Vec<(&'static str, &'static str, [f64; 3], f64)> {
    let n = (1.0f64 + 4.0 + 9.0).sqrt();
    vec![
        ("rx10", "X 10° (about the shaft axis)", [1.0, 0.0, 0.0], 10.0),
        ("rx22", "X 22.5° (about the shaft axis)", [1.0, 0.0, 0.0], 22.5),
        ("rx45", "X 45° (about the shaft axis)", [1.0, 0.0, 0.0], 45.0),
        ("rz10", "Z 10° (axis tilted in plane)", [0.0, 0.0, 1.0], 10.0),
        ("rz30", "Z 30° (axis tilted in plane)", [0.0, 0.0, 1.0], 30.0),
        ("ry45", "Y 45° (axis tilted)", [0.0, 1.0, 0.0], 45.0),
        ("robl", "37° about (1,2,3)", [1.0 / n, 2.0 / n, 3.0 / n], 37.0),
    ]
}

/// Placement arm at driver `h`: 8 sub-cell offsets + 7 rotations, each solved
/// once per load case and read globally AND through a §27 box clicked at its
/// own painted hot spot (von Mises).
fn placement(rows: &mut Rows, md: &mut String, sh: &Shaft, refs: &[GrooveRef], h: f64) {
    placement_with(rows, md, sh, refs, h, &PLACE_GLOB, &PLACE_BOX, "groove.place")
}

/// [`placement`] with explicit reader lists and row tag.
#[allow(clippy::too_many_arguments)]
fn placement_with(rows: &mut Rows, md: &mut String, sh: &Shaft, refs: &[GrooveRef], h: f64, glob: &[&str], boxr: &[&str], tag: &str) {
    let opts = ShellOpts::new(E_STEEL, NU, None);
    let lcs = lcs();
    let ncol = glob.len() + boxr.len() + 2;
    let mut tabs = vec![String::new(); lcs.len()];
    let mut per: Vec<Vec<Vec<f64>>> = vec![vec![Vec::new(); ncol]; lcs.len()];
    let (lo, _) = sh.part.mesh.bounds().expect("empty");
    let app = VoxelGrid::voxelize(&sh.part.mesh, h);
    let app_is_off0 = (0..3).all(|d| (app.origin[d] - lo[d]).abs() < 1e-9);
    let mut cases: Vec<(String, String, Part, Option<[f64; 3]>, [f64; 3], f64)> = Vec::new();
    for (key, d) in OFFSETS {
        cases.push((key.into(), format!("offset ({}, {}, {}) h", d[0], d[1], d[2]), sh.part.clone(), Some([lo[0] - d[0] * h, lo[1] - d[1] * h, lo[2] - d[2] * h]), [1.0, 0.0, 0.0], 0.0));
    }
    for (key, label, axis, deg) in rotations() {
        let ang = deg.to_radians();
        cases.push((key.into(), label.into(), rotate_part(&sh.part, axis, ang), None, axis, ang));
    }
    for (key, label, part, origin, axis, ang) in cases {
        let t0 = Instant::now();
        let work = working_mesh(&part);
        let feature = groove_tris(sh, &work);
        let grid = match origin {
            Some(o) => voxelize_aligned(&part.mesh, h, o),
            None => VoxelGrid::voxelize(&part.mesh, h),
        };
        for (k, lc) in lcs.iter().enumerate() {
            let bc = bcs(sh, &part, rotate_kind(&bc_kind(lc.load), axis, ang));
            let run = solve(&part, grid.clone(), &bc);
            let mut f = Fields::new_vm(&run.grid, &run.u, &run.grid.scale, E_STEEL, NU);
            f.set_free(&part, &bc);
            let rv = refs[k].vm.best();
            let g: Vec<f64> = glob.iter().map(|m| pct(peak(&f, &work, &feature, &opts, m), rv)).collect();
            let (brun, bfeat, _, _) = box_solve(&part, &work, &feature, &opts, &f, &run, &bc, h);
            let mut bf = Fields::new_vm(&brun.grid, &brun.u, &brun.eps, E_STEEL, NU);
            bf.set_free(&part, &bc);
            let mut b: Vec<f64> = boxr.iter().map(|m| pct(peak(&bf, &work, &bfeat, &opts, m), rv)).collect();
            let back = |p: [f64; 3]| rotate_point(p, axis, -ang);
            let (cov, atv) = cover(&refs[k], true, &work, &bfeat, &back);
            b.push(cov);
            b.push(atv);
            for (j, v) in g.iter().chain(&b).enumerate() {
                per[k][j].push(*v);
            }
            for (m, v) in glob.iter().zip(&g) {
                rows.i(&format!("{tag}.{}.h{h}.{key}.g.{m}.pct", lc.key), *v);
            }
            for (m, v) in boxr.iter().chain(&["cover", "atvert"]).zip(&b) {
                rows.i(&format!("{tag}.{}.h{h}.{key}.b.{m}.pct", lc.key), *v);
            }
            tabs[k].push_str(&format!("| {label} | {} |\n", g.iter().chain(&b).map(|v| format!("{v:+.1}")).collect::<Vec<_>>().join(" | ")));
            println!(
                "  place {} h={h} {key}: global {}, box {}",
                lc.key,
                g.iter().map(|v| format!("{v:+.1}")).collect::<Vec<_>>().join(" "),
                b.iter().map(|v| format!("{v:+.1}")).collect::<Vec<_>>().join(" ")
            );
        }
        println!("  place h={h} {key} done in {:.0} s", t0.elapsed().as_secs_f64());
    }
    let mn = |v: &[f64]| v.iter().copied().fold(f64::MAX, f64::min);
    let mx = |v: &[f64]| v.iter().copied().fold(f64::MIN, f64::max);
    let mean = |v: &[f64]| v.iter().sum::<f64>() / v.len() as f64;
    let sd = |v: &[f64]| {
        let m = v.iter().sum::<f64>() / v.len() as f64;
        (v.iter().map(|x| (x - m).powi(2)).sum::<f64>() / (v.len() as f64 - 1.0).max(1.0)).sqrt()
    };
    for (k, lc) in lcs.iter().enumerate() {
        md.push_str(&format!(
            "\n#### {} — placements at driver h = {h} mm (offsets + rotations; box = §27 refine 4, ±8 cells at each placement's painted max)\n\nPeak von Mises error vs the reference (%). `box cells` is what the app's probe card shows. `covered` = the reference maximum over the angles the box's scored patch covers (below 0: the click put the box off the true peak); `at verts` = the reference at the patch's vertices.{}\n\n| placement | global {} | box {} | covered | at verts |\n|---|{}\n",
            lc.label,
            if app_is_off0 { " The app's grid at this h is offset (0, 0, 0)." } else { "" },
            glob.join(" | global "),
            boxr.join(" | box "),
            "---|".repeat(ncol)
        ));
        md.push_str(&tabs[k]);
        for (name, g) in [("min", &mn as &dyn Fn(&[f64]) -> f64), ("max", &mx), ("mean", &mean), ("std", &sd)] {
            md.push_str(&format!("| **{name}** | {} |\n", per[k].iter().map(|v| format!("{:+.1}", g(v))).collect::<Vec<_>>().join(" | ")));
        }
        md.push_str(&format!("| **range (max−min)** | {} |\n", per[k].iter().map(|v| format!("{:.1}", mx(v) - mn(v))).collect::<Vec<_>>().join(" | ")));
        for (j, m) in glob.iter().map(|m| format!("g.{m}")).chain(boxr.iter().chain(&["cover", "atvert"]).map(|m| format!("b.{m}"))).enumerate() {
            let v = &per[k][j];
            rows.i(&format!("groove.place.{}.h{h}.{m}.min_pct", lc.key), mn(v));
            rows.i(&format!("groove.place.{}.h{h}.{m}.max_pct", lc.key), mx(v));
            rows.i(&format!("groove.place.{}.h{h}.{m}.mean_pct", lc.key), mean(v));
        }
    }
}

/// **Stage-2 feasibility, option 1 (resolution):** the same 15 placements ×
/// 3 load cases × drivers, each read by A1eq through four box variants, all
/// shipping `submodel::refine`:
/// * `r4` today's box (refine 4, ±8 driver cells, clicked at the painted max);
/// * `r8` refine 8, same extent (8× the cells);
/// * `r8s` refine 8, half the extent (±4 cells: today's cell count);
/// * `nest` a second refine-4 box (±8 of ITS driver's cells) driven by the
///   `r4` box's field and clicked at the `r4` A1eq peak (≈ 2× today's cost).
/// Also the gate signal: A1eq's edge-aware curvature radius at the `r4` A1eq
/// peak, in `r4` box cells.
pub fn stage2_feasibility(rows: &mut Rows, md: &mut String, hs: &[f64], geom: &str, keys: &[String]) {
    let Some(sh) = load_shaft_named(geom) else {
        eprintln!("{geom}.bin missing");
        return;
    };
    let tag = if geom == "groove" { "groove.s2".to_string() } else { format!("groove.s2.{geom}") };
    md.push_str(&format!("\nTessellation: `{geom}` ({} triangles).\n", sh.part.mesh.tris.len()));
    let refs: Vec<GrooveRef> = lcs().iter().map(|lc| groove_ladder(&GROOVE, lc.load, E_STEEL, NU, 3, &PROBES)).collect();
    let opts = ShellOpts::new(E_STEEL, NU, None);
    const VARS: [&str; 4] = ["r4", "r8", "r8s", "nest"];
    md.push_str("\n### Stage-2 feasibility, option 1: deeper boxes on the grooved shaft (A1eq, von Mises)\n\nReference: the axisymmetric ladder to level 3 (identical to level 4 within 0.01 %). Each cell: peak error % (box cells per groove radius in the deepest box).\n");
    for &h in hs {
        let lcsv = lcs();
        let mut tabs = vec![String::new(); lcsv.len()];
        let mut per: Vec<Vec<Vec<f64>>> = vec![vec![Vec::new(); VARS.len()]; lcsv.len()];
        let mut cells: Vec<Vec<Vec<f64>>> = vec![vec![Vec::new(); VARS.len()]; lcsv.len()];
        let mut secs: Vec<Vec<Vec<f64>>> = vec![vec![Vec::new(); VARS.len()]; lcsv.len()];
        let mut rhos: Vec<Vec<f64>> = vec![Vec::new(); lcsv.len()];
        let mut inside_all = true;
        let (lo, _) = sh.part.mesh.bounds().expect("empty");
        let mut cases: Vec<(String, String, Part, Option<[f64; 3]>, [f64; 3], f64)> = Vec::new();
        for (key, d) in OFFSETS {
            cases.push((key.into(), format!("offset ({}, {}, {}) h", d[0], d[1], d[2]), sh.part.clone(), Some([lo[0] - d[0] * h, lo[1] - d[1] * h, lo[2] - d[2] * h]), [1.0, 0.0, 0.0], 0.0));
        }
        for (key, label, axis, deg) in rotations() {
            let ang = deg.to_radians();
            cases.push((key.into(), label.into(), rotate_part(&sh.part, axis, ang), None, axis, ang));
        }
        for (key, label, part, origin, axis, ang) in cases {
            if !keys.is_empty() && !keys.iter().any(|k| *k == key) {
                continue;
            }
            let t0 = Instant::now();
            let work = working_mesh(&part);
            let feature = groove_tris(&sh, &work);
            let back = |p: [f64; 3]| rotate_point(p, axis, -ang);
            let grid = match origin {
                Some(o) => voxelize_aligned(&part.mesh, h, o),
                None => VoxelGrid::voxelize(&part.mesh, h),
            };
            for (k, lc) in lcsv.iter().enumerate() {
                let bc = bcs(&sh, &part, rotate_kind(&bc_kind(lc.load), axis, ang));
                let run = solve(&part, grid.clone(), &bc);
                let mut f = Fields::new_vm(&run.grid, &run.u, &run.grid.scale, E_STEEL, NU);
                f.set_free(&part, &bc);
                let rv = refs[k].vm.best();
                let click = stat(&read("painted", &f, &work, &feature, &opts)).at;
                // Read one box: A1eq peak error, its corner, coverage.
                let read_box = |run: &filasim_core::submodel::RefineRun, bfeat: &[usize]| -> (f64, Option<(usize, usize)>, [f64; 3], Fields) {
                    let mut bf = Fields::new_vm(&run.grid, &run.u, &run.eps, E_STEEL, NU);
                    bf.set_free(&part, &bc);
                    let smp = read("A1eq", &bf, &work, bfeat, &opts);
                    let mut best = (f64::MIN, None, [0.0; 3]);
                    for (j, s) in smp.iter().enumerate() {
                        if s.v.is_finite() && s.v > best.0 {
                            best = (s.v, Some((bfeat[j / 3], j % 3)), s.p);
                        }
                    }
                    (pct(best.0, rv), best.1, best.2, bf)
                };
                let mut row: Vec<String> = Vec::new();
                let mut cst: Vec<String> = Vec::new();
                // r4
                let ts = Instant::now();
                let (b0, f0, p0, _) = box_at(&part, &work, &feature, &run.grid, &run.u, None, &bc, click, 8, 4);
                let s0 = ts.elapsed().as_secs_f64();
                let (e0, c0, at0, bf0) = read_box(&b0, &f0);
                let rho = c0.map(|c| bf0.rho_edges(&work, &f0, &[c])[0]).unwrap_or(f64::NAN);
                rhos[k].push(rho);
                // r8, r8s
                let ts = Instant::now();
                let (b1, f1, p1, _) = box_at(&part, &work, &feature, &run.grid, &run.u, None, &bc, click, 8, 8);
                let s1 = ts.elapsed().as_secs_f64();
                let (e1, ..) = read_box(&b1, &f1);
                let ts = Instant::now();
                let (b3, f3, p3, _) = box_at(&part, &work, &feature, &run.grid, &run.u, None, &bc, click, 4, 8);
                let s3 = ts.elapsed().as_secs_f64();
                let (e3, ..) = read_box(&b3, &f3);
                // nest: driven by the r4 box, clicked at its A1eq peak.
                let ts = Instant::now();
                let (b2, f2, p2, _) = box_at(&part, &work, &feature, &b0.grid, &b0.u, Some(&b0.eps), &bc, at0, 8, 4);
                let s2 = s0 + ts.elapsed().as_secs_f64();
                let (e2, ..) = read_box(&b2, &f2);
                // Only the r4 box's ARTIFICIAL cut faces matter: where it ran
                // into the global grid's boundary the part itself ends.
                let inside = (0..3).all(|d| (!p0.open[2 * d] || p2.lo[d] >= p0.lo[d] + p0.h - 1e-9) && (!p0.open[2 * d + 1] || p2.hi[d] <= p0.hi[d] - p0.h + 1e-9));
                inside_all &= inside;
                let covs: Vec<f64> = [&f0, &f1, &f3, &f2].iter().map(|bf| cover(&refs[k], true, &work, bf, &back).0).collect();
                for (j, (e, (c, s))) in [e0, e1, e3, e2].iter().zip([(p0.cells, s0), (p1.cells, s1), (p3.cells, s3), (p0.cells + p2.cells, s2)]).enumerate() {
                    per[k][j].push(*e);
                    cells[k][j].push(c as f64);
                    secs[k][j].push(s);
                    rows.i(&format!("{tag}.{}.h{h}.{key}.{}.pct", lc.key, VARS[j]), *e);
                    rows.i(&format!("{tag}.{}.h{h}.{key}.{}.cover_pct", lc.key, VARS[j]), covs[j]);
                }
                rows.i(&format!("{tag}.{}.h{h}.{key}.rho_r4_cells", lc.key), rho);
                let crr = |p: &filasim_core::submodel::BoxPlan| GROOVE.rg / p.h;
                row.push(format!("{e0:+.1} ({:.0})", crr(&p0)));
                row.push(format!("{rho:.1}"));
                row.push(format!("{e1:+.1} ({:.0})", crr(&p1)));
                row.push(format!("{e3:+.1} ({:.0})", crr(&p3)));
                row.push(format!("{e2:+.1} ({:.0}){}", crr(&p2), if inside { "" } else { " ⚠" }));
                cst.push(format!("{:.2} / {:.2} / {:.2} / {:.2}", p0.cells as f64 / 1e6, p1.cells as f64 / 1e6, p3.cells as f64 / 1e6, (p0.cells + p2.cells) as f64 / 1e6));
                cst.push(format!("{s0:.1} / {s1:.1} / {s3:.1} / {s2:.1}"));
                cst.push(covs.iter().map(|c| format!("{c:+.1}")).collect::<Vec<_>>().join(" / "));
                tabs[k].push_str(&format!("| {label} | {} | {} |\n", row.join(" | "), cst.join(" | ")));
                println!("  s2 {} h={h} {key}: r4 {e0:+.1} (rho {rho:.1}) r8 {e1:+.1} r8s {e3:+.1} nest {e2:+.1}{}", lc.key, if inside { "" } else { " (nest leaves r4 box!)" });
            }
            println!("  s2 h={h} {key} done in {:.0} s", t0.elapsed().as_secs_f64());
        }
        let mn = |v: &[f64]| v.iter().copied().fold(f64::MAX, f64::min);
        let mx = |v: &[f64]| v.iter().copied().fold(f64::MIN, f64::max);
        let mean = |v: &[f64]| v.iter().sum::<f64>() / v.len() as f64;
        for (k, lc) in lcsv.iter().enumerate() {
            md.push_str(&format!(
                "\n#### {} — driver h = {h} mm\n\n| placement | r4 (today) | ρ at r4 peak (r4 cells) | r8 ±8 | r8 ±4 | nested r4+r4 | cells M (r4 / r8 / r8s / nest) | box s (r4 / r8 / r8s / nest) | covered % |\n|---|---|---|---|---|---|---|---|---|\n",
                lc.label
            ));
            md.push_str(&tabs[k]);
            md.push_str(&format!(
                "| **min / mean / max** | {} | {:.1} / {:.1} / {:.1} | {} | {} | {} | {} | {} | |\n",
                {
                    let v = &per[k][0];
                    format!("{:+.1} / {:+.1} / {:+.1}", mn(v), mean(v), mx(v))
                },
                mn(&rhos[k]),
                mean(&rhos[k]),
                mx(&rhos[k]),
                format!("{:+.1} / {:+.1} / {:+.1}", mn(&per[k][1]), mean(&per[k][1]), mx(&per[k][1])),
                format!("{:+.1} / {:+.1} / {:+.1}", mn(&per[k][2]), mean(&per[k][2]), mx(&per[k][2])),
                format!("{:+.1} / {:+.1} / {:+.1}", mn(&per[k][3]), mean(&per[k][3]), mx(&per[k][3])),
                (0..4).map(|j| format!("{:.2}", mean(&cells[k][j]) / 1e6)).collect::<Vec<_>>().join(" / "),
                (0..4).map(|j| format!("{:.1}", mean(&secs[k][j]))).collect::<Vec<_>>().join(" / ")
            ));
            for (j, v) in VARS.iter().enumerate() {
                rows.i(&format!("{tag}.{}.h{h}.{v}.min_pct", lc.key), mn(&per[k][j]));
                rows.i(&format!("{tag}.{}.h{h}.{v}.max_pct", lc.key), mx(&per[k][j]));
                rows.i(&format!("{tag}.{}.h{h}.{v}.mean_cells", lc.key), mean(&cells[k][j]));
                rows.i(&format!("{tag}.{}.h{h}.{v}.mean_s", lc.key), mean(&secs[k][j]));
            }
        }
        if !inside_all {
            md.push_str("\n⚠ = the nested box reached within one r4 cell of the r4 box's boundary (its boundary there is an artificial cut, not the part).\n");
        }
    }
}

/// Reference only (fast): the axisymmetric ladders and the Ansys comparison.
pub fn reference_only(rows: &mut Rows, md: &mut String, levels: u32) {
    md.push_str("\n### Grooved shaft: axisymmetric reference\n");
    references(rows, md, levels);
}

/// §28.3 port fidelity on the groove: the bench's A1eq against the production
/// port (`A1eqc`) on the same boxes, 15 placements × 3 load cases per driver.
pub fn port_check(rows: &mut Rows, md: &mut String, hs: &[f64]) {
    let Some(sh) = load_shaft() else {
        eprintln!("groove.bin missing");
        return;
    };
    let refs: Vec<GrooveRef> = lcs().iter().map(|lc| groove_ladder(&GROOVE, lc.load, E_STEEL, NU, 3, &PROBES)).collect();
    for &h in hs {
        placement_with(rows, md, &sh, &refs, h, &["A1eq", "A1eqc"], &["A1eq", "A1eqc"], "port.groove");
    }
}

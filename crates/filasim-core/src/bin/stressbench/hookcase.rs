// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 Stefan Hermann (CNC Kitchen) <stefan@cnckitchen.com>

//! **Ansys hook study** (Stefan, 2026-10-05, `20261005_Convergence.pdf`)
//! recreated on the voxel solver: `CNCKTestHook.step` (byte-identical
//! geometry to `hook5 v3.step`), solid structural steel (E = 200 GPa,
//! ν = 0.3, the Ansys default), Fixed Support on entity 1787 (the 40 mm² top
//! face of the hole), 100 N −Y Force on entity 1826 (the 3.1531 mm² throat
//! bottom). Scored quantity = Ansys "Equivalent Stress 2": the max von Mises
//! over the throat's left wall — the vertical faces 1823 and 1752/1822 (split
//! at z = 4.5) and their chamfers 1741/1801, 1742/1802. The scope is read off
//! the PDF's face-on view (page 24): a strip ≈ 21 mm long = 8.7 mm (1823) +
//! 12.5 mm (1752/1822), chamfers drawn.
//!
//! Three arms on the SAME readers (von Mises mode):
//! 1. **ladder** — h from 1 mm through the app presets (preview ≈ 0.5,
//!    normal ≈ 0.35, fine ≈ 0.25) to 0.18 mm, the global displacement checks
//!    against Ansys, and face-on comparison images;
//! 2. **box** — the shipping §27 probe (refine 4, ±8 cells) clicked at the
//!    painted hot spot;
//! 3. **placement** — sub-cell grid offsets and rotations. A pure translation
//!    is a no-op in the app (`VoxelGrid::voxelize` centres the grid on the
//!    part's bounding box), so "moving the part" is tested as what it can
//!    actually change: where the grid planes fall relative to the part.

use crate::geom::{centroid, load_krsh, rotate_part, rotate_point, voxelize_aligned, Part};
use crate::metrics::pct;
use crate::readers::{read, surface_values, working_mesh, Fields, Sample};
use crate::render::{self, Canvas, Panel};
use crate::shaftcase::{stat, Stat};
use crate::tsv::Rows;
use filasim_core::attach::{assemble, BcKind, BcSpec};
use filasim_core::submodel::{self, RefineRequest};
use filasim_core::surfshell::{scored_tris, ShellOpts};
use filasim_core::{pad_for_levels, SolveSettings, VoxelGrid};
use std::time::Instant;

pub(crate) const E_STEEL: f64 = 200_000.0;
pub(crate) const NU: f64 = 0.3;
pub(crate) const FORCE: f64 = 100.0;
pub(crate) const FIXED_ENT: u32 = 1787;
pub(crate) const LOAD_ENT: u32 = 1826;
pub(crate) const SCOPE_ENTS: [u32; 7] = [1823, 1752, 1822, 1741, 1801, 1742, 1802];
const WALL_ENTS: [u32; 3] = [1823, 1752, 1822];

/// Ansys meshes from the PDF: label, element size at the scoped face (mm),
/// peak von Mises on the scoped faces (MPa), max |u| (mm), min u_y (mm).
pub const ANSYS: [(&str, f64, f64, f64, f64); 5] = [
    ("tet 4 mm (default)", 4.0, 10.639, 0.0074569, -0.0070854),
    ("hex 1 mm", 1.0, 11.338, 0.0075286, -0.0071504),
    ("tet 1.5 mm", 1.5, 11.388, 0.0075298, -0.0071477),
    ("tet 1.5 mm + 0.8 mm local", 0.8, 11.487, 0.0075226, -0.0071446),
    ("tet 1.5 mm + 0.4 mm local", 0.4, 11.530, 0.0075299, -0.0071488),
];
const U_REF: f64 = 0.0075299;
const UY_REF: f64 = -0.0071488;

/// Every reader graded; `PANELS` are the surface readers drawn.
const READERS: [&str; 9] = ["cells", "nearest", "painted", "mapT", "mapF3", "shell", "shellS", "A1u", "A1h"];
const PANELS: [&str; 7] = ["nearest", "painted", "mapT", "shell", "shellS", "A1u", "A1h"];
pub(crate) const BOX_READERS: [&str; 6] = ["cells", "painted", "mapT", "shell", "shellS", "A1u"];

/// Richardson through three (h, f) points with UNEQUAL ratios:
/// f = f∞ − C·hᵖ, p by bisection on the difference ratio. `None` when the
/// sequence is not monotone (no asymptotic range).
pub fn richardson3(h: [f64; 3], f: [f64; 3]) -> Option<(f64, f64)> {
    let target = (f[1] - f[0]) / (f[2] - f[1]);
    if !(target > 0.0 && target.is_finite()) {
        return None;
    }
    let g = |p: f64| (h[0].powf(p) - h[1].powf(p)) / (h[1].powf(p) - h[2].powf(p)) - target;
    let (mut a, mut b) = (0.05, 8.0);
    if g(a) * g(b) > 0.0 {
        return None;
    }
    for _ in 0..200 {
        let m = 0.5 * (a + b);
        if g(a) * g(m) <= 0.0 {
            b = m;
        } else {
            a = m;
        }
    }
    let p = 0.5 * (a + b);
    let c = (f[2] - f[1]) / (h[1].powf(p) - h[2].powf(p));
    Some((f[2] + c * h[2].powf(p), p))
}

/// The Ansys reference: Richardson through the three tet meshes that differ
/// only in the size at the scoped face (1.5 / 0.8 / 0.4 mm). Returns
/// (f∞, p, GCI-style ±).
pub fn ansys_reference() -> (f64, f64, f64) {
    let (fi, p) = richardson3([ANSYS[2].1, ANSYS[3].1, ANSYS[4].1], [ANSYS[2].2, ANSYS[3].2, ANSYS[4].2]).expect("Ansys ladder monotone");
    (fi, p, 1.25 * (fi - ANSYS[4].2).abs())
}

struct Hook {
    part: Part,
    fixed: u32,
    load: u32,
    scope: Vec<u32>,
    wall: Vec<u32>,
}

fn load_hook() -> Option<Hook> {
    let part = load_krsh("target/stressbench-geom/hook.bin")?;
    let ids: Vec<u32> = std::fs::read_to_string(std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../target/stressbench-geom/hook.faces"))
        .ok()?
        .lines()
        .filter_map(|l| l.trim().parse().ok())
        .collect();
    let dense = |ent: u32| ids.iter().position(|&x| x == ent).map(|d| d as u32);
    Some(Hook {
        fixed: dense(FIXED_ENT)?,
        load: dense(LOAD_ENT)?,
        scope: SCOPE_ENTS.iter().map(|&e| dense(e)).collect::<Option<Vec<_>>>()?,
        wall: WALL_ENTS.iter().map(|&e| dense(e)).collect::<Option<Vec<_>>>()?,
        part,
    })
}

fn bcs(hook: &Hook, part: &Part, force: [f64; 3]) -> Vec<BcSpec> {
    let tris_of = |f: u32| -> Vec<u32> { (0..part.face.len() as u32).filter(|&i| part.face[i as usize] == f).collect() };
    vec![BcSpec { kind: BcKind::Fixed, tris: tris_of(hook.fixed) }, BcSpec { kind: BcKind::Force(force), tris: tris_of(hook.load) }]
}

pub(crate) struct Run {
    pub grid: VoxelGrid,
    pub u: Vec<f32>,
    pub iters: usize,
    pub secs: f64,
    pub converged: bool,
    pub solid: usize,
}

pub(crate) fn settings() -> SolveSettings {
    SolveSettings { e0: E_STEEL, nu: NU, tol: 1e-8, max_iter: 4000, ..Default::default() }
}

pub(crate) fn solve(part: &Part, grid_raw: VoxelGrid, bcs: &[BcSpec]) -> Run {
    let s = settings();
    let (pg, levels) = pad_for_levels(&grid_raw, s.max_levels);
    let t0 = Instant::now();
    let asm = assemble(&part.mesh, &pg, bcs, None, &s).expect("assemble");
    let sol = filasim_core::solve_nodes(&pg, levels, &asm.problem, &s).expect("solve");
    let solid = pg.scale.iter().filter(|&&x| x > 0.0).count();
    Run { grid: pg, u: sol.u, iters: sol.iterations, secs: t0.elapsed().as_secs_f64(), converged: sol.converged, solid }
}

/// Trilinear nodal displacement at `p` over the active nodes.
pub(crate) fn u_at(f: &Fields, p: [f64; 3]) -> Option<[f64; 3]> {
    let g = &f.grid;
    let (mx, my, mz) = (g.nx + 1, g.ny + 1, g.nz + 1);
    let fr = [(p[0] - g.origin[0]) / g.h, (p[1] - g.origin[1]) / g.h, (p[2] - g.origin[2]) / g.h];
    let m = [mx, my, mz];
    let base: [usize; 3] = std::array::from_fn(|d| (fr[d].floor() as i64).clamp(0, m[d] as i64 - 2) as usize);
    let t: [f64; 3] = std::array::from_fn(|d| (fr[d] - base[d] as f64).clamp(0.0, 1.0));
    let (mut acc, mut wsum) = ([0f64; 3], 0f64);
    for oz in 0..2 {
        for oy in 0..2 {
            for ox in 0..2 {
                let n = ((base[2] + oz) * my + (base[1] + oy)) * mx + (base[0] + ox);
                let w = (if ox == 1 { t[0] } else { 1.0 - t[0] }) * (if oy == 1 { t[1] } else { 1.0 - t[1] }) * (if oz == 1 { t[2] } else { 1.0 - t[2] });
                if w <= 0.0 || !f.active[n] {
                    continue;
                }
                for c in 0..3 {
                    acc[c] += w * f.u[3 * n + c] as f64;
                }
                wsum += w;
            }
        }
    }
    (wsum > 1e-12).then(|| acc.map(|x| x / wsum))
}

/// Ansys's two deformation probes over the surface: max |u| and min u_y,
/// u_y in the ORIGINAL frame (`back` undoes a rotation).
fn disp_checks(f: &Fields, work: &Part, back: &dyn Fn([f64; 3]) -> [f64; 3]) -> (f64, f64) {
    let (mut umax, mut uymin) = (0f64, f64::MAX);
    for t in &work.mesh.tris {
        for k in 0..3 {
            if let Some(u) = u_at(f, [t[3 * k] as f64, t[3 * k + 1] as f64, t[3 * k + 2] as f64]) {
                umax = umax.max((u[0] * u[0] + u[1] * u[1] + u[2] * u[2]).sqrt());
                uymin = uymin.min(back(u)[1]);
            }
        }
    }
    (umax, uymin)
}

/// Face-on chart of the throat wall: u = z (thickness), v = arc length along
/// the wall's plan-view curve (the wall is an extrusion along z).
struct Chart {
    pts: Vec<[f64; 2]>,
    cum: Vec<f64>,
}

impl Chart {
    fn new(part: &Part, wall: &[u32]) -> Self {
        let mut nrm = [0f64; 2];
        let mut pts = Vec::new();
        for (i, t) in part.mesh.tris.iter().enumerate() {
            if !wall.contains(&part.face[i]) {
                continue;
            }
            let n = crate::geom::tri_normal(t);
            nrm[0] += n[0];
            nrm[1] += n[1];
            for k in 0..3 {
                pts.push([t[3 * k] as f64, t[3 * k + 1] as f64]);
            }
        }
        let mut tg = [-nrm[1], nrm[0]];
        if tg[1] < 0.0 {
            tg = [-tg[0], -tg[1]];
        }
        let key = |p: &[f64; 2]| p[0] * tg[0] + p[1] * tg[1];
        pts.sort_by(|a, b| key(a).partial_cmp(&key(b)).unwrap());
        let mut kept: Vec<[f64; 2]> = Vec::new();
        for p in pts {
            if kept.last().map_or(true, |q| ((p[0] - q[0]).powi(2) + (p[1] - q[1]).powi(2)).sqrt() > 0.05) {
                kept.push(p);
            }
        }
        let mut cum = vec![0.0];
        for w in kept.windows(2) {
            cum.push(cum.last().unwrap() + ((w[1][0] - w[0][0]).powi(2) + (w[1][1] - w[0][1]).powi(2)).sqrt());
        }
        Self { pts: kept, cum }
    }
    fn s(&self, p: [f64; 3]) -> f64 {
        let n = self.pts.len();
        let mut best = (f64::MAX, 0.0);
        for i in 0..n - 1 {
            let (a, b) = (self.pts[i], self.pts[i + 1]);
            let d = [b[0] - a[0], b[1] - a[1]];
            let l2 = d[0] * d[0] + d[1] * d[1];
            let tp = ((p[0] - a[0]) * d[0] + (p[1] - a[1]) * d[1]) / l2;
            let tc = tp.clamp(0.0, 1.0);
            let dist = (p[0] - a[0] - tc * d[0]).powi(2) + (p[1] - a[1] - tc * d[1]).powi(2);
            // Past either end, extrapolate along the end segment.
            let tu = if (i == 0 && tp < 0.0) || (i == n - 2 && tp > 1.0) { tp } else { tc };
            if dist < best.0 {
                best = (dist, self.cum[i] + tu * l2.sqrt());
            }
        }
        best.1
    }
    fn uv(&self, p: [f64; 3]) -> [f64; 2] {
        [p[2], self.s(p)]
    }
    /// Unit plan-view tangent of the wall at the point nearest `p`.
    fn tangent(&self, p: [f64; 3]) -> [f64; 2] {
        let mut best = (f64::MAX, [1.0, 0.0]);
        for w in self.pts.windows(2) {
            let (a, b) = (w[0], w[1]);
            let d = [b[0] - a[0], b[1] - a[1]];
            let l2 = d[0] * d[0] + d[1] * d[1];
            let tc = (((p[0] - a[0]) * d[0] + (p[1] - a[1]) * d[1]) / l2).clamp(0.0, 1.0);
            let dist = (p[0] - a[0] - tc * d[0]).powi(2) + (p[1] - a[1] - tc * d[1]).powi(2);
            if dist < best.0 {
                let l = l2.sqrt();
                best = (dist, [d[0] / l, d[1] / l]);
            }
        }
        best.1
    }
    fn len(&self) -> f64 {
        *self.cum.last().unwrap()
    }
}

fn vert(t: &[f32; 9], k: usize) -> [f64; 3] {
    [t[3 * k] as f64, t[3 * k + 1] as f64, t[3 * k + 2] as f64]
}

fn peak(s: &[Sample]) -> f64 {
    s.iter().map(|x| x.v).filter(|v| v.is_finite()).fold(f64::NAN, f64::max)
}

/// Face-on comparison image of the scoped faces (the Ansys "Equivalent
/// Stress 2" view, page 24 of the PDF): every surface reader on ONE banded
/// colour scale, a marker at each panel's max, and the von Mises profile
/// along mid-thickness (z = 4.5) beside the Ansys peak.
#[allow(clippy::too_many_arguments)]
fn image(f: &Fields, work: &Part, tris: &[usize], chart: &Chart, opts: &ShellOpts, reference: f64, path: &std::path::Path, title: &str) {
    image_with(&PANELS, f, work, tris, chart, opts, reference, path, title)
}

/// [`image`] with an explicit panel list (≤ 7 readers).
#[allow(clippy::too_many_arguments)]
fn image_with(panels: &[&str], f: &Fields, work: &Part, tris: &[usize], chart: &Chart, opts: &ShellOpts, reference: f64, path: &std::path::Path, title: &str) {
    let mut fmask = vec![false; work.mesh.tris.len()];
    for &i in tris {
        fmask[i] = true;
    }
    let vals: Vec<Vec<[f64; 3]>> = panels.iter().map(|m| surface_values(m, f, work, tris, &fmask, opts)).collect();
    let uv: Vec<[[f64; 2]; 3]> = tris.iter().map(|&i| std::array::from_fn(|k| chart.uv(vert(&work.mesh.tris[i], k)))).collect();
    let (mut u0, mut u1, mut v0, mut v1) = (f64::MAX, f64::MIN, f64::MAX, f64::MIN);
    for q in uv.iter().flatten() {
        u0 = u0.min(q[0]);
        u1 = u1.max(q[0]);
        v0 = v0.min(q[1]);
        v1 = v1.max(q[1]);
    }
    let (u0, u1, v0, v1) = (u0 - 0.3, u1 + 0.3, v0 - 0.3, v1 + 0.3);
    let mut all: Vec<f64> = vals.iter().flatten().flatten().copied().filter(|x| x.is_finite()).collect();
    all.sort_by(|a, b| a.partial_cmp(b).unwrap());
    let hi = all.last().copied().unwrap_or(reference).max(reference);
    let lo = all.get(all.len() / 50).copied().unwrap_or(0.0).max(0.0).min(0.9 * hi);
    let bands = 12;
    let color = |x: f64| -> [u8; 3] {
        if x.is_finite() {
            render::fea_color((x - lo) / (hi - lo), bands)
        } else {
            render::MASK
        }
    };
    let pw = 170i64;
    let ph = (pw as f64 * (v1 - v0) / (u1 - u0)) as i64;
    let ncol = panels.len() as i64;
    let (top, gap, plot_h) = (40i64, 34i64, 300i64);
    let w = 20 + ncol * (pw + 20) + 110;
    let hgt = top + gap + ph + 40 + plot_h + 60;
    let mut cv = Canvas::new(w as usize, hgt as usize);
    cv.text(20, 10, title, 2, render::BLACK);
    let zmid = 4.5;
    let colors: [[u8; 3]; 7] = [[230, 120, 0], [200, 0, 0], [0, 120, 220], [0, 160, 0], [140, 0, 180], [0, 170, 170], [120, 120, 0]];
    let py0 = top + gap + ph + 50;
    let pl = Panel { x0: 70, y0: py0, w: w - 260, h: plot_h - 40, u0: v0, u1: v1, v0: lo * 0.95, v1: hi * 1.04 };
    for (k, m) in panels.iter().enumerate() {
        let p = Panel { x0: 20 + k as i64 * (pw + 20), y0: top + gap - 14, w: pw, h: ph, u0, u1, v0, v1 };
        cv.rect(p.x0, p.y0, p.x0 + p.w, p.y0 + p.h, render::GREY);
        let mut best = (f64::MIN, [0.0; 2]);
        for (j, &ti) in tris.iter().enumerate() {
            let q = uv[j];
            let px = [p.px(q[0][0], q[0][1]), p.px(q[1][0], q[1][1]), p.px(q[2][0], q[2][1])];
            let v = vals[k][j];
            cv.tri(px, v, p.clip(), &color);
            for c in 0..3 {
                if v[c].is_finite() && v[c] > best.0 {
                    best = (v[c], if *m == "shell" { chart.uv(centroid(&work.mesh.tris[ti])) } else { q[c] });
                }
            }
            // Profile dots: corners (element centroids for the flat shell)
            // within 0.6 h of mid-thickness.
            let pts: Vec<([f64; 2], f64)> =
                if *m == "shell" { vec![(chart.uv(centroid(&work.mesh.tris[ti])), v[0])] } else { (0..3).map(|c| (q[c], v[c])).collect() };
            for (qq, vv) in pts {
                if (qq[0] - zmid).abs() < 0.6 * f.grid.h && vv.is_finite() {
                    let a = pl.px(qq[1], vv.clamp(pl.v0, pl.v1));
                    let r = if *m == "shell" { 2 } else { 1 };
                    cv.rect(a[0] as i64 - r, a[1] as i64 - r, a[0] as i64 + r + 1, a[1] as i64 + r + 1, colors[k]);
                }
            }
        }
        if best.0 > f64::MIN {
            p.marker(&mut cv, best.1[0], best.1[1]);
        }
        cv.frame(p.x0, p.y0, p.x0 + p.w, p.y0 + p.h, render::BLACK);
        cv.text(p.x0, p.y0 - 12, &format!("{} {:.2} ({:+.1}%)", m.to_uppercase(), best.0, pct(best.0, reference)), 1, render::BLACK);
        cv.text(pl.x0 + pl.w + 10, pl.y0 + 14 * k as i64, m, 1, colors[k]);
    }
    render::legend(&mut cv, w - 90, top + gap, ph - 14, lo, hi, bands, "VM MPA");
    cv.text(20, top + gap + ph - 6, "U = Z (THICKNESS, CHAMFER-FACE-CHAMFER), V = ARC LENGTH ALONG THE WALL FROM ITS LOWER END", 1, render::BLACK);
    // Profile plot frame, ticks and the Ansys peak line.
    cv.frame(pl.x0, pl.y0, pl.x0 + pl.w, pl.y0 + pl.h, render::BLACK);
    for k in 0..=4 {
        let v = pl.v0 + (pl.v1 - pl.v0) * k as f64 / 4.0;
        let y = pl.px(v0, v)[1];
        cv.text(20, y as i64 - 3, &format!("{v:.1}"), 1, render::BLACK);
        let s = v0 + (v1 - v0) * k as f64 / 4.0;
        let x = pl.px(s, pl.v0)[0];
        cv.text(x as i64 - 12, pl.y0 + pl.h + 4, &format!("{s:.1}"), 1, render::BLACK);
    }
    let a = pl.px(v0, reference);
    let b = pl.px(v1, reference);
    for d in [-1.0, 0.0, 1.0] {
        cv.line([a[0], a[1] + d], [b[0], b[1] + d], render::BLACK);
    }
    cv.text(pl.x0 + pl.w + 10, pl.y0 + 14 * panels.len() as i64, &format!("ANSYS {reference:.2}"), 1, render::BLACK);
    cv.text(pl.x0, pl.y0 + pl.h + 18, &format!("VON MISES ALONG THE WALL AT MID-THICKNESS (Z = {zmid} +/- 0.6 H; SHELL: ELEMENT CENTROIDS), WALL LENGTH {:.1} MM", chart.len()), 1, render::BLACK);
    cv.save_png(path);
}

fn stats(f: &Fields, work: &Part, tris: &[usize], opts: &ShellOpts, readers: &[&str]) -> Vec<Stat> {
    readers.iter().map(|m| stat(&read(m, f, work, tris, opts))).collect()
}

fn scope_tris(hook: &Hook, work: &Part) -> Vec<usize> {
    (0..work.mesh.tris.len()).filter(|&i| hook.scope.contains(&work.face[i])).collect()
}

/// The full study. `hs` = ladder, `box_hs` ⊂ `hs` = §27 drivers,
/// `place_hs` ⊂ `hs` = placement-arm resolutions.
pub fn run(rows: &mut Rows, md: &mut String, hs: &[f64], box_hs: &[f64], place_hs: &[f64]) {
    let Some(hook) = load_hook() else {
        eprintln!("hook.bin missing: node scripts/stressbench/tess-variants.mjs CNCKTestHook.step target/stressbench-geom hook=auto");
        return;
    };
    let (rf, rp, rgci) = ansys_reference();
    let part = &hook.part;
    let work = working_mesh(part);
    let opts = ShellOpts::new(E_STEEL, NU, None);
    let chart = Chart::new(part, &hook.wall);
    let feature = scope_tris(&hook, &work);
    let bc0 = bcs(&hook, part, [0.0, -FORCE, 0.0]);
    let img_dir = crate::out_dir().join("stressbench-img");
    let _ = std::fs::create_dir_all(&img_dir);

    md.push_str("\n### Ansys hook study (CNCKTestHook, steel, fixed 1787 / 100 N −Y on 1826, von Mises on the throat wall 1823 + 1752/1822 and their chamfers)\n\n");
    md.push_str("**Ansys (PDF):**\n\n| mesh | size at face (mm) | max vM on face (MPa) | max \\|u\\| (mm) | min u_y (mm) |\n|---|---|---|---|---|\n");
    for a in ANSYS {
        md.push_str(&format!("| {} | {} | {:.3} | {:.7} | {:.7} |\n", a.0, a.1, a.2, a.3, a.4));
    }
    md.push_str(&format!(
        "\nReference = Richardson through the three tet meshes (1.5 / 0.8 / 0.4 mm at the face): **{rf:.3} MPa** (p = {rp:.2}, ±{rgci:.3} MPa = ±{:.2} %). Displacement references: the finest Ansys mesh. Working mesh: {} triangles, {} on the scoped faces; wall length {:.2} mm.\n",
        100.0 * rgci / rf,
        work.mesh.tris.len(),
        feature.len(),
        chart.len()
    ));
    rows.i("hookA.ref.vm", rf);
    rows.i("hookA.ref.p", rp);

    // ---- arm 1: ladder (+ arm 2: box at the listed drivers) ----
    let mut ladder: Vec<(f64, Vec<Stat>, (f64, f64))> = Vec::new();
    let mut tab = String::new();
    let mut box_md = String::new();
    let mut imgs = String::new();
    for &h in hs {
        let t0 = Instant::now();
        let grid = VoxelGrid::voxelize(&part.mesh, h);
        let run = solve(part, grid, &bc0);
        let mut f = Fields::new_vm(&run.grid, &run.u, &run.grid.scale, E_STEEL, NU);
        f.set_free(part, &bc0);
        let st = stats(&f, &work, &feature, &opts, &READERS);
        let (umax, uymin) = disp_checks(&f, &work, &|u| u);
        let tag = format!("hookA.ladder.h{h}");
        rows.i(&format!("{tag}.umax_pct"), pct(umax, U_REF));
        rows.i(&format!("{tag}.uymin_pct"), pct(uymin, UY_REF));
        rows.i(&format!("{tag}.solve_s"), run.secs);
        for (m, s) in READERS.iter().zip(&st) {
            rows.i(&format!("{tag}.{m}.pct"), pct(s.max, rf));
        }
        tab.push_str(&format!(
            "| {h} | {} | {}{} | {:.0} | {:+.2} | {:+.2} | {} |\n",
            run.solid,
            run.iters,
            if run.converged { "" } else { " (NC)" },
            run.secs,
            pct(umax, U_REF),
            pct(uymin, UY_REF),
            st.iter().map(|s| format!("{:.2} ({:+.1})", s.max, pct(s.max, rf))).collect::<Vec<_>>().join(" | ")
        ));
        println!(
            "  ladder h={h}: {} solid cells, {} it, {:.0} s solve, |u| {:+.2} %, vM {}",
            run.solid,
            run.iters,
            run.secs,
            pct(umax, U_REF),
            READERS.iter().zip(&st).map(|(m, s)| format!("{m} {:+.1}", pct(s.max, rf))).collect::<Vec<_>>().join(", ")
        );
        if [1.0, 0.5, 0.35, 0.25].iter().any(|&x| (x - h).abs() < 1e-9) {
            let file = format!("HA_ladder_h{h}.png");
            image(&f, &work, &feature, &chart, &opts, rf, &img_dir.join(&file), &format!("HOOK (ANSYS CASE): VON MISES ON THE THROAT WALL, VOXEL H={h}"));
            imgs.push_str(&format!("\n![hook h={h}](stressbench-img/{file})\n"));
        }
        if box_hs.iter().any(|&x| (x - h).abs() < 1e-9) {
            box_arm(rows, &mut box_md, &mut imgs, &hook, &work, &feature, &chart, &opts, &f, &run, &bc0, h, rf);
        }
        println!("  rung h={h} total {:.0} s", t0.elapsed().as_secs_f64());
        ladder.push((h, st, (umax, uymin)));
    }
    md.push_str("\n#### Ladder (app grid placement)\n\nPeak von Mises over the scoped faces, MPa (signed error vs the Ansys reference, %). |u| / u_y: error of Ansys's two deformation probes (%).\n\n");
    md.push_str(&format!("| h (mm) | solid cells | MG it | solve s | max \\|u\\| % | min u_y % | {} |\n|---|---|---|---|---|---|{}\n", READERS.join(" | "), "---|".repeat(READERS.len())));
    md.push_str(&tab);
    // Richardson limit per reader through the last three rungs.
    if ladder.len() >= 3 {
        let n = ladder.len();
        let hh = [ladder[n - 3].0, ladder[n - 2].0, ladder[n - 1].0];
        md.push_str(&format!("\nRichardson through h = {} / {} / {} (limit MPa, observed p, limit error vs Ansys %):\n\n| reader | limit | p | limit err % |\n|---|---|---|---|\n", hh[0], hh[1], hh[2]));
        for (k, m) in READERS.iter().enumerate() {
            let ff = [ladder[n - 3].1[k].max, ladder[n - 2].1[k].max, ladder[n - 1].1[k].max];
            match richardson3(hh, ff) {
                Some((lim, p)) => {
                    md.push_str(&format!("| {m} | {lim:.3} | {p:.2} | {:+.2} |\n", pct(lim, rf)));
                    rows.i(&format!("hookA.ladder.rich.{m}.pct"), pct(lim, rf));
                }
                None => md.push_str(&format!("| {m} | non-monotone ({:.3} / {:.3} / {:.3}) | – | – |\n", ff[0], ff[1], ff[2])),
            }
        }
    }
    // Hot-spot location (s along the wall, z) per reader.
    md.push_str("\nHot-spot location (s = arc length along the wall from its lower end, z; mm):\n\n");
    md.push_str(&format!("| h | {} |\n|---|{}\n", READERS.join(" | "), "---|".repeat(READERS.len())));
    for (h, st, _) in &ladder {
        md.push_str(&format!(
            "| {h} | {} |\n",
            st.iter().map(|s| { let q = chart.uv(s.at); format!("{:.1}, {:.1}", q[1], q[0]) }).collect::<Vec<_>>().join(" | ")
        ));
    }
    if !box_md.is_empty() {
        md.push_str("\n#### §27 box at the painted hot spot (shipping refine 4, ±8 coarse cells)\n\nPeak von Mises over the scoped triangles inside the box, 2 coarse cells clear of every cut face (signed error vs Ansys, %).\n\n");
        md.push_str(&format!("| driver h | box h | box cells | box s | clicked at (s, z) | {} |\n|---|---|---|---|---|{}\n", BOX_READERS.join(" | "), "---|".repeat(BOX_READERS.len())));
        md.push_str(&box_md);
    }
    md.push_str(&imgs);

    // ---- arm 3: placement ----
    for &h in place_hs {
        let Some(base) = ladder.iter().find(|l| (l.0 - h).abs() < 1e-9) else { continue };
        placement(rows, md, &hook, rf, h, base);
    }
}

#[allow(clippy::too_many_arguments)]
fn box_arm(
    rows: &mut Rows,
    md: &mut String,
    imgs: &mut String,
    hook: &Hook,
    work: &Part,
    feature: &[usize],
    chart: &Chart,
    opts: &ShellOpts,
    fc: &Fields,
    run: &Run,
    bcs: &[BcSpec],
    hc: f64,
    rf: f64,
) {
    // The user's click: the painted max on the scoped faces.
    let pst = stat(&read("painted", fc, work, feature, opts));
    let s = settings();
    let req = RefineRequest {
        mesh: &hook.part.mesh,
        global: &run.grid,
        u_global: &run.u,
        eps_global: None,
        bcs,
        settings: &s,
        accel: [0.0; 3],
        density: 7.85e-9,
        printed: None,
        center: pst.at,
        half_cells: 8,
        refine: 4,
        cell_cap: 12_000_000,
    };
    let t0 = Instant::now();
    let (plan, brun, _) = submodel::refine(&req).expect("refine");
    let box_s = t0.elapsed().as_secs_f64();
    let mut ff = Fields::new_vm(&brun.grid, &brun.u, &brun.eps, E_STEEL, NU);
    ff.set_free(&hook.part, bcs);
    let ftris: Vec<[f32; 9]> = feature.iter().map(|&i| work.mesh.tris[i]).collect();
    let keep = scored_tris(&brun.grid, &ftris, plan.lo, plan.hi, plan.open, 2.0 * hc, None);
    let inbox = |t: &[f32; 9]| (0..3).all(|d| centroid(t)[d] >= plan.lo[d] && centroid(t)[d] <= plan.hi[d]);
    let bfeat: Vec<usize> = feature.iter().enumerate().filter(|&(k, &i)| keep[k] && inbox(&work.mesh.tris[i])).map(|(_, &i)| i).collect();
    let mut cols = Vec::new();
    for m in BOX_READERS {
        let v = peak(&read(m, &ff, work, &bfeat, opts));
        rows.i(&format!("hookA.box.hc{hc}.{m}.pct"), pct(v, rf));
        cols.push(format!("{v:.2} ({:+.1})", pct(v, rf)));
    }
    rows.i(&format!("hookA.box.hc{hc}.box_s"), box_s);
    let q = chart.uv(pst.at);
    md.push_str(&format!("| {hc} | {} | {} | {box_s:.1} | {:.1}, {:.1} | {} |\n", plan.h, plan.cells, q[1], q[0], cols.join(" | ")));
    println!("  box hc={hc}: {} scored tris, {} cells, {box_s:.1} s", bfeat.len(), plan.cells);
    if (hc - 0.5).abs() < 1e-9 || (hc - 0.25).abs() < 1e-9 {
        let file = format!("HA_box_hc{hc}.png");
        image(&ff, work, &bfeat, chart, opts, rf, &crate::out_dir().join("stressbench-img").join(&file), &format!("HOOK: SECTION-27 BOX AT THE PAINTED HOT SPOT, DRIVER H={hc}, BOX H={}", plan.h));
        imgs.push_str(&format!("\n![hook box hc={hc}](stressbench-img/{file})\n"));
    }
}

/// Grid offsets (fractions of h, applied as a shift of the grid origin
/// relative to the part) and rotations (axis, degrees) of the placement arm.
pub(crate) const OFFSETS: [(&str, [f64; 3]); 8] = [
    ("off000", [0.0, 0.0, 0.0]),
    ("offx50", [0.5, 0.0, 0.0]),
    ("offy50", [0.0, 0.5, 0.0]),
    ("offz50", [0.0, 0.0, 0.5]),
    ("off252525", [0.25, 0.25, 0.25]),
    ("off505050", [0.5, 0.5, 0.5]),
    ("off755025", [0.75, 0.5, 0.25]),
    ("off126337", [0.125, 0.625, 0.375]),
];

pub(crate) fn rotations() -> Vec<(&'static str, &'static str, [f64; 3], f64)> {
    let n = (1.0f64 + 4.0 + 9.0).sqrt();
    vec![
        ("rz10", "Z 10 deg (in plane)", [0.0, 0.0, 1.0], 10.0),
        ("rz22", "Z 22.5 deg (in plane)", [0.0, 0.0, 1.0], 22.5),
        ("rz45", "Z 45 deg (in plane)", [0.0, 0.0, 1.0], 45.0),
        ("rx90", "X 90 deg (stood on edge)", [1.0, 0.0, 0.0], 90.0),
        ("rx30", "X 30 deg (tilted)", [1.0, 0.0, 0.0], 30.0),
        ("ry45", "Y 45 deg (tilted)", [0.0, 1.0, 0.0], 45.0),
        ("robl", "37 deg about (1,2,3)", [1.0 / n, 2.0 / n, 3.0 / n], 37.0),
    ]
}

fn placement(rows: &mut Rows, md: &mut String, hook: &Hook, rf: f64, h: f64, base: &(f64, Vec<Stat>, (f64, f64))) {
    let opts = ShellOpts::new(E_STEEL, NU, None);
    md.push_str(&format!(
        "\n#### Placement at h = {h} mm: grid offsets and rotations\n\nPeak von Mises error vs Ansys (%) per reader; |u| = max-deformation error (%). Offsets shift the grid origin by the given fraction of h relative to the part (bbox-aligned grid); rotations re-voxelize the rotated part with the app's grid rule and rotate the force with it.\n\n"
    ));
    let mut per: Vec<Vec<f64>> = vec![Vec::new(); READERS.len()];
    let mut umaxes: Vec<f64> = Vec::new();
    let mut push = |md: &mut String, label: &str, solid: usize, st: &[Stat], umax: f64, per: &mut Vec<Vec<f64>>| {
        let e: Vec<f64> = st.iter().map(|s| pct(s.max, rf)).collect();
        for (k, v) in e.iter().enumerate() {
            per[k].push(*v);
        }
        umaxes.push(pct(umax, U_REF));
        md.push_str(&format!("| {label} | {solid} | {:+.2} | {} |\n", pct(umax, U_REF), e.iter().map(|v| format!("{v:+.1}")).collect::<Vec<_>>().join(" | ")));
    };
    let part = &hook.part;
    let work = working_mesh(part);
    let feature = scope_tris(hook, &work);
    let bc0 = bcs(hook, part, [0.0, -FORCE, 0.0]);
    let (lo, _) = part.mesh.bounds().expect("empty");
    // The app's own grid is a placement of its own only when it differs from
    // offset (0, 0, 0) — when the part's extents are whole multiples of h the
    // bbox-centred X/Y and bottom-snapped Z rule IS the bbox-aligned grid.
    let app = VoxelGrid::voxelize(&part.mesh, h);
    let app_is_off0 = (0..3).all(|d| (app.origin[d] - lo[d]).abs() < 1e-9);
    if app_is_off0 {
        md.push_str("_The app's grid at this h coincides with offset (0, 0, 0) (the part's extents are whole multiples of h, Z snaps to the part's bottom), so it is that row._\n\n");
    }
    md.push_str(&format!("| placement | solid cells | \\|u\\| % | {} |\n|---|---|---|{}\n", READERS.join(" | "), "---|".repeat(READERS.len())));
    if !app_is_off0 {
        push(md, "app grid (ladder rung)", app.scale.iter().filter(|&&x| x > 0.0).count(), &base.1, base.2 .0, &mut per);
    }
    for (key, d) in OFFSETS {
        let o = [lo[0] - d[0] * h, lo[1] - d[1] * h, lo[2] - d[2] * h];
        let grid = voxelize_aligned(&part.mesh, h, o);
        let run = solve(part, grid, &bc0);
        let mut f = Fields::new_vm(&run.grid, &run.u, &run.grid.scale, E_STEEL, NU);
        f.set_free(part, &bc0);
        let st = stats(&f, &work, &feature, &opts, &READERS);
        let (umax, _) = disp_checks(&f, &work, &|u| u);
        for (m, s) in READERS.iter().zip(&st) {
            rows.i(&format!("hookA.place.h{h}.{key}.{m}.pct"), pct(s.max, rf));
        }
        println!("  place h={h} {key}: {}", READERS.iter().zip(&st).map(|(m, s)| format!("{m} {:+.1}", pct(s.max, rf))).collect::<Vec<_>>().join(", "));
        push(md, &format!("offset ({}, {}, {}) h", d[0], d[1], d[2]), run.solid, &st, umax, &mut per);
    }
    for (key, label, axis, deg) in rotations() {
        let ang = deg.to_radians();
        let rp = rotate_part(part, axis, ang);
        let rwork = working_mesh(&rp);
        let rfeat = scope_tris(hook, &rwork);
        let force = rotate_point([0.0, -FORCE, 0.0], axis, ang);
        let rbc = bcs(hook, &rp, force);
        let grid = VoxelGrid::voxelize(&rp.mesh, h);
        let run = solve(&rp, grid, &rbc);
        let mut f = Fields::new_vm(&run.grid, &run.u, &run.grid.scale, E_STEEL, NU);
        f.set_free(&rp, &rbc);
        let st = stats(&f, &rwork, &rfeat, &opts, &READERS);
        let (umax, _) = disp_checks(&f, &rwork, &|u| rotate_point(u, axis, -ang));
        for (m, s) in READERS.iter().zip(&st) {
            rows.i(&format!("hookA.place.h{h}.{key}.{m}.pct"), pct(s.max, rf));
        }
        println!("  place h={h} {key}: {}", READERS.iter().zip(&st).map(|(m, s)| format!("{m} {:+.1}", pct(s.max, rf))).collect::<Vec<_>>().join(", "));
        push(md, label, run.solid, &st, umax, &mut per);
    }
    let fmt_row = |name: &str, g: &dyn Fn(&[f64]) -> f64| -> String {
        format!("| **{name}** | | {:+.2} | {} |\n", g(&umaxes), per.iter().map(|v| format!("{:+.1}", g(v))).collect::<Vec<_>>().join(" | "))
    };
    let mn = |v: &[f64]| v.iter().copied().fold(f64::MAX, f64::min);
    let mx = |v: &[f64]| v.iter().copied().fold(f64::MIN, f64::max);
    let mean = |v: &[f64]| v.iter().sum::<f64>() / v.len() as f64;
    let sd = |v: &[f64]| {
        let m = v.iter().sum::<f64>() / v.len() as f64;
        (v.iter().map(|x| (x - m).powi(2)).sum::<f64>() / (v.len() as f64 - 1.0).max(1.0)).sqrt()
    };
    md.push_str(&fmt_row("min", &mn));
    md.push_str(&fmt_row("max", &mx));
    md.push_str(&fmt_row("mean", &mean));
    md.push_str(&fmt_row("std", &sd));
    md.push_str(&format!(
        "| **range (max−min)** | | {:.2} | {} |\n",
        mx(&umaxes) - mn(&umaxes),
        per.iter().map(|v| format!("{:.1}", mx(v) - mn(v))).collect::<Vec<_>>().join(" | ")
    ));
    for (k, m) in READERS.iter().enumerate() {
        rows.i(&format!("hookA.place.h{h}.{m}.range_pts"), mx(&per[k]) - mn(&per[k]));
        rows.i(&format!("hookA.place.h{h}.{m}.min_pct"), mn(&per[k]));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn richardson3_recovers_a_power_law() {
        let f = |h: f64| 10.0 - 0.7 * h.powf(1.6);
        let (lim, p) = richardson3([1.5, 0.8, 0.4], [f(1.5), f(0.8), f(0.4)]).unwrap();
        assert!((lim - 10.0).abs() < 1e-9 && (p - 1.6).abs() < 1e-6, "{lim} {p}");
    }
}

/// **Crease diagnostic**: the throat wall meets its chamfers at exactly 30°
/// (chamfer normals have |n_z| = 0.5), which is the A1u collocation cone and
/// the shell's crease-smoothing threshold. Splits each reader's max into the
/// crease vertices (z = 2 / 7), the face interior and the chamfers, on the
/// global field and in the §27 box, with A1u variants that isolate the crease
/// handling (cone, adaptive radius, traction).
pub fn crease_diag(md: &mut String, hcs: &[f64]) {
    use crate::a1u::A1uParams as U;
    let Some(hook) = load_hook() else { return };
    let (rf, _, _) = ansys_reference();
    let part = &hook.part;
    let work = working_mesh(part);
    let opts = ShellOpts::new(E_STEEL, NU, None);
    let chart = Chart::new(part, &hook.wall);
    let feature = scope_tris(&hook, &work);
    let bc0 = bcs(&hook, part, [0.0, -FORCE, 0.0]);
    let d = U::default();
    let variants: Vec<(&str, U)> = vec![
        ("A1u default", d),
        ("A1u cone 20 deg", U { colloc_cos: 20f64.to_radians().cos(), ..d }),
        ("A1u cone 40 deg", U { colloc_cos: 40f64.to_radians().cos(), ..d }),
        ("A1u fixed r 4.5 (no adapt)", U { adapt: 0.0, ..d }),
        ("A1u no traction (beta 0)", U { beta: 0.0, ..d }),
    ];
    md.push_str("\n#### Crease diagnostic (max per region, % vs Ansys; crease = vertices at z = 2 / 7)\n\nedge-proj = the crease reading with BOTH faces' tractions removed: at a convex edge between two free faces the stress is uniaxial along the edge, so von Mises = |t·σ·t| with t the edge direction (the wall's plan-view tangent).\n\n| field | reader | peak % @ (s, z) | crease % | crease edge-proj % | face interior % | chamfers % |\n|---|---|---|---|---|---|---|\n");
    for &hc in hcs {
        let grid = VoxelGrid::voxelize(&part.mesh, hc);
        let run = solve(part, grid, &bc0);
        let mut fc = Fields::new_vm(&run.grid, &run.u, &run.grid.scale, E_STEEL, NU);
        fc.set_free(part, &bc0);
        let pst = stat(&read("painted", &fc, &work, &feature, &opts));
        let s = settings();
        let req = RefineRequest {
            mesh: &part.mesh,
            global: &run.grid,
            u_global: &run.u,
            eps_global: None,
            bcs: &bc0,
            settings: &s,
            accel: [0.0; 3],
            density: 7.85e-9,
            printed: None,
            center: pst.at,
            half_cells: 8,
            refine: 4,
            cell_cap: 12_000_000,
        };
        let (plan, brun, _) = submodel::refine(&req).expect("refine");
        let mut ff = Fields::new_vm(&brun.grid, &brun.u, &brun.eps, E_STEEL, NU);
        ff.set_free(part, &bc0);
        let ftris: Vec<[f32; 9]> = feature.iter().map(|&i| work.mesh.tris[i]).collect();
        let keep = scored_tris(&brun.grid, &ftris, plan.lo, plan.hi, plan.open, 2.0 * hc, None);
        let inbox = |t: &[f32; 9]| (0..3).all(|d| centroid(t)[d] >= plan.lo[d] && centroid(t)[d] <= plan.hi[d]);
        let bfeat: Vec<usize> = feature.iter().enumerate().filter(|&(k, &i)| keep[k] && inbox(&work.mesh.tris[i])).map(|(_, &i)| i).collect();
        for (label, fld, tris) in [("global", &mut fc, &feature), ("box", &mut ff, &bfeat)] {
            let mut rowsv: Vec<(String, Vec<Sample>)> = vec![
                ("painted".into(), read("painted", fld, &work, tris, &opts)),
                ("shellS".into(), read("shellS", fld, &work, tris, &opts)),
            ];
            for (name, prm) in &variants {
                fld.a1u = *prm;
                rowsv.push((name.to_string(), read("A1u", fld, &work, tris, &opts)));
            }
            fld.a1u = d;
            for (name, smp) in rowsv {
                let region = |pred: &dyn Fn(f64) -> bool| smp.iter().filter(|x| x.v.is_finite() && pred(x.p[2])).map(|x| x.v).fold(f64::NAN, f64::max);
                let crease = region(&|z| (z - 2.0).abs() < 0.02 || (z - 7.0).abs() < 0.02);
                let inner = region(&|z| z > 2.02 && z < 6.98);
                let cham = region(&|z| z < 1.98 || z > 7.02);
                // |t·σ·t| at the crease, t = the wall tangent (the edge runs
                // along the wall curve at constant z). Readers without a
                // tensor (painted, shellS) carry zeros: no edge projection.
                let edge = smp
                    .iter()
                    .filter(|x| x.v.is_finite() && ((x.p[2] - 2.0).abs() < 0.02 || (x.p[2] - 7.0).abs() < 0.02) && x.s.iter().any(|&c| c != 0.0))
                    .map(|x| {
                        let t = chart.tangent(x.p);
                        (t[0] * t[0] * x.s[0] + t[1] * t[1] * x.s[1] + 2.0 * t[0] * t[1] * x.s[3]).abs()
                    })
                    .fold(f64::NAN, f64::max);
                let st = stat(&smp);
                let q = chart.uv(st.at);
                md.push_str(&format!(
                    "| {label} h={hc}{} | {name} | {:+.1} @ ({:.1}, {:.1}) | {:+.1} | {:+.1} | {:+.1} | {:+.1} |\n",
                    if label == "box" { format!(" (box h={})", plan.h) } else { String::new() },
                    pct(st.max, rf),
                    q[1],
                    q[0],
                    pct(crease, rf),
                    pct(edge, rf),
                    pct(inner, rf),
                    pct(cham, rf)
                ));
            }
        }
        println!("  crease diag hc={hc} done");
    }
}

/// One §27 box clicked at the painted max of `feature` on the global field
/// `fc` (the user's click): the box peak per [`BOX_READERS`] (MPa) over the
/// scoped triangles 2 coarse cells clear of the cut faces, and the box h.
#[allow(clippy::too_many_arguments)]
fn box_read(part: &Part, work: &Part, feature: &[usize], opts: &ShellOpts, fc: &Fields, run: &Run, bcs: &[BcSpec], hc: f64, readers: &[&str]) -> (Vec<f64>, f64) {
    let (ff, bfeat, bh) = box_fields(part, work, feature, opts, fc, run, bcs, hc);
    (readers.iter().map(|m| peak(&read(m, &ff, work, &bfeat, opts))).collect(), bh)
}

/// The §27 box clicked at the painted max of `feature` on `fc`: the box
/// field (von Mises mode, traction-free mask set), the scoped triangles
/// inside it 2 coarse cells clear of every cut face, and the box h.
#[allow(clippy::too_many_arguments)]
pub(crate) fn box_fields(part: &Part, work: &Part, feature: &[usize], opts: &ShellOpts, fc: &Fields, run: &Run, bcs: &[BcSpec], hc: f64) -> (Fields, Vec<usize>, f64) {
    let (brun, bfeat, plan, _) = box_solve(part, work, feature, opts, fc, run, bcs, hc);
    let mut ff = Fields::new_vm(&brun.grid, &brun.u, &brun.eps, E_STEEL, NU);
    ff.set_free(part, bcs);
    (ff, bfeat, plan.h)
}

/// [`box_fields`] before the read-back: the refined run, the scoped
/// triangles inside the box 2 coarse cells clear of every cut face, the plan
/// and the click point.
#[allow(clippy::too_many_arguments)]
pub(crate) fn box_solve(
    part: &Part,
    work: &Part,
    feature: &[usize],
    opts: &ShellOpts,
    fc: &Fields,
    run: &Run,
    bcs: &[BcSpec],
    hc: f64,
) -> (submodel::RefineRun, Vec<usize>, submodel::BoxPlan, [f64; 3]) {
    let pst = stat(&read("painted", fc, work, feature, opts));
    debug_assert!((run.grid.h - hc).abs() < 1e-12);
    box_at(part, work, feature, &run.grid, &run.u, None, bcs, pst.at, 8, 4)
}

/// One shipping §27 box (`submodel::refine`) driven by ANY field — the global
/// solve, or another box's run for a nested level: clicked at `click`,
/// `half_cells` driver cells either side, `refine` ∈ {2, 4, 8}. Returns the
/// run, the scoped triangles inside it 2 DRIVER cells clear of every cut
/// face, the plan and the (clamped) click.
#[allow(clippy::too_many_arguments)]
pub(crate) fn box_at(
    part: &Part,
    work: &Part,
    feature: &[usize],
    driver: &VoxelGrid,
    u: &[f32],
    eps: Option<&[f32]>,
    bcs: &[BcSpec],
    click: [f64; 3],
    half_cells: usize,
    refine: usize,
) -> (submodel::RefineRun, Vec<usize>, submodel::BoxPlan, [f64; 3]) {
    // A point on a face lying exactly on the grid's last node plane (a part
    // extent that is a whole multiple of h) indexes to cell n and the probe
    // refuses it (`OutsideGrid`); nudge the click 1e-9 h inside. A no-op for
    // every interior click.
    let g = driver;
    let top = [g.origin[0] + g.nx as f64 * g.h, g.origin[1] + g.ny as f64 * g.h, g.origin[2] + g.nz as f64 * g.h];
    let center: [f64; 3] = std::array::from_fn(|d| click[d].clamp(g.origin[d] + 1e-9 * g.h, top[d] - 1e-9 * g.h));
    let s = settings();
    let req = RefineRequest {
        mesh: &part.mesh,
        global: driver,
        u_global: u,
        eps_global: eps,
        bcs,
        settings: &s,
        accel: [0.0; 3],
        density: 7.85e-9,
        printed: None,
        center,
        half_cells,
        refine,
        cell_cap: 12_000_000,
    };
    let (plan, brun, _) = submodel::refine(&req).expect("refine");
    let ftris: Vec<[f32; 9]> = feature.iter().map(|&i| work.mesh.tris[i]).collect();
    let keep = scored_tris(&brun.grid, &ftris, plan.lo, plan.hi, plan.open, 2.0 * driver.h, None);
    let inbox = |t: &[f32; 9]| (0..3).all(|d| centroid(t)[d] >= plan.lo[d] && centroid(t)[d] <= plan.hi[d]);
    let bfeat: Vec<usize> = feature.iter().enumerate().filter(|&(k, &i)| keep[k] && inbox(&work.mesh.tris[i])).map(|(_, &i)| i).collect();
    (brun, bfeat, plan, center)
}

/// **Box over placements**: the placement arm again, each placement read
/// globally AND through a §27 box clicked at its own painted hot spot — does
/// the box remove the grid-placement scatter of the global field?
pub fn box_placement(rows: &mut Rows, md: &mut String, hs: &[f64], glob: &[&str], boxr: &[&str], tag: &str) {
    let Some(hook) = load_hook() else { return };
    let (rf, _, _) = ansys_reference();
    let opts = ShellOpts::new(E_STEEL, NU, None);
    for &h in hs {
        md.push_str(&format!(
            "\n#### §27 box over placements, driver h = {h} mm (refine 4, ±8 cells, clicked at each placement's painted max)\n\nPeak von Mises error vs Ansys (%). `box cells` is the number the app's probe card shows (raw scored-cell max).\n\n| placement | global {} | box {} |\n|---|{}{}\n",
            glob.join(" | global "),
            boxr.join(" | box "),
            "---|".repeat(glob.len()),
            "---|".repeat(boxr.len())
        ));
        let mut per: Vec<Vec<f64>> = vec![Vec::new(); glob.len() + boxr.len()];
        let mut cases: Vec<(String, String, Part, Option<[f64; 3]>, [f64; 3])> = Vec::new();
        let (lo, _) = hook.part.mesh.bounds().expect("empty");
        for (key, d) in OFFSETS {
            cases.push((key.into(), format!("offset ({}, {}, {}) h", d[0], d[1], d[2]), hook.part.clone(), Some([lo[0] - d[0] * h, lo[1] - d[1] * h, lo[2] - d[2] * h]), [0.0, -FORCE, 0.0]));
        }
        for (key, label, axis, deg) in rotations() {
            let ang = deg.to_radians();
            cases.push((key.into(), label.into(), rotate_part(&hook.part, axis, ang), None, rotate_point([0.0, -FORCE, 0.0], axis, ang)));
        }
        for (key, label, part, origin, force) in cases {
            let work = working_mesh(&part);
            let feature = scope_tris(&hook, &work);
            let bc = bcs(&hook, &part, force);
            let grid = match origin {
                Some(o) => voxelize_aligned(&part.mesh, h, o),
                None => VoxelGrid::voxelize(&part.mesh, h),
            };
            let run = solve(&part, grid, &bc);
            let mut f = Fields::new_vm(&run.grid, &run.u, &run.grid.scale, E_STEEL, NU);
            f.set_free(&part, &bc);
            let g: Vec<f64> = glob.iter().map(|m| pct(peak(&read(m, &f, &work, &feature, &opts)), rf)).collect();
            let (bv, _) = box_read(&part, &work, &feature, &opts, &f, &run, &bc, h, boxr);
            let b: Vec<f64> = bv.iter().map(|&v| pct(v, rf)).collect();
            for (k, v) in g.iter().chain(&b).enumerate() {
                per[k].push(*v);
            }
            for (m, v) in boxr.iter().zip(&b) {
                rows.i(&format!("{tag}.h{h}.{key}.{m}.pct"), *v);
            }
            md.push_str(&format!("| {label} | {} |\n", g.iter().chain(&b).map(|v| format!("{v:+.1}")).collect::<Vec<_>>().join(" | ")));
            println!("  boxplace h={h} {key}: global {}, box {}", g.iter().map(|v| format!("{v:+.1}")).collect::<Vec<_>>().join(" "), b.iter().map(|v| format!("{v:+.1}")).collect::<Vec<_>>().join(" "));
        }
        let mn = |v: &[f64]| v.iter().copied().fold(f64::MAX, f64::min);
        let mx = |v: &[f64]| v.iter().copied().fold(f64::MIN, f64::max);
        let mean = |v: &[f64]| v.iter().sum::<f64>() / v.len() as f64;
        let sd = |v: &[f64]| {
            let m = v.iter().sum::<f64>() / v.len() as f64;
            (v.iter().map(|x| (x - m).powi(2)).sum::<f64>() / (v.len() as f64 - 1.0).max(1.0)).sqrt()
        };
        for (name, g) in [("min", &mn as &dyn Fn(&[f64]) -> f64), ("max", &mx), ("mean", &mean), ("std", &sd)] {
            md.push_str(&format!("| **{name}** | {} |\n", per.iter().map(|v| format!("{:+.1}", g(v))).collect::<Vec<_>>().join(" | ")));
        }
        md.push_str(&format!("| **range (max−min)** | {} |\n", per.iter().map(|v| format!("{:.1}", mx(v) - mn(v))).collect::<Vec<_>>().join(" | ")));
        for (k, m) in boxr.iter().enumerate() {
            let v = &per[glob.len() + k];
            rows.i(&format!("{tag}.h{h}.{m}.range_pts"), mx(v) - mn(v));
            rows.i(&format!("{tag}.h{h}.{m}.min_pct"), mn(v));
            rows.i(&format!("{tag}.h{h}.{m}.mean_pct"), mean(v));
        }
    }
}

/// Stage-2 gate signal on the hook: A1eq's edge-aware curvature radius (in
/// box cells) at the A1eq peak of today's §27 box, at the app grid, per
/// driver — would a "refine again below N cells per radius" gate fire here?
pub fn gate_signal(md: &mut String, hcs: &[f64]) {
    let Some(hook) = load_hook() else { return };
    let part = &hook.part;
    let work = working_mesh(part);
    let opts = ShellOpts::new(E_STEEL, NU, None);
    let feature = scope_tris(&hook, &work);
    let bc0 = bcs(&hook, part, [0.0, -FORCE, 0.0]);
    md.push_str("\n#### Gate signal on the hook (app grid)\n\n| driver h | box h | A1eq peak (MPa) | ρ at the peak (box cells) | ρ (mm) |\n|---|---|---|---|---|\n");
    for &hc in hcs {
        let run = solve(part, VoxelGrid::voxelize(&part.mesh, hc), &bc0);
        let mut f = Fields::new_vm(&run.grid, &run.u, &run.grid.scale, E_STEEL, NU);
        f.set_free(part, &bc0);
        let (brun, bfeat, plan, _) = box_solve(part, &work, &feature, &opts, &f, &run, &bc0, hc);
        let mut bf = Fields::new_vm(&brun.grid, &brun.u, &brun.eps, E_STEEL, NU);
        bf.set_free(part, &bc0);
        let smp = read("A1eq", &bf, &work, &bfeat, &opts);
        let mut best = (f64::MIN, None);
        for (j, s) in smp.iter().enumerate() {
            if s.v.is_finite() && s.v > best.0 {
                best = (s.v, Some((bfeat[j / 3], j % 3)));
            }
        }
        let rho = best.1.map(|c| bf.rho_edges(&work, &bfeat, &[c])[0]).unwrap_or(f64::NAN);
        md.push_str(&format!("| {hc} | {} | {:.2} | {rho:.1} | {:.2} |\n", plan.h, best.0, rho * plan.h));
        println!("  hook gate hc={hc}: rho {rho:.1} box cells ({:.2} mm)", rho * plan.h);
    }
}

/// Stage 1.5 comparison image: the hook's §27 box at the app grid, drivers
/// 0.5 / 0.25, with the crease-rule candidates beside today's readers.
pub fn s15_images(md: &mut String) {
    let Some(hook) = load_hook() else { return };
    let (rf, _, _) = ansys_reference();
    let part = &hook.part;
    let work = working_mesh(part);
    let opts = ShellOpts::new(E_STEEL, NU, None);
    let chart = Chart::new(part, &hook.wall);
    let feature = scope_tris(&hook, &work);
    let bc0 = bcs(&hook, part, [0.0, -FORCE, 0.0]);
    for hc in [0.5, 0.25] {
        let run = solve(part, VoxelGrid::voxelize(&part.mesh, hc), &bc0);
        let mut f = Fields::new_vm(&run.grid, &run.u, &run.grid.scale, E_STEEL, NU);
        f.set_free(part, &bc0);
        let (ff, bfeat, bh) = box_fields(part, &work, &feature, &opts, &f, &run, &bc0, hc);
        let file = format!("S15_hook_box_hc{hc}.png");
        image_with(
            &["painted", "shell", "shellS", "A1u", "A1e", "A1es", "A1eq"],
            &ff,
            &work,
            &bfeat,
            &chart,
            &opts,
            rf,
            &crate::out_dir().join("stressbench-img").join(&file),
            &format!("HOOK SECTION-27 BOX, DRIVER H={hc}, BOX H={bh}: CREASE-RULE CANDIDATES"),
        );
        md.push_str(&format!("
![hook box candidates hc={hc}](stressbench-img/{file})
"));
    }
}

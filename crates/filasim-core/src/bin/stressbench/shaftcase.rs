// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 Stefan Hermann (CNC Kitchen) <stefan@cnckitchen.com>

//! Status-quo ladders on the stepped-shaft cases (T7 real/synthetic, T8):
//! production voxelize → `assemble` → MGCG solve → every reader → signed
//! peak error, percentiles, path-L2 along the fillet, hot-spot location, and
//! one comparison image per (case, load case, h) with all methods on ONE
//! colour scale beside the extrapolated axisymmetric reference.

use crate::axiref::{shaft_ladder, shaft_surface, AxiSurface, Shaft, ShaftLoad};
use crate::geom::{centroid, cyl_x, Part, Profile};
use crate::metrics::{self, percentile, pct};
use crate::readers::{read, surface_values, working_mesh, Fields, Sample};
use crate::render::{self, Canvas, Panel};
use crate::tsv::Rows;
use filasim_core::attach::{assemble, BcKind, BcSpec};
use filasim_core::surfshell::ShellOpts;
use filasim_core::{pad_for_levels, SolveSettings, VoxelGrid};
use std::f64::consts::PI;
use std::time::Instant;

pub const E0: f64 = 2400.0;

pub struct ShaftCase {
    pub id: String,
    pub shaft: Shaft,
    pub part: Part,
    pub fillet_face: u32,
    pub nu: f64,
    pub loads: Vec<(&'static str, ShaftLoad)>,
}

/// Reference for one load case: extrapolated peak, its uncertainty, where it
/// sits, and the finest-level surface field.
pub struct ShaftRef {
    pub s1: f64,
    pub gci_pct: f64,
    pub at_s: f64,
    pub at_theta: f64,
    pub axisymmetric: bool,
    pub surf: AxiSurface,
}

pub fn reference(c: &ShaftCase, load: ShaftLoad, levels: u32) -> ShaftRef {
    let (rungs, r1, _) = shaft_ladder(&c.shaft, load, E0, c.nu, levels);
    let last = rungs.last().unwrap();
    let prof = profile(c);
    ShaftRef {
        s1: r1.best(),
        gci_pct: 100.0 * r1.uncertainty(),
        at_s: prof.arclen(last.at.1, last.at.0),
        at_theta: last.at.2,
        axisymmetric: load.harmonic().n == 0,
        surf: shaft_surface(&c.shaft, load, E0, c.nu, levels),
    }
}

fn profile(c: &ShaftCase) -> Profile {
    let s = c.shaft;
    Profile::shaft(s.rb, s.rs, s.rf, s.zs, s.len)
}

/// The BCs the voxel model gets — the same loads the reference applies.
pub fn bcs_for(part: &Part, len: f64, load: ShaftLoad) -> Vec<BcSpec> {
    let fixed = crate::geom::tris_where(&part.mesh, |c| c[0] <= 1e-6);
    let tip = crate::geom::tris_where(&part.mesh, |c| c[0] >= len - 1e-6);
    assert!(!fixed.is_empty() && !tip.is_empty(), "end caps not found");
    let kind = match load {
        ShaftLoad::Axial(f) => BcKind::Force([f, 0.0, 0.0]),
        // Reference θ = 0 is the force direction; model φ = atan2(z, y) = 0 is +y.
        ShaftLoad::Shear(f) => BcKind::Force([0.0, f, 0.0]),
        ShaftLoad::Torque(t) => BcKind::Moment([t, 0.0, 0.0]),
        // Reference moment puts tension on θ = 0 (+y): M about −z.
        ShaftLoad::Moment(m) => BcKind::Moment([0.0, 0.0, -m]),
    };
    vec![BcSpec { kind: BcKind::Fixed, tris: fixed }, BcSpec { kind, tris: tip }]
}

pub struct Solved {
    pub grid: VoxelGrid,
    pub u: Vec<f32>,
    pub iters: usize,
    pub secs: f64,
    pub vox_secs: f64,
    pub converged: bool,
}

pub fn solve(part: &Part, grid_raw: VoxelGrid, vox_secs: f64, bcs: &[BcSpec], nu: f64) -> Solved {
    let s = SolveSettings { e0: E0, nu, tol: 1e-8, max_iter: 4000, ..Default::default() };
    let (pg, levels) = pad_for_levels(&grid_raw, s.max_levels);
    let t0 = Instant::now();
    let asm = assemble(&part.mesh, &pg, bcs, None, &s).expect("assemble");
    let sol = filasim_core::solve_nodes(&pg, levels, &asm.problem, &s).expect("solve");
    Solved {
        grid: pg,
        u: sol.u,
        iters: sol.iterations,
        secs: t0.elapsed().as_secs_f64(),
        vox_secs,
        converged: sol.converged,
    }
}

/// Peak statistics of one reader.
pub struct Stat {
    pub n: usize,
    pub max: f64,
    pub p999: f64,
    pub p99: f64,
    pub at: [f64; 3],
}

pub fn stat(samples: &[Sample]) -> Stat {
    let vals: Vec<f64> = samples.iter().map(|s| s.v).collect();
    let mut best = (f64::MIN, [0.0; 3]);
    for s in samples {
        if s.v.is_finite() && s.v > best.0 {
            best = (s.v, s.p);
        }
    }
    // A reader with no finite sample reports NaN, not f64::MIN.
    let max = if best.0 == f64::MIN { f64::NAN } else { best.0 };
    Stat { n: samples.len(), max, p999: percentile(&vals, 0.999), p99: percentile(&vals, 0.99), at: best.1 }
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

/// One rung of one load case: all readers, metrics rows, one image.
#[allow(clippy::too_many_arguments)]
pub fn run_rung(
    c: &ShaftCase,
    lc: &str,
    load: ShaftLoad,
    rf: &ShaftRef,
    h: f64,
    rows: &mut Rows,
    md: &mut String,
    img_dir: &std::path::Path,
) -> Vec<(String, f64)> {
    let t0 = Instant::now();
    let grid = VoxelGrid::voxelize(&c.part.mesh, h);
    let vox = t0.elapsed().as_secs_f64();
    let bcs = bcs_for(&c.part, c.shaft.len, load);
    let sv = solve(&c.part, grid, vox, &bcs, c.nu);
    let mut f = Fields::new(&sv.grid, &sv.u, &sv.grid.scale, E0, c.nu);
    f.set_free(&c.part, &bcs);
    let work = working_mesh(&c.part);
    let feature: Vec<usize> = (0..work.mesh.tris.len()).filter(|&i| work.face[i] == c.fillet_face).collect();
    let opts = ShellOpts::new(E0, c.nu, None);
    let prof = profile(c);
    let key = format!("{}.{lc}.h{h}", c.id);
    let rs = c.shaft.rs;
    let rfil = c.shaft.rf;

    // Hot-spot frame: reference angle for bending, the painted peak's angle
    // otherwise (the field is axisymmetric, any meridian is the peak's).
    let painted = read("painted", &f, &work, &feature, &opts);
    let phi_c = if rf.axisymmetric {
        let st = stat(&painted);
        cyl_x(st.at).1
    } else {
        rf.at_theta
    };

    let mut out = Vec::new();
    md.push_str(&format!(
        "\n| {} {lc} h={h} ({:.1} c/r_f) | n | max | err % | p99.9 err % | p99 err % | loc err (cells) | path-L2 % |\n|---|---|---|---|---|---|---|---|\n",
        c.id,
        rfil / h
    ));
    for m in crate::readers::METHODS {
        let tr0 = Instant::now();
        let smp = if m == "painted" { painted.clone() } else { read(m, &f, &work, &feature, &opts) };
        rows.i(&format!("{key}.{m}.read_s"), tr0.elapsed().as_secs_f64());
        if smp.is_empty() {
            md.push_str(&format!("| {m} | 0 | - | - | - | - | - | - |\n"));
            continue;
        }
        let st = stat(&smp);
        let (rho, phi) = cyl_x(st.at);
        let s_at = prof.arclen(st.at[0], rho);
        let dloc = if rf.axisymmetric {
            (s_at - rf.at_s).abs()
        } else {
            ((s_at - rf.at_s).powi(2) + (rs * wrap(phi - rf.at_theta)).powi(2)).sqrt()
        };
        // Path-L2 along the fillet at the hot-spot meridian.
        let path = path_l2(m, &f, &work, &feature, &opts, &prof, rf, phi_c, c);
        let e = pct(st.max, rf.s1);
        md.push_str(&format!(
            "| {m} | {} | {:.3} | {:+.2} | {:+.2} | {:+.2} | {:.2} | {:.2} |\n",
            st.n,
            st.max,
            e,
            pct(st.p999, rf.s1),
            pct(st.p99, rf.s1),
            dloc / h,
            path
        ));
        rows.i(&format!("{key}.{m}.peak_err_pct"), e);
        rows.i(&format!("{key}.{m}.p999_err_pct"), pct(st.p999, rf.s1));
        rows.i(&format!("{key}.{m}.p99_err_pct"), pct(st.p99, rf.s1));
        rows.i(&format!("{key}.{m}.loc_err_cells"), dloc / h);
        rows.i(&format!("{key}.{m}.path_l2_pct"), path);
        out.push((m.to_string(), e));
    }
    // Traction residual ‖σ·n‖/σ_ref on the (traction-free) fillet for the
    // tensor readers — reference-free (the shell is zero by construction).
    let mut tr = String::new();
    for m in ["mapT", "mapF3"] {
        let smp = read(m, &f, &work, &feature, &opts);
        let mut res = Vec::new();
        for (k, sm) in smp.iter().enumerate() {
            if !sm.v.is_finite() {
                continue;
            }
            let n = crate::geom::tri_normal(&work.mesh.tris[feature[k / 3]]);
            let s6 = sm.s;
            let t = [
                s6[0] * n[0] + s6[3] * n[1] + s6[5] * n[2],
                s6[3] * n[0] + s6[1] * n[1] + s6[4] * n[2],
                s6[5] * n[0] + s6[4] * n[1] + s6[2] * n[2],
            ];
            res.push(100.0 * (t[0] * t[0] + t[1] * t[1] + t[2] * t[2]).sqrt() / rf.s1);
        }
        let (r, mx) = (metrics::rms(&res), metrics::max_finite(&res));
        rows.i(&format!("{key}.{m}.traction_rms_pct"), r);
        rows.i(&format!("{key}.{m}.traction_max_pct"), mx);
        tr.push_str(&format!("{m} RMS {r:.1} % / MAX {mx:.1} %; "));
    }
    md.push_str(&format!("\ntraction residual ‖σ·n‖/σ_ref on the fillet: {tr}shell 0 by construction\n"));
    md.push_str(&format!(
        "\nsolve: {} cells ({} solid), {} MGCG iters, {:.2} s solve, {:.2} s voxelize, converged={}\n",
        sv.grid.cell_count(),
        sv.grid.solid_count(),
        sv.iters,
        sv.secs,
        sv.vox_secs,
        sv.converged
    ));
    rows.i(&format!("{key}.iters"), sv.iters as f64);
    rows.i(&format!("{key}.solve_s"), sv.secs);
    rows.i(&format!("{key}.u_hash"), (metrics::hash_f32(&sv.u) % 1_000_000_007) as f64);

    let file = format!("{}_{}_h{}.png", c.id, lc, h).replace(' ', "_");
    image(c, &f, &work, &feature, &opts, &prof, rf, phi_c, h, &img_dir.join(&file), &format!("{} {lc} h={h}", c.id), None);
    md.push_str(&format!("\n![{} {lc} h={h}](stressbench-img/{file})\n", c.id));
    out
}

/// RMS over the fillet arc (at meridian `phi`) of (method − reference) as a
/// percentage of the reference PEAK. The shell is binned from triangles whose
/// centroid lies within a narrow band of the meridian.
#[allow(clippy::too_many_arguments)]
fn path_l2(m: &str, f: &Fields, work: &Part, feature: &[usize], opts: &ShellOpts, prof: &Profile, rf: &ShaftRef, phi: f64, c: &ShaftCase) -> f64 {
    let sf0 = prof.arclen(c.shaft.zs, c.shaft.rs + c.shaft.rf);
    let sf1 = prof.arclen(c.shaft.zs + c.shaft.rf, c.shaft.rs);
    let mut d = Vec::new();
    if m == "shell" || m.starts_with("cells") || m.starts_with("A1") || m == "A3" {
        let smp = read(m, f, work, feature, opts);
        let band = 0.75 * f.grid.h / c.shaft.rs;
        for s in smp {
            let (rho, ph) = cyl_x(s.p);
            if wrap(ph - phi).abs() > band {
                continue;
            }
            let sa = prof.arclen(s.p[0], rho);
            if sa < sf0 || sa > sf1 {
                continue;
            }
            d.push((s.v - rf.surf.s1(sa, phi)) / rf.s1 * 100.0);
        }
    } else {
        for k in 0..=64 {
            let sa = sf0 + (sf1 - sf0) * k as f64 / 64.0;
            let q = prof.at(sa);
            let p = [q[0], q[1] * phi.cos(), q[1] * phi.sin()];
            let v = match m {
                "painted" => f.painted_at(p),
                "nearest" => f.nearest_cell(p).map(|ci| f.s1_cells[ci] as f64).unwrap_or(f64::NAN),
                "mapT" => f.tensor_at(p, false).map(|s| filasim_core::stress::principals(s)[0]).unwrap_or(f64::NAN),
                "mapF3" => f.tensor_at(p, true).map(|s| filasim_core::stress::principals(s)[0]).unwrap_or(f64::NAN),
                _ => f64::NAN,
            };
            d.push((v - rf.surf.s1(sa, phi)) / rf.s1 * 100.0);
        }
    }
    metrics::rms(&d)
}

const PANEL_METHODS: [&str; 7] = ["nearest", "painted", "mapT", "shell", "shellS", "A1", "A1u"];

/// The comparison image: reference + five surface readers on the unrolled
/// fillet (u = meridional arc length, v = r_small · Δφ), shared banded legend,
/// peak marker per panel, and a profile plot along the hot-spot meridian.
#[allow(clippy::too_many_arguments)]
pub fn image(
    c: &ShaftCase,
    f: &Fields,
    work: &Part,
    feature: &[usize],
    opts: &ShellOpts,
    prof: &Profile,
    rf: &ShaftRef,
    phi_c: f64,
    h: f64,
    path: &std::path::Path,
    title: &str,
    clip: Option<([f64; 3], [f64; 3])>,
) {
    let rfl = c.shaft.rf;
    let rs = c.shaft.rs;
    let sf0 = prof.arclen(c.shaft.zs, rs + rfl);
    let sf1 = prof.arclen(c.shaft.zs + rfl, rs);
    let (u0, u1) = (sf0 - 1.5 * rfl, sf1 + 1.5 * rfl);
    let (v0, v1) = (-2.5 * rfl, 2.5 * rfl);
    let chart = |p: [f64; 3]| -> [f64; 2] {
        let (rho, ph) = cyl_x(p);
        [prof.arclen(p[0], rho), rs * wrap(ph - phi_c)]
    };
    // Triangles of the working mesh inside the window (all faces).
    // A submodel box field only exists inside its box: clip to it.
    let inside = |c: [f64; 3]| clip.map_or(true, |(lo, hi)| (0..3).all(|d| c[d] >= lo[d] && c[d] <= hi[d]));
    let tris: Vec<usize> = (0..work.mesh.tris.len())
        .filter(|&i| {
            let cc = centroid(&work.mesh.tris[i]);
            let q = chart(cc);
            q[0] > u0 - rfl && q[0] < u1 + rfl && q[1] > v0 - rfl && q[1] < v1 + rfl && inside(cc)
        })
        .collect();
    let mut fmask = vec![false; work.mesh.tris.len()];
    for &i in feature {
        fmask[i] = true;
    }
    let vals: Vec<Vec<[f64; 3]>> =
        PANEL_METHODS.iter().map(|m| surface_values(m, f, work, &tris, &fmask, opts)).collect();
    // Colour range: reference minimum in the window .. max(reference, readers).
    let mut lo = f64::MAX;
    for k in 0..=40 {
        for j in 0..=20 {
            let u = u0 + (u1 - u0) * k as f64 / 40.0;
            let v = v0 + (v1 - v0) * j as f64 / 20.0;
            lo = lo.min(rf.surf.s1(u, phi_c + v / rs));
        }
    }
    let mut hi = rf.s1;
    for vs in &vals {
        for (k, &ti) in tris.iter().enumerate() {
            if fmask[ti] {
                for &x in &vs[k] {
                    if x.is_finite() {
                        hi = hi.max(x);
                    }
                }
            }
        }
    }
    let lo = lo.min(hi * 0.5).max(0.0).min(hi * 0.9);
    let bands = 12;
    let color = |x: f64| -> [u8; 3] {
        if x.is_finite() {
            render::fea_color((x - lo) / (hi - lo), bands)
        } else {
            render::MASK
        }
    };
    let (pw, ph) = (260i64, (260.0 * (v1 - v0) / (u1 - u0)) as i64);
    let ncol = 4i64;
    let top = 40i64;
    let gap = 34i64;
    let rows_n = 2i64;
    let plot_h = 260i64;
    let w = 20 + ncol * (pw + 20) + 120;
    let hgt = top + rows_n * (ph + gap) + plot_h + 60;
    let mut cv = Canvas::new(w as usize, hgt as usize);
    cv.text(20, 10, title, 2, render::BLACK);
    let panel = |k: i64| -> Panel {
        let (col, row) = (k % ncol, k / ncol);
        Panel { x0: 20 + col * (pw + 20), y0: top + gap + row * (ph + gap) - 14, w: pw, h: ph, u0, u1, v0, v1 }
    };
    // Reference panel (per pixel).
    let p0 = panel(0);
    for y in p0.y0..p0.y0 + p0.h {
        for x in p0.x0..p0.x0 + p0.w {
            let q = p0.world(x as f64 + 0.5, y as f64 + 0.5);
            cv.set(x, y, color(rf.surf.s1(q[0], phi_c + q[1] / rs)));
        }
    }
    let ref_v = if rf.axisymmetric { 0.0 } else { rs * wrap(rf.at_theta - phi_c) };
    p0.marker(&mut cv, rf.at_s, ref_v);
    cv.frame(p0.x0, p0.y0, p0.x0 + p0.w, p0.y0 + p0.h, render::BLACK);
    cv.text(p0.x0, p0.y0 - 12, &format!("REFERENCE {:.2}", rf.s1), 1, render::BLACK);
    for (k, m) in PANEL_METHODS.iter().enumerate() {
        let p = panel(k as i64 + 1);
        cv.rect(p.x0, p.y0, p.x0 + p.w, p.y0 + p.h, render::GREY);
        let mut best = (f64::MIN, [0.0; 2]);
        for (j, &ti) in tris.iter().enumerate() {
            let t = &work.mesh.tris[ti];
            let q: [[f64; 2]; 3] = std::array::from_fn(|v| chart([t[3 * v] as f64, t[3 * v + 1] as f64, t[3 * v + 2] as f64]));
            if (q[0][1] - q[1][1]).abs() > PI * rs || (q[1][1] - q[2][1]).abs() > PI * rs {
                continue; // straddles the unroll seam
            }
            let pxq = [p.px(q[0][0], q[0][1]), p.px(q[1][0], q[1][1]), p.px(q[2][0], q[2][1])];
            let v = vals[k][j];
            cv.tri(pxq, v, p.clip(), &color);
            if fmask[ti] {
                for vv in 0..3 {
                    if v[vv].is_finite() && v[vv] > best.0 {
                        best = (v[vv], if *m == "shell" { chart(centroid(t)) } else { q[vv] });
                    }
                }
            }
        }
        if best.0 > f64::MIN {
            p.marker(&mut cv, best.1[0], best.1[1]);
        }
        cv.frame(p.x0, p.y0, p.x0 + p.w, p.y0 + p.h, render::BLACK);
        let e = if best.0 > f64::MIN { pct(best.0, rf.s1) } else { f64::NAN };
        cv.text(p.x0, p.y0 - 12, &format!("{} {:.2} ({:+.1}%)", m.to_uppercase(), best.0, e), 1, render::BLACK);
    }
    // Fillet extent ticks on every panel.
    for k in 0..8 {
        let p = panel(k);
        for s in [sf0, sf1] {
            let a = p.px(s, v0);
            cv.line([a[0], a[1]], [a[0], a[1] - 6.0], render::BLACK);
        }
    }
    render::legend(&mut cv, w - 100, top + gap, rows_n * (ph + gap) - gap, lo, hi, bands, "S1 MPA");
    cv.text(20, top + rows_n * (ph + gap) + 4, &format!("U = ARC LENGTH ALONG PROFILE, V = R_SMALL X DPHI, CELL H={h}. TICKS = FILLET ENDS"), 1, render::BLACK);

    // Profile plot along the hot-spot meridian.
    let py0 = top + rows_n * (ph + gap) + 24;
    let pl = Panel { x0: 70, y0: py0, w: w - 200, h: plot_h - 40, u0, u1, v0: lo * 0.9, v1: hi * 1.05 };
    cv.frame(pl.x0, pl.y0, pl.x0 + pl.w, pl.y0 + pl.h, render::BLACK);
    for k in 0..=4 {
        let v = pl.v0 + (pl.v1 - pl.v0) * k as f64 / 4.0;
        let y = pl.px(u0, v)[1];
        cv.text(10, y as i64 - 3, &format!("{v:.1}"), 1, render::BLACK);
    }
    let colors: [[u8; 3]; 7] = [[230, 120, 0], [200, 0, 0], [0, 120, 220], [0, 160, 0], [140, 0, 180], [0, 170, 170], [120, 120, 0]];
    let mut prev: Option<[f64; 2]> = None;
    for k in 0..=200 {
        let s = u0 + (u1 - u0) * k as f64 / 200.0;
        let q = pl.px(s, rf.surf.s1(s, phi_c));
        if let Some(pq) = prev {
            for d in [-1.0, 0.0, 1.0] {
                cv.line([pq[0], pq[1] + d], [q[0], q[1] + d], render::BLACK);
            }
        }
        prev = Some(q);
    }
    for (k, m) in PANEL_METHODS.iter().enumerate() {
        let col = colors[k];
        if m.starts_with("shell") || m.starts_with("A1") {
            let sel: Vec<usize> = tris.clone();
            let sv = surface_values(m, f, work, &sel, &fmask, opts);
            for (j, &ti) in sel.iter().enumerate() {
                let t = &work.mesh.tris[ti];
                // Flat shell: one value per triangle at its centroid; smoothed:
                // one value per corner at the corner.
                let pts: Vec<([f64; 2], f64)> = if *m == "shell" {
                    vec![(chart(centroid(t)), sv[j][0])]
                } else {
                    (0..3).map(|k| (chart([t[3 * k] as f64, t[3 * k + 1] as f64, t[3 * k + 2] as f64]), sv[j][k])).collect()
                };
                for (q, v) in pts {
                    if q[1].abs() < 0.6 * h && v.is_finite() && q[0] >= u0 && q[0] <= u1 {
                        let p = pl.px(q[0], v.clamp(pl.v0, pl.v1));
                        let r = if *m == "shell" { 2 } else { 1 };
                        cv.rect(p[0] as i64 - r, p[1] as i64 - r, p[0] as i64 + r + 1, p[1] as i64 + r + 1, col);
                    }
                }
            }
        } else {
            let mut prev: Option<[f64; 2]> = None;
            for i in 0..=300 {
                let s = u0 + (u1 - u0) * i as f64 / 300.0;
                let qq = prof.at(s);
                let p3 = [qq[0], qq[1] * phi_c.cos(), qq[1] * phi_c.sin()];
                let v = match *m {
                    "painted" => f.painted_at(p3),
                    "nearest" => f.nearest_cell(p3).map(|ci| f.s1_cells[ci] as f64).unwrap_or(f64::NAN),
                    "mapT" => f.tensor_at(p3, false).map(|s| filasim_core::stress::principals(s)[0]).unwrap_or(f64::NAN),
                    "mapF3" => f.tensor_at(p3, true).map(|s| filasim_core::stress::principals(s)[0]).unwrap_or(f64::NAN),
                    _ => f64::NAN,
                };
                if !v.is_finite() {
                    prev = None;
                    continue;
                }
                let q = pl.px(s, v.clamp(pl.v0, pl.v1));
                if let Some(pq) = prev {
                    cv.line(pq, q, col);
                }
                prev = Some(q);
            }
        }
        cv.text(pl.x0 + pl.w + 10, pl.y0 + 14 * k as i64, m, 1, col);
    }
    cv.text(pl.x0 + pl.w + 10, pl.y0 + 14 * 7, "REFERENCE", 1, render::BLACK);
    for s in [sf0, sf1] {
        let a = pl.px(s, pl.v0);
        cv.line([a[0], a[1]], [a[0], a[1] - 8.0], render::BLACK);
    }
    cv.text(pl.x0, pl.y0 + pl.h + 6, "S1 ALONG THE PROFILE AT THE HOT-SPOT MERIDIAN (SHELL/SHELLS: ELEMENTS/CORNERS WITHIN 0.6 H)", 1, render::BLACK);
    cv.save_png(path);
}

/// **A1 variant grading** on one shaft load case: one solve per rung, every
/// variant read on the SAME field, against the extrapolated reference. Peak
/// error, path-L2 along the hot-spot meridian and the blank share of the
/// fillet vertices, beside the status-quo shell / shellS / painted.
pub fn a1_variants(c: &ShaftCase, lc: &str, load: ShaftLoad, hs: &[f64], variants: &[(String, crate::a1::A1Params)], uvariants: &[(String, crate::a1u::A1uParams)], md: &mut String) {
    let rf = reference(c, load, 3);
    let prof = profile(c);
    let opts = ShellOpts::new(E0, c.nu, None);
    md.push_str(&format!("\n#### {} {lc}: reference {:.3} MPa; cell: peak err % / path-L2 % (blank %)\n\n| variant |", c.id, rf.s1));
    for &h in hs {
        md.push_str(&format!(" h={h} ({:.1} c/r) |", c.shaft.rf / h));
    }
    md.push_str("\n|---|");
    for _ in hs {
        md.push_str("---|");
    }
    md.push('\n');
    let mut table: Vec<Vec<String>> = vec![Vec::new(); variants.len() + uvariants.len() + 4];
    for &h in hs {
        let grid = VoxelGrid::voxelize(&c.part.mesh, h);
        let bcs = bcs_for(&c.part, c.shaft.len, load);
        let sv = solve(&c.part, grid, 0.0, &bcs, c.nu);
        let mut f = Fields::new(&sv.grid, &sv.u, &sv.grid.scale, E0, c.nu);
        f.set_free(&c.part, &bcs);
        let work = working_mesh(&c.part);
        let feature: Vec<usize> = (0..work.mesh.tris.len()).filter(|&i| work.face[i] == c.fillet_face).collect();
        let painted = read("painted", &f, &work, &feature, &opts);
        let phi_c = if rf.axisymmetric { cyl_x(stat(&painted).at).1 } else { rf.at_theta };
        for (k, m) in ["painted", "shell", "shellS", "A1h"].iter().enumerate() {
            let st = stat(&read(m, &f, &work, &feature, &opts));
            let path = if *m == "shellS" || *m == "A1h" { f64::NAN } else { path_l2(m, &f, &work, &feature, &opts, &prof, &rf, phi_c, c) };
            table[k].push(format!("{:+.1} / {:.1}", pct(st.max, rf.s1), path));
        }
        for (k, (_, prm)) in variants.iter().enumerate() {
            f.a1 = *prm;
            let smp = read("A1", &f, &work, &feature, &opts);
            let blank = smp.iter().filter(|s| !s.v.is_finite()).count() as f64 / smp.len().max(1) as f64;
            let st = stat(&smp);
            let path = path_l2("A1", &f, &work, &feature, &opts, &prof, &rf, phi_c, c);
            table[k + 4].push(format!("{:+.1} / {:.1}{}", pct(st.max, rf.s1), path, if blank > 0.0 { format!(" ({:.0}%)", 100.0 * blank) } else { String::new() }));
        }
        for (k, (_, prm)) in uvariants.iter().enumerate() {
            f.a1u = *prm;
            let smp = read("A1u", &f, &work, &feature, &opts);
            let blank = smp.iter().filter(|s| !s.v.is_finite()).count() as f64 / smp.len().max(1) as f64;
            let st = stat(&smp);
            let path = path_l2("A1u", &f, &work, &feature, &opts, &prof, &rf, phi_c, c);
            table[k + 4 + variants.len()].push(format!("{:+.1} / {:.1}{}", pct(st.max, rf.s1), path, if blank > 0.0 { format!(" ({:.0}%)", 100.0 * blank) } else { String::new() }));
        }
        println!("  {} {lc} h={h} done", c.id);
    }
    let names: Vec<String> = ["painted", "shell", "shellS", "A1h"]
        .iter()
        .map(|s| format!("{s} (status quo)"))
        .chain(variants.iter().map(|v| format!("A1 {}", v.0)))
        .chain(uvariants.iter().map(|v| format!("A1u {}", v.0)))
        .collect();
    for (k, row) in table.iter().enumerate() {
        md.push_str(&format!("| {} | {} |\n", names[k], row.join(" | ")));
    }
}

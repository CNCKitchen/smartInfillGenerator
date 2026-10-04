// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 Stefan Hermann (CNC Kitchen) <stefan@cnckitchen.com>

//! Smooth-surface controls (E0.3a) and the tilted cantilever (T6, E0.4):
//! surfaces with a closed-form stress and NO concentration, so the error is
//! the boundary representation and read-back alone. Every sample is graded
//! against its own analytic value, binned by how far the surface normal is
//! from a grid axis, and drawn as a signed-error map.

use crate::geom::{centroid, rotate_point, tri_normal, Part};
use crate::metrics::{percentile, rms};
use crate::readers::{read, working_mesh, Fields, Sample};
use crate::render::{self, Canvas, Panel};
use crate::shaftcase::E0;
use crate::tsv::Rows;
use filasim_core::attach::{assemble, BcKind, BcSpec};
use filasim_core::surfshell::ShellOpts;
use filasim_core::{pad_for_levels, SolveSettings, TriMesh, VoxelGrid};
use std::f64::consts::PI;

// ------------------------------------------------------------ builders

/// Quarter thick ring a ≤ r ≤ b, θ ∈ [0, 90°], z ∈ [0, ht]. Faces: 0 bore,
/// 1 outer, 2 plane y = 0, 3 plane x = 0, 4 bottom z = 0, 5 top.
pub fn quarter_ring(a: f64, b: f64, ht: f64, nt: usize, nr: usize, nz: usize) -> Part {
    let mut tris = Vec::new();
    let mut face = Vec::new();
    let mut quad = |p: [[f64; 3]; 4], f: u32| {
        let q = p.map(|v| [v[0] as f32, v[1] as f32, v[2] as f32]);
        tris.push([q[0][0], q[0][1], q[0][2], q[1][0], q[1][1], q[1][2], q[2][0], q[2][1], q[2][2]]);
        tris.push([q[0][0], q[0][1], q[0][2], q[2][0], q[2][1], q[2][2], q[3][0], q[3][1], q[3][2]]);
        face.push(f);
        face.push(f);
    };
    let pt = |r: f64, t: f64, z: f64| [r * t.cos(), r * t.sin(), z];
    for i in 0..nt {
        let (t0, t1) = (0.5 * PI * i as f64 / nt as f64, 0.5 * PI * (i + 1) as f64 / nt as f64);
        for k in 0..nz {
            let (z0, z1) = (ht * k as f64 / nz as f64, ht * (k + 1) as f64 / nz as f64);
            // Bore: outward normal of the solid points toward the axis.
            quad([pt(a, t0, z0), pt(a, t0, z1), pt(a, t1, z1), pt(a, t1, z0)], 0);
            quad([pt(b, t0, z0), pt(b, t1, z0), pt(b, t1, z1), pt(b, t0, z1)], 1);
        }
        for j in 0..nr {
            let (r0, r1) = (a + (b - a) * j as f64 / nr as f64, a + (b - a) * (j + 1) as f64 / nr as f64);
            quad([pt(r0, t0, 0.0), pt(r0, t1, 0.0), pt(r1, t1, 0.0), pt(r1, t0, 0.0)], 4);
            quad([pt(r0, t0, ht), pt(r1, t0, ht), pt(r1, t1, ht), pt(r0, t1, ht)], 5);
        }
    }
    for j in 0..nr {
        let (r0, r1) = (a + (b - a) * j as f64 / nr as f64, a + (b - a) * (j + 1) as f64 / nr as f64);
        for k in 0..nz {
            let (z0, z1) = (ht * k as f64 / nz as f64, ht * (k + 1) as f64 / nz as f64);
            // y = 0 plane (θ = 0): outward normal −y.
            quad([pt(r0, 0.0, z0), pt(r1, 0.0, z0), pt(r1, 0.0, z1), pt(r0, 0.0, z1)], 2);
            // x = 0 plane (θ = 90°): outward normal −x.
            quad([pt(r0, 0.5 * PI, z0), pt(r0, 0.5 * PI, z1), pt(r1, 0.5 * PI, z1), pt(r1, 0.5 * PI, z0)], 3);
        }
    }
    Part { mesh: TriMesh::from_triangles(tris), face }
}

/// Hollow (ri > 0) or solid (ri = 0) cylinder along +X. Faces: 0 cap x = 0,
/// 1 outer, 2 inner, 3 cap x = len.
pub fn cylinder_x(ro: f64, ri: f64, len: f64, nt: usize, nx: usize) -> Part {
    let mut tris = Vec::new();
    let mut face = Vec::new();
    let p = |x: f64, r: f64, i: usize| -> [f32; 3] {
        let th = 2.0 * PI * i as f64 / nt as f64;
        [x as f32, (r * th.cos()) as f32, (r * th.sin()) as f32]
    };
    let mut quad = |a: [f32; 3], b: [f32; 3], c: [f32; 3], d: [f32; 3], f: u32| {
        tris.push([a[0], a[1], a[2], b[0], b[1], b[2], c[0], c[1], c[2]]);
        tris.push([a[0], a[1], a[2], c[0], c[1], c[2], d[0], d[1], d[2]]);
        face.push(f);
        face.push(f);
    };
    for k in 0..nx {
        let (x0, x1) = (len * k as f64 / nx as f64, len * (k + 1) as f64 / nx as f64);
        for i in 0..nt {
            let j = (i + 1) % nt;
            quad(p(x0, ro, i), p(x0, ro, j), p(x1, ro, j), p(x1, ro, i), 1);
            if ri > 0.0 {
                quad(p(x0, ri, j), p(x0, ri, i), p(x1, ri, i), p(x1, ri, j), 2);
            }
        }
    }
    let nr = ((ro - ri) / (2.0 * PI * ro / nt as f64)).ceil().max(1.0) as usize;
    for (x, flip, f) in [(0.0, true, 0u32), (len, false, 3u32)] {
        for i in 0..nt {
            let j = (i + 1) % nt;
            for m in 0..nr {
                let (r0, r1) = (ri + (ro - ri) * m as f64 / nr as f64, ri + (ro - ri) * (m + 1) as f64 / nr as f64);
                let (a, b, c, d) = (p(x, r0, i), p(x, r1, i), p(x, r1, j), p(x, r0, j));
                if r0 == 0.0 {
                    // Fan triangle at the axis: a degenerate quad (a == d)
                    // gives one real triangle and one zero-area sliver,
                    // which the winding number ignores.
                    if flip {
                        quad(d, c, b, a, f);
                    } else {
                        quad(a, b, c, d, f);
                    }
                } else if flip {
                    quad(d, c, b, a, f);
                } else {
                    quad(a, b, c, d, f);
                }
            }
        }
    }
    Part { mesh: TriMesh::from_triangles(tris), face }
}

/// Box [0,L]×[−b/2,b/2]×[−t/2,t/2] tessellated at ~`step`. Faces: 0 x = 0,
/// 1 x = L, 2 top (+z), 3 bottom, 4 +y, 5 −y.
pub fn beam_box(l: f64, b: f64, t: f64, step: f64) -> Part {
    let mut tris = Vec::new();
    let mut face = Vec::new();
    let n = |len: f64| ((len / step).ceil() as usize).max(1);
    let (nl, nb, nt) = (n(l), n(b), n(t));
    // A face as origin + u-edge + v-edge, wound so u × v is outward.
    let mut patch = |o: [f64; 3], u: [f64; 3], v: [f64; 3], nu: usize, nv: usize, f: u32| {
        for i in 0..nu {
            for j in 0..nv {
                let at = |a: f64, c: f64| -> [f32; 3] {
                    [(o[0] + a * u[0] + c * v[0]) as f32, (o[1] + a * u[1] + c * v[1]) as f32, (o[2] + a * u[2] + c * v[2]) as f32]
                };
                let (a0, a1) = (i as f64 / nu as f64, (i + 1) as f64 / nu as f64);
                let (c0, c1) = (j as f64 / nv as f64, (j + 1) as f64 / nv as f64);
                let (p, q, r, s) = (at(a0, c0), at(a1, c0), at(a1, c1), at(a0, c1));
                tris.push([p[0], p[1], p[2], q[0], q[1], q[2], r[0], r[1], r[2]]);
                tris.push([p[0], p[1], p[2], r[0], r[1], r[2], s[0], s[1], s[2]]);
                face.push(f);
                face.push(f);
            }
        }
    };
    let (hb, ht) = (0.5 * b, 0.5 * t);
    patch([0.0, -hb, -ht], [0.0, 0.0, t], [0.0, b, 0.0], nt, nb, 0);
    patch([l, -hb, -ht], [0.0, b, 0.0], [0.0, 0.0, t], nb, nt, 1);
    patch([0.0, -hb, ht], [l, 0.0, 0.0], [0.0, b, 0.0], nl, nb, 2);
    patch([0.0, -hb, -ht], [0.0, b, 0.0], [l, 0.0, 0.0], nb, nl, 3);
    patch([0.0, hb, -ht], [0.0, 0.0, t], [l, 0.0, 0.0], nt, nl, 4);
    patch([0.0, -hb, -ht], [l, 0.0, 0.0], [0.0, 0.0, t], nl, nt, 5);
    Part { mesh: TriMesh::from_triangles(tris), face }
}

pub fn faces(part: &Part, f: u32) -> Vec<u32> {
    (0..part.mesh.tris.len() as u32).filter(|&i| part.face[i as usize] == f).collect()
}

// ------------------------------------------------------------ grading

/// Per-sample signed error (%), with the sample's grid-alignment bin.
pub struct Graded {
    pub err: Vec<f64>,
    pub axis: Vec<bool>,
}

pub fn summarize(g: &Graded) -> (f64, f64, f64, f64, f64, f64) {
    // (mean signed, rms, p1 (most negative), p99, rms near-axis, rms off-axis)
    let near: Vec<f64> = g.err.iter().zip(&g.axis).filter(|(_, &a)| a).map(|(e, _)| *e).collect();
    let off: Vec<f64> = g.err.iter().zip(&g.axis).filter(|(_, &a)| !a).map(|(e, _)| *e).collect();
    let mean = g.err.iter().sum::<f64>() / g.err.len().max(1) as f64;
    (mean, rms(&g.err), percentile(&g.err, 0.01), percentile(&g.err, 0.99), rms(&near), rms(&off))
}

/// Is a unit normal within 18° of a grid axis?
pub fn near_axis(n: [f64; 3]) -> bool {
    n[0].abs().max(n[1].abs()).max(n[2].abs()) > 0.95
}

/// Signed-error surface image: one panel per method over a 2-D chart.
#[allow(clippy::too_many_arguments)]
pub fn error_image(
    path: &std::path::Path,
    title: &str,
    work: &Part,
    tris: &[usize],
    chart: &dyn Fn([f64; 3]) -> [f64; 2],
    win: ([f64; 2], [f64; 2]),
    methods: &[(&str, Vec<[f64; 3]>)],
    range: f64,
    labels: &[String],
) {
    let (u0, v0, u1, v1) = (win.0[0], win.0[1], win.1[0], win.1[1]);
    let pw = 300i64;
    let ph = ((pw as f64) * (v1 - v0) / (u1 - u0)).clamp(80.0, 420.0) as i64;
    let ncol = 3i64;
    let nrow = (methods.len() as i64 + ncol - 1) / ncol;
    let (top, gap) = (40i64, 30i64);
    let w = 20 + ncol * (pw + 20) + 110;
    let hgt = top + nrow * (ph + gap) + 30;
    let mut cv = Canvas::new(w as usize, hgt as usize);
    cv.text(20, 10, title, 2, render::BLACK);
    let bands = 10;
    let color = |x: f64| if x.is_finite() { render::fea_color((x + range) / (2.0 * range), bands) } else { render::MASK };
    for (k, (m, vals)) in methods.iter().enumerate() {
        let (col, row) = (k as i64 % ncol, k as i64 / ncol);
        let p = Panel { x0: 20 + col * (pw + 20), y0: top + gap + row * (ph + gap) - 10, w: pw, h: ph, u0, u1, v0, v1 };
        cv.rect(p.x0, p.y0, p.x0 + p.w, p.y0 + p.h, render::GREY);
        for (j, &ti) in tris.iter().enumerate() {
            let t = &work.mesh.tris[ti];
            let q: [[f64; 2]; 3] = std::array::from_fn(|v| chart([t[3 * v] as f64, t[3 * v + 1] as f64, t[3 * v + 2] as f64]));
            let span = |a: usize, b: usize| (q[a][0] - q[b][0]).abs() + (q[a][1] - q[b][1]).abs();
            if span(0, 1) > 0.5 * (u1 - u0) || span(1, 2) > 0.5 * (u1 - u0) {
                continue;
            }
            cv.tri([p.px(q[0][0], q[0][1]), p.px(q[1][0], q[1][1]), p.px(q[2][0], q[2][1])], vals[j], p.clip(), &color);
        }
        cv.frame(p.x0, p.y0, p.x0 + p.w, p.y0 + p.h, render::BLACK);
        cv.text(p.x0, p.y0 - 12, &format!("{} {}", m.to_uppercase(), labels.get(k).cloned().unwrap_or_default()), 1, render::BLACK);
    }
    render::legend(&mut cv, w - 95, top + gap, nrow * (ph + gap) - gap, -range, range, bands, "ERR %");
    cv.save_png(path);
}

/// Per-triangle-vertex signed error for the image, plus per-sample grading.
fn grade_method(
    m: &str,
    f: &Fields,
    work: &Part,
    tris: &[usize],
    opts: &ShellOpts,
    exact: &dyn Fn([f64; 3]) -> Option<(f64, f64)>,
) -> (Graded, Vec<[f64; 3]>) {
    // exact(p) -> (σ_exact, σ_scale) or None to skip the sample.
    let smp: Vec<Sample> = read(m, f, work, tris, opts);
    let mut g = Graded { err: Vec::new(), axis: Vec::new() };
    // Map each sample to its triangle normal: point readers sample 3 vertices
    // per triangle in order, the shell one centroid per triangle that read.
    let per_vertex = !(m == "shell" || m.starts_with("cells"));
    let mut img: Vec<[f64; 3]> = vec![[f64::NAN; 3]; tris.len()];
    if per_vertex {
        for (k, s) in smp.iter().enumerate() {
            let ti = tris[k / 3];
            let n = tri_normal(&work.mesh.tris[ti]);
            if let Some((ex, sc)) = exact(s.p) {
                let e = 100.0 * (s.v - ex) / sc;
                g.err.push(e);
                g.axis.push(near_axis(n));
                img[k / 3][k % 3] = e;
            }
        }
    } else if m == "shell" {
        // Re-associate by centroid order: `read` keeps only triangles that read.
        let mut it = smp.iter().peekable();
        for (j, &ti) in tris.iter().enumerate() {
            let c = centroid(&work.mesh.tris[ti]);
            if let Some(s) = it.peek() {
                if (s.p[0] - c[0]).abs() + (s.p[1] - c[1]).abs() + (s.p[2] - c[2]).abs() < 1e-9 {
                    let s = it.next().unwrap();
                    if let Some((ex, sc)) = exact(s.p) {
                        let e = 100.0 * (s.v - ex) / sc;
                        g.err.push(e);
                        g.axis.push(near_axis(tri_normal(&work.mesh.tris[ti])));
                        img[j] = [e; 3];
                    }
                }
            }
        }
    } else {
        for s in &smp {
            if let Some((ex, sc)) = exact(s.p) {
                g.err.push(100.0 * (s.v - ex) / sc);
                g.axis.push(false);
            }
        }
    }
    (g, img)
}

const SMOOTH_METHODS: [&str; 5] = ["nearest", "painted", "mapT", "shell", "shellS"];

fn solve_part(part: &Part, grid: VoxelGrid, bcs: &[BcSpec], nu: f64) -> (VoxelGrid, Vec<f32>, usize) {
    let s = SolveSettings { e0: E0, nu, tol: 1e-8, max_iter: 4000, ..Default::default() };
    let (pg, levels) = pad_for_levels(&grid, s.max_levels);
    let asm = assemble(&part.mesh, &pg, bcs, None, &s).expect("assemble");
    let sol = filasim_core::solve_nodes(&pg, levels, &asm.problem, &s).expect("solve");
    (pg, sol.u, sol.iterations)
}

/// **E0.3a — smooth-surface controls.** T1 Lamé quarter ring (internal
/// pressure, σ₁ = σ_θ = p(a²+b²)/(b²−a²) on the bore at every point), the
/// round cantilever (σ₁ = −M·y/I on the tension side) and the Ø20×2 tube.
pub fn e03_smooth(rows: &mut Rows, md: &mut String, img_dir: &std::path::Path, nu: f64) {
    let opts = ShellOpts::new(E0, nu, None);
    md.push_str(&format!("\n### E0.3a smooth-surface controls (no concentration; nu = {nu})\n\n"));
    md.push_str("Signed error per sample in % of the local exact value (Lamé) or of the extreme-fibre stress (beams); RMS split by whether the surface normal is within 18° of a grid axis.\n\n");
    md.push_str("| case | h | cells/feature | method | n | mean | RMS | p1 | p99 | RMS near-axis | RMS off-axis |\n|---|---|---|---|---|---|---|---|---|---|---|\n");

    // ---- T1 Lamé ring, two load cases on the same mesh:
    //  "T1"  tension q on the OUTER surface (Pressure(−q)), read on the
    //        TRACTION-FREE concave bore: σ₁ = σ_θ(r) = q·b²/(b²−a²)·(1 + a²/r²),
    //        2.667·q at r = a. This is the valid read-back control.
    //  "T1p" internal pressure p on the bore, read on the LOADED bore:
    //        σ_θ = p·a²/(b²−a²)·(1 + b²/r²). Kept as a finding — the §27.6
    //        shell closes with σ·n = 0 and must over-read here by ν/(1−ν)·p.
    let (a, b, ht, p) = (10.0f64, 20.0f64, 6.0f64, 1.0f64);
    let ring = quarter_ring(a, b, ht, 180, 40, 24);
    let vol = 0.25 * PI * (b * b - a * a) * ht;
    let sv = crate::geom::signed_volume(&ring.mesh);
    assert!((sv - vol).abs() / vol < 0.01, "Lamé ring volume {sv} vs {vol}: inside-out mesh");
    for (case, load_face, pres) in [("T1", 1u32, -p), ("T1p", 0u32, p)] {
        let sig_a = if case == "T1" { p * 2.0 * b * b / (b * b - a * a) } else { p * (a * a + b * b) / (b * b - a * a) };
        for &h in &[2.0f64, 1.0, 0.5, 0.25] {
            if case == "T1p" && h < 0.9 {
                continue;
            }
            let grid = crate::geom::voxelize_aligned(&ring.mesh, h, [0.0, 0.0, 0.0]);
            let bcs = vec![
                BcSpec { kind: BcKind::Frictionless, tris: faces(&ring, 2) },
                BcSpec { kind: BcKind::Frictionless, tris: faces(&ring, 3) },
                BcSpec { kind: BcKind::Frictionless, tris: faces(&ring, 4) },
                BcSpec { kind: BcKind::Pressure(pres), tris: faces(&ring, load_face) },
            ];
            let (pg, u, iters) = solve_part(&ring, grid, &bcs, nu);
            let f = Fields::new(&pg, &u, &pg.scale, E0, nu);
            let work = working_mesh(&ring);
            // Bore, away from the symmetry planes' corner cells: θ ∈ [5°, 85°].
            let tris: Vec<usize> = (0..work.mesh.tris.len())
                .filter(|&i| {
                    let c = centroid(&work.mesh.tris[i]);
                    let th = c[1].atan2(c[0]);
                    work.face[i] == 0 && th > 5f64.to_radians() && th < 85f64.to_radians()
                })
                .collect();
            let exact = |q: [f64; 3]| -> Option<(f64, f64)> {
                let r = (q[0] * q[0] + q[1] * q[1]).sqrt();
                let s = if case == "T1" {
                    p * b * b / (b * b - a * a) * (1.0 + a * a / (r * r))
                } else {
                    p * a * a / (b * b - a * a) * (1.0 + b * b / (r * r))
                };
                Some((s, sig_a))
            };
            let mut panels = Vec::new();
            let mut labels = Vec::new();
            for m in SMOOTH_METHODS.iter().chain(["cells"].iter()) {
                let (g, img) = grade_method(m, &f, &work, &tris, &opts, &exact);
                let (mean, r, p1, p99, rn, ro) = summarize(&g);
                md.push_str(&format!(
                    "| {case} Lamé bore | {h} | {:.0} c/a, {:.0} across wall | {m} | {} | {mean:+.2} | {r:.2} | {p1:+.2} | {p99:+.2} | {rn:.2} | {ro:.2} |
",
                    a / h,
                    (b - a) / h,
                    g.err.len()
                ));
                let k = format!("E0.3a.{case}.h{h}.{m}");
                rows.i(&format!("{k}.mean_pct"), mean);
                rows.i(&format!("{k}.rms_pct"), r);
                rows.i(&format!("{k}.p1_pct"), p1);
                if *m != "cells" {
                    labels.push(format!("RMS {r:.1}%"));
                    panels.push((*m, img));
                }
            }
            rows.i(&format!("E0.3a.{case}.h{h}.iters"), iters as f64);
            let chart = |q: [f64; 3]| -> [f64; 2] { [a * q[1].atan2(q[0]), q[2]] };
            let file = format!("E0.3a_{case}_h{h}.png");
            error_image(
                &img_dir.join(&file),
                &format!("E0.3A {case} LAME BORE H={h}: SIGNED ERROR OF S1 (%)"),
                &work,
                &tris,
                &chart,
                ([0.0, 0.0], [0.5 * PI * a, ht]),
                &panels,
                10.0,
                &labels,
            );
            md.push_str(&format!("| (image) | | | ![{case} h={h}](stressbench-img/{file}) | | | | | | | |
"));
        }
    }

    // ---- Round cantilever Ø10×60 and Ø20×2 tube, tip force +y.
    for (name, ro, ri, fz) in [("round cantilever D10", 5.0f64, 0.0f64, 40.0f64), ("tube D20x2", 10.0, 8.0, 60.0)] {
        let len = 60.0;
        let inertia = 0.25 * PI * (ro.powi(4) - ri.powi(4));
        for &h in &[1.0f64, 0.5, 0.25] {
            let part = cylinder_x(ro, ri, len, 96, (len / (0.5 * h)) as usize);
            let grid = VoxelGrid::voxelize(&part.mesh, h);
            let bcs = vec![
                BcSpec { kind: BcKind::Fixed, tris: faces(&part, 0) },
                BcSpec { kind: BcKind::Force([0.0, fz, 0.0]), tris: faces(&part, 3) },
            ];
            let (pg, u, _) = solve_part(&part, grid, &bcs, nu);
            let f = Fields::new(&pg, &u, &pg.scale, E0, nu);
            let work = working_mesh(&part);
            let tris: Vec<usize> = (0..work.mesh.tris.len())
                .filter(|&i| {
                    let c = centroid(&work.mesh.tris[i]);
                    work.face[i] == 1 && c[0] > 0.3 * len && c[0] < 0.65 * len
                })
                .collect();
            // Tension side only (σ₁ = σxx there); skip |y| < 0.3 R where σ₁ is
            // dominated by the small shear/hoop terms.
            let exact = |q: [f64; 3]| -> Option<(f64, f64)> {
                (q[1] < -0.3 * ro).then(|| {
                    let m = fz * (len - q[0]);
                    (-m * q[1] / inertia, m * ro / inertia)
                })
            };
            let mut panels = Vec::new();
            let mut labels = Vec::new();
            for m in SMOOTH_METHODS.iter().chain(["cells"].iter()) {
                let (g, img) = grade_method(m, &f, &work, &tris, &opts, &exact);
                let (mean, r, p1, p99, rn, rro) = summarize(&g);
                md.push_str(&format!(
                    "| {name} | {h} | {:.0} | {m} | {} | {mean:+.2} | {r:.2} | {p1:+.2} | {p99:+.2} | {rn:.2} | {rro:.2} |\n",
                    if ri > 0.0 { (ro - ri) / h } else { ro / h },
                    g.err.len()
                ));
                let k = format!("E0.3a.{}.h{h}.{m}", name.split(' ').next().unwrap());
                rows.i(&format!("{k}.mean_pct"), mean);
                rows.i(&format!("{k}.rms_pct"), r);
                if *m != "cells" {
                    labels.push(format!("RMS {r:.1}%"));
                    panels.push((*m, img));
                }
            }
            let chart = |q: [f64; 3]| -> [f64; 2] { [q[0], ro * q[2].atan2(-q[1])] };
            let file = format!("E0.3a_{}_h{h}.png", name.split(' ').next().unwrap());
            error_image(
                &img_dir.join(&file),
                &format!("E0.3A {} H={h}: SIGNED ERROR OF S1, TENSION SIDE (%)", name.to_uppercase()),
                &work,
                &tris,
                &chart,
                ([0.3 * len, -0.5 * PI * ro], [0.65 * len, 0.5 * PI * ro]),
                &panels,
                10.0,
                &labels,
            );
            md.push_str(&format!("| (image) | | | ![{name} h={h}](stressbench-img/{file}) | | | | | | | |\n"));
        }
    }
}

/// **T6 / E0.4 — the tilted cantilever.** 60×8×3 box, fixed at x = 0, tip
/// force on x = 60, rotated about two grid axes (roll about the beam axis
/// tilts the stressed face; pitch tilts the beam axis). Graded on the TOP
/// (tension) face at mid-span against σ = 6F(L−x)/(b t²) in the body frame,
/// and on the mean tip deflection against F L³/(3EI) (+ Timoshenko shear).
pub fn t6_tilted(rows: &mut Rows, md: &mut String, img_dir: &std::path::Path, nu: f64) {
    let opts = ShellOpts::new(E0, nu, None);
    let (l, b, t, force): (f64, f64, f64, f64) = (60.0, 8.0, 3.0, 2.0);
    let inertia = b * t * t * t / 12.0;
    let g = E0 / (2.0 * (1.0 + nu));
    let w_exact = force * l.powi(3) / (3.0 * E0 * inertia) + force * l / (5.0 / 6.0 * g * b * t);
    let base = beam_box(l, b, t, 0.25);
    md.push_str(&format!("\n### T6 tilted cantilever (60×8×3, nu = {nu}) — grid-orientation sweep (E0.4)\n\n"));
    md.push_str("Top-face σ₁ at mid-span (x ∈ [20, 40] body frame) vs 6F(L−x)/(bt²); tip deflection vs FL³/3EI + FL/(κGA).\n\n");
    md.push_str("| h | rotation | painted RMS % | painted mean % | mapT mean % | shell mean % | cells mean % | tip w err % |\n|---|---|---|---|---|---|---|---|\n");
    let mut spreads: Vec<(f64, String, Vec<f64>)> = Vec::new();
    for &h in &[1.0f64, 0.5] {
        let mut by_method: Vec<Vec<f64>> = vec![Vec::new(); 5];
        for (axis_name, axis) in [("roll", [1.0, 0.0, 0.0]), ("pitch", [0.0, 1.0, 0.0])] {
            for &deg in &[0.0f64, 15.0, 30.0, 45.0] {
                if axis_name == "pitch" && deg == 0.0 {
                    continue; // same as roll 0
                }
                let ang = deg.to_radians();
                let part = crate::geom::rotate_part(&base, axis, ang);
                let fv = rotate_point([0.0, 0.0, force], axis, ang);
                let grid = VoxelGrid::voxelize(&part.mesh, h);
                let bcs = vec![
                    BcSpec { kind: BcKind::Fixed, tris: faces(&part, 0) },
                    BcSpec { kind: BcKind::Force(fv), tris: faces(&part, 1) },
                ];
                let (pg, u, _) = solve_part(&part, grid, &bcs, nu);
                let f = Fields::new(&pg, &u, &pg.scale, E0, nu);
                let work = working_mesh(&part);
                let unrot = |q: [f64; 3]| rotate_point(q, axis, -ang);
                // Tip load +z (body) puts the BOTTOM face (−z) in tension.
                let tris: Vec<usize> = (0..work.mesh.tris.len())
                    .filter(|&i| {
                        let c = unrot(centroid(&work.mesh.tris[i]));
                        work.face[i] == 3 && c[0] > 20.0 && c[0] < 40.0 && c[1].abs() < 0.35 * b
                    })
                    .collect();
                let exact = |q: [f64; 3]| -> Option<(f64, f64)> {
                    let x = unrot(q)[0];
                    let s = 6.0 * force * (l - x) / (b * t * t);
                    Some((s, s))
                };
                let mut means = Vec::new();
                let mut prms = 0.0;
                for (k, m) in ["painted", "mapT", "shell", "cells", "nearest"].iter().enumerate() {
                    let (gr, _) = grade_method(m, &f, &work, &tris, &opts, &exact);
                    let (mean, r, ..) = summarize(&gr);
                    if k == 0 {
                        prms = r;
                    }
                    means.push(mean);
                    by_method[k].push(mean);
                    rows.i(&format!("T6.h{h}.{axis_name}{deg}.{m}.mean_pct"), mean);
                }
                // Tip deflection: mean displacement along the (rotated) load
                // direction over the tip-face nodes.
                let s = SolveSettings { e0: E0, nu, ..Default::default() };
                let asm = assemble(&part.mesh, &pg, &[BcSpec { kind: BcKind::Fixed, tris: faces(&part, 1) }], None, &s).expect("tip nodes");
                let dir = [fv[0] / force, fv[1] / force, fv[2] / force];
                let tip_nodes = &asm.problem.fixed;
                let wm = tip_nodes
                    .iter()
                    .map(|&n| {
                        let n = n as usize;
                        u[3 * n] as f64 * dir[0] + u[3 * n + 1] as f64 * dir[1] + u[3 * n + 2] as f64 * dir[2]
                    })
                    .sum::<f64>()
                    / tip_nodes.len().max(1) as f64;
                let werr = 100.0 * (wm - w_exact) / w_exact;
                rows.i(&format!("T6.h{h}.{axis_name}{deg}.tip_w_err_pct"), werr);
                md.push_str(&format!(
                    "| {h} | {axis_name} {deg}° | {prms:.2} | {:+.2} | {:+.2} | {:+.2} | {:+.2} | {werr:+.2} |\n",
                    means[0], means[1], means[2], means[3]
                ));
                if deg == 45.0 && axis_name == "roll" {
                    let chart = |q: [f64; 3]| -> [f64; 2] { let p = unrot(q); [p[0], p[1]] };
                    let mut panels = Vec::new();
                    let mut labels = Vec::new();
                    for m in SMOOTH_METHODS {
                        let (gr, img) = grade_method(m, &f, &work, &tris, &opts, &exact);
                        labels.push(format!("MEAN {:+.1}%", summarize(&gr).0));
                        panels.push((m, img));
                    }
                    let file = format!("T6_h{h}_roll45.png");
                    error_image(&img_dir.join(&file), &format!("T6 CANTILEVER ROLL 45 DEG H={h}: TENSION FACE S1 ERROR (%)"), &work, &tris, &chart, ([20.0, -0.35 * b], [40.0, 0.35 * b]), &panels, 15.0, &labels);
                    md.push_str(&format!("\n![T6 h={h} roll 45](stressbench-img/{file})\n\n| h | rotation | painted RMS % | painted mean % | mapT mean % | shell mean % | cells mean % | tip w err % |\n|---|---|---|---|---|---|---|---|\n"));
                }
            }
        }
        for (k, m) in ["painted", "mapT", "shell", "cells", "nearest"].iter().enumerate() {
            spreads.push((h, m.to_string(), by_method[k].clone()));
        }
    }
    md.push_str("\nOrientation spread of the mean top-face error, max − min over the 7 orientations (points):\n\n| h | method | spread (points) |\n|---|---|---|\n");
    for (h, m, v) in spreads {
        let mx = v.iter().cloned().fold(f64::MIN, f64::max);
        let mn = v.iter().cloned().fold(f64::MAX, f64::min);
        rows.i(&format!("T6.h{h}.{m}.orient_spread_pts"), mx - mn);
        md.push_str(&format!("| {h} | {m} | {:.2} |\n", mx - mn));
    }
}

/// Diagnostic for the T1 Lamé ring: hoop stress through the wall (interior
/// points via the six-component nodal field) against the closed form, plus the
/// support reactions — separates a global load/BC defect from a boundary
/// read-back defect.
pub fn t1_debug() {
    let nu = 0.3;
    let (a, b, ht, p) = (10.0f64, 20.0f64, 6.0f64, 1.0f64);
    let ring = quarter_ring(a, b, ht, 180, 40, 24);
    for &h in &[1.0f64, 0.5] {
        let grid = crate::geom::voxelize_aligned(&ring.mesh, h, [0.0, 0.0, 0.0]);
        let bcs = vec![
            BcSpec { kind: BcKind::Frictionless, tris: faces(&ring, 2) },
            BcSpec { kind: BcKind::Frictionless, tris: faces(&ring, 3) },
            BcSpec { kind: BcKind::Frictionless, tris: faces(&ring, 4) },
            BcSpec { kind: BcKind::Pressure(-p), tris: faces(&ring, 1) },
        ];
        let s = SolveSettings { e0: E0, nu, tol: 1e-8, max_iter: 4000, ..Default::default() };
        let (pg, levels) = pad_for_levels(&grid, s.max_levels);
        let asm = assemble(&ring.mesh, &pg, &bcs, None, &s).expect("assemble");
        let fsum: [f64; 3] = asm.problem.forces.iter().fold([0.0; 3], |acc, (_, f)| [acc[0] + f[0], acc[1] + f[1], acc[2] + f[2]]);
        let sol = filasim_core::solve_nodes(&pg, levels, &asm.problem, &s).expect("solve");
        let f = Fields::new(&pg, &sol.u, &pg.scale, E0, nu);
        println!("
h={h}: applied force sum {:?} (exact quarter outer: ({:.2}, {:.2}, 0)), iters {}", fsum, b * ht, b * ht, sol.iterations);
        // Radial displacement at r=b, θ=45°, z=3 vs Lamé u_r(b).
        let q = -p;
        let ur = |r: f64| -> f64 {
            // Lamé, external pressure q (here negative = tension), σ_z = 0.
            let aa = -q * b * b / (b * b - a * a);
            let bb = -q * a * a * b * b / (b * b - a * a);
            ((1.0 - nu) * aa * r + (1.0 + nu) * bb / r) / E0
        };
        let th = 0.25 * PI;
        for &r in &[10.5f64, 12.0, 15.0, 18.0, 19.5] {
            let pt = [r * th.cos(), r * th.sin(), 3.0];
            let exact = -q * b * b / (b * b - a * a) * (1.0 + a * a / (r * r));
            let st = f.tensor_at(pt, false).unwrap_or([f64::NAN; 6]);
            let (t0, t1) = (-th.sin(), th.cos());
            let hoop = st[0] * t0 * t0 + st[1] * t1 * t1 + 2.0 * st[3] * t0 * t1;
            println!("  r={r:5.1}: hoop {hoop:.4} vs exact {exact:.4} ({:+.2} %)", 100.0 * (hoop - exact) / exact);
        }
        let _ = ur;
    }
}

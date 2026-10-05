// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 Stefan Hermann (CNC Kitchen) <stefan@cnckitchen.com>

//! T5 — spherical cavity under uniaxial tension (the only exact interior 3-D
//! peak) and T11 — the L-shaped re-entrant corner (singular; graded on the
//! growth exponent and location, never on a value).
//!
//! T5 geometry: an OCTANT of a cylinder (radius R, half-height H) with a
//! spherical cavity of radius a at the origin, symmetry on x = 0, y = 0,
//! z = 0, tension T on z = H. Being a body of revolution, its finite-domain
//! answer is computed exactly by the axisymmetric Q9 solver (n = 0); Goodier's
//! infinite-body Kt = (27 − 15ν) / (2(7 − 5ν)) is the cross-check.

use crate::fem2d::{arc, boundary_peak, graded_line, line, s1, solve_axi, AxiProblem, BlockMesher, Harmonic, Mesh2, Series, P2};
use crate::geom::{centroid, Part};
use crate::metrics::{self, pct};
use crate::readers::{read, working_mesh, Fields};
use crate::shaftcase::{stat, E0};
use crate::tsv::Rows;
use filasim_core::attach::{assemble, BcKind, BcSpec};
use filasim_core::surfshell::ShellOpts;
use filasim_core::{pad_for_levels, SolveSettings, TriMesh};
use std::f64::consts::PI;

/// Meridian (r, z) mesh of the cylinder-with-cavity quarter: polar ring
/// around the cavity out to the square of half-size c, then three outer
/// blocks. Tags: "cavity", "zsym", "axis", "free", "load".
pub fn cavity_mesh(a: f64, c: f64, rr: f64, hh: f64, level: u32) -> Mesh2 {
    let (na, nr, nc, ne) = (4usize, 6usize, 4usize, 4usize);
    let mut m = BlockMesher::new();
    let s2 = 0.5f64.sqrt();
    let pts: [P2; 9] = [[a, 0.0], [a * s2, a * s2], [0.0, a], [c, 0.0], [c, c], [0.0, c], [rr, 0.0], [rr, c], [rr, hh]];
    let v: Vec<usize> = pts.iter().map(|&p| m.vert(p)).collect();
    let vtop0 = m.vert([0.0, hh]);
    let vtopc = m.vert([c, hh]);
    let arc_h = a * 0.25 * PI / na as f64;
    let g_rad = crate::axiref::ratio_for_last(c - a, nr, arc_h).recip();
    let g_diag = crate::axiref::ratio_for_last((2f64.sqrt() * c) - a, nr, arc_h * 1.4).recip();
    let e_arc1 = m.edge(v[0], v[1], na, "cavity", arc([0.0, 0.0], a, 0.0, 0.25 * PI));
    let e_arc2 = m.edge(v[1], v[2], na, "cavity", arc([0.0, 0.0], a, 0.25 * PI, 0.5 * PI));
    let e_r0 = m.edge(v[0], v[3], nr, "zsym", graded_line(pts[0], pts[3], g_rad));
    let e_dg = m.edge(v[1], v[4], nr, "int", graded_line(pts[1], pts[4], g_diag));
    let e_z0 = m.edge(v[2], v[5], nr, "axis", graded_line(pts[2], pts[5], g_rad));
    let e_q1 = m.edge(v[3], v[4], na, "int", line(pts[3], pts[4]));
    let e_q2 = m.edge(v[5], v[4], na, "int", line(pts[5], pts[4]));
    let gr = crate::axiref::ratio_for_last(rr - c, nc, c / na as f64).recip();
    let gz = crate::axiref::ratio_for_last(hh - c, ne, c / na as f64).recip();
    let e_cb = m.edge(v[3], v[6], nc, "zsym", graded_line(pts[3], pts[6], gr));
    let e_cr = m.edge(v[6], v[7], na, "free", line(pts[6], pts[7]));
    let e_ct = m.edge(v[4], v[7], nc, "int", graded_line(pts[4], pts[7], gr));
    let e_dr = m.edge(v[7], v[8], ne, "free", graded_line(pts[7], pts[8], gz));
    let e_dt = m.edge(vtopc, v[8], nc, "load", graded_line([c, hh], pts[8], gr));
    let e_el = m.edge(v[5], vtop0, ne, "axis", graded_line(pts[5], [0.0, hh], gz));
    let e_er = m.edge(v[4], vtopc, ne, "int", graded_line(pts[4], [c, hh], gz));
    let e_et = m.edge(vtop0, vtopc, na, "load", line([0.0, hh], [c, hh]));
    let f = |e: usize| (e, false);
    // A: corners P00 = P1 (a,0), P10 = Q1 (c,0), P01 = P2, P11 = Q2.
    m.block(f(e_r0), f(e_q1), f(e_dg), f(e_arc1));
    // B: P00 = P2, P10 = Q2, P01 = P3, P11 = Q3.
    m.block(f(e_dg), (e_q2, true), f(e_z0), f(e_arc2));
    // C: r ∈ [c, R], z ∈ [0, c].
    m.block(f(e_cb), f(e_cr), f(e_ct), f(e_q1));
    // E: r ∈ [0, c], z ∈ [c, H].
    m.block(f(e_q2), f(e_er), f(e_et), f(e_el));
    // D: r ∈ [c, R], z ∈ [c, H].
    m.block(f(e_ct), f(e_dr), f(e_dt), f(e_er));
    m.build(level)
}

/// Axisymmetric reference ladder for the cavity: σ₁ peak on the cavity.
pub fn cavity_reference(a: f64, c: f64, rr: f64, hh: f64, nu: f64, levels: u32) -> (f64, f64, Vec<f64>) {
    let mut peaks = Vec::new();
    for l in 0..=levels {
        let mesh = cavity_mesh(a, c, rr, hh, l);
        let trac = |tag: &'static str, _p: P2| -> Option<[f64; 3]> { (tag == "load").then_some([0.0, 1.0, 0.0]) };
        let prob = AxiProblem {
            mesh: &mesh,
            e: E0,
            nu,
            harm: Harmonic { n: 0, series: Series::Sym },
            fixed_tags: &[],
            zsym_tags: &["zsym"],
            axis_tag: "axis",
            traction: &trac,
        };
        let sol = solve_axi(&prob).expect("cavity axisym");
        let (pk, ..) = boundary_peak(&prob, &sol, "cavity", 24, &s1);
        peaks.push(pk);
    }
    let r = metrics::ladder_tail(&peaks, 2.0).unwrap();
    (r.best(), 100.0 * r.uncertainty(), peaks)
}

/// Octant of a cylinder with a spherical-cavity octant. Faces: 0 cavity,
/// 1 outer cylinder, 2 top (load), 3 bottom z = 0, 4 plane x = 0, 5 plane y = 0.
pub fn cavity_part(a: f64, rr: f64, hh: f64, n: usize) -> Part {
    let mut tris: Vec<[f32; 9]> = Vec::new();
    let mut face: Vec<u32> = Vec::new();
    let mut tri = |p: [f64; 3], q: [f64; 3], r: [f64; 3], f: u32| {
        tris.push([p[0] as f32, p[1] as f32, p[2] as f32, q[0] as f32, q[1] as f32, q[2] as f32, r[0] as f32, r[1] as f32, r[2] as f32]);
        face.push(f);
    };
    let sph = |th: f64, ph: f64| [a * th.sin() * ph.cos(), a * th.sin() * ph.sin(), a * th.cos()];
    // Cavity octant: θ from the z axis 0..90°, φ 0..90°; outward (of the
    // solid) normal points at the centre.
    for i in 0..n {
        for j in 0..n {
            let (t0, t1) = (0.5 * PI * i as f64 / n as f64, 0.5 * PI * (i + 1) as f64 / n as f64);
            let (p0, p1) = (0.5 * PI * j as f64 / n as f64, 0.5 * PI * (j + 1) as f64 / n as f64);
            let (a00, a10, a01, a11) = (sph(t0, p0), sph(t1, p0), sph(t0, p1), sph(t1, p1));
            // Sphere outward normal for (θ̂, φ̂) order is +r̂; flip for the cavity.
            if i > 0 {
                tri(a00, a01, a11, 0);
            }
            tri(a00, a11, a10, 0);
        }
    }
    let m = 4 * n;
    // Outer cylinder r = rr, φ ∈ [0, 90°], z ∈ [0, hh]; normal +r̂.
    let nz = m;
    for j in 0..m {
        let (p0, p1) = (0.5 * PI * j as f64 / m as f64, 0.5 * PI * (j + 1) as f64 / m as f64);
        for k in 0..nz {
            let (z0, z1) = (hh * k as f64 / nz as f64, hh * (k + 1) as f64 / nz as f64);
            let c = |p: f64, z: f64| [rr * p.cos(), rr * p.sin(), z];
            tri(c(p0, z0), c(p1, z0), c(p1, z1), 1);
            tri(c(p0, z0), c(p1, z1), c(p0, z1), 1);
        }
        // Top quarter disk (normal +z): fan rings.
        let rings = m;
        for q in 0..rings {
            let (r0, r1) = (rr * q as f64 / rings as f64, rr * (q + 1) as f64 / rings as f64);
            let c = |r: f64, p: f64| [r * p.cos(), r * p.sin(), hh];
            if q == 0 {
                tri(c(0.0, p0), c(r1, p0), c(r1, p1), 2);
            } else {
                tri(c(r0, p0), c(r1, p0), c(r1, p1), 2);
                tri(c(r0, p0), c(r1, p1), c(r0, p1), 2);
            }
        }
        // Bottom quarter annulus a..rr (normal −z).
        for q in 0..rings {
            let (r0, r1) = (a + (rr - a) * q as f64 / rings as f64, a + (rr - a) * (q + 1) as f64 / rings as f64);
            let c = |r: f64, p: f64| [r * p.cos(), r * p.sin(), 0.0];
            tri(c(r0, p0), c(r1, p1), c(r1, p0), 3);
            tri(c(r0, p0), c(r0, p1), c(r1, p1), 3);
        }
    }
    // Planes x = 0 (normal −x) and y = 0 (normal −y): the (w, z) rectangle
    // [0, rr] × [0, hh] minus the quarter disk of radius a, meshed from the
    // arc out to the rectangle boundary (corner sampled exactly).
    let per = rr + hh;
    let outer = |k: usize| -> [f64; 2] {
        let s = per * k as f64 / m as f64;
        if s <= rr { [s, hh] } else { [rr, hh - (s - rr)] }
    };
    // Order: from the z axis (w = 0) to the w axis — the arc from 90° to 0°.
    let outer_rev = |k: usize| -> [f64; 2] { outer(k) };
    let inner = |k: usize| -> [f64; 2] {
        let psi = 0.5 * PI - 0.5 * PI * k as f64 / m as f64;
        [a * psi.cos(), a * psi.sin()]
    };
    let nr = m;
    let ring = |k: usize, j: usize| -> [f64; 2] {
        let f = (j as f64 / nr as f64).powi(2);
        let (i, o) = (inner(k), outer_rev(k));
        [i[0] + f * (o[0] - i[0]), i[1] + f * (o[1] - i[1])]
    };
    let _ = &outer;
    for k in 0..m {
        for j in 0..nr {
            let (p0, p1, q0, q1) = (ring(k, j), ring(k + 1, j), ring(k, j + 1), ring(k + 1, j + 1));
            // In (w, z): k runs clockwise (from +z toward +w), j outward;
            // (q0−p0) × (p1−p0) points −(w×z).
            // Plane x = 0: (w, z) = (y, z); w × z = ŷ × ẑ = +x̂ → want −x̂.
            let px = |q: [f64; 2]| [0.0, q[0], q[1]];
            tri(px(p0), px(q0), px(p1), 4);
            tri(px(p1), px(q0), px(q1), 4);
            // Plane y = 0: (w, z) = (x, z); x̂ × ẑ = −ŷ → want −ŷ: reversed.
            let py = |q: [f64; 2]| [q[0], 0.0, q[1]];
            tri(py(p0), py(p1), py(q0), 5);
            tri(py(p1), py(q1), py(q0), 5);
        }
    }
    let part = Part { mesh: TriMesh::from_triangles(tris), face };
    let vol = 0.25 * PI * rr * rr * hh - PI * a * a * a / 6.0;
    let sv = crate::geom::signed_volume(&part.mesh);
    assert!((sv - vol).abs() / vol < 0.01, "cavity part volume {sv:.3} vs analytic {vol:.3}: a face is wound inside-out");
    part
}

pub fn t5(rows: &mut Rows, md: &mut String, nu: f64) {
    let (a, rr, hh) = (3.0f64, 15.0f64, 15.0f64);
    let (rref, gci, peaks) = cavity_reference(a, 2.0 * a, rr, hh, nu, 3);
    let goodier = (27.0 - 15.0 * nu) / (2.0 * (7.0 - 5.0 * nu));
    md.push_str(&format!(
        "\n### T5 spherical cavity (a = {a}, cylinder R = {rr}, H = {hh}; nu = {nu})\n\nAxisymmetric reference (finite domain) levels 0–3: {}; peak σ₁ = **{rref:.4}** (GCI {gci:.4} %); Goodier infinite body {goodier:.4} ({:+.2} % vs ref — the finite-domain effect)\n\n",
        peaks.iter().map(|p| format!("{p:.5}")).collect::<Vec<_>>().join(" / "),
        pct(goodier, rref)
    ));
    rows.i("ref.T5.s1", rref);
    rows.i("ref.T5.gci_pct", gci);
    let part = cavity_part(a, rr, hh, 48);
    let work = working_mesh(&part);
    let feature: Vec<usize> = (0..work.mesh.tris.len()).filter(|&i| work.face[i] == 0).collect();
    let opts = ShellOpts::new(E0, nu, None);
    let faces = |f: u32| -> Vec<u32> { (0..part.face.len() as u32).filter(|&i| part.face[i as usize] == f).collect() };
    md.push_str("| h (c/a) | method | max | err % | p99.9 % | p99 % |\n|---|---|---|---|---|---|\n");
    let mut ladder: Vec<Vec<(String, f64)>> = Vec::new();
    for &h in &[0.6f64, 0.3, 0.15] {
        let grid = crate::geom::voxelize_aligned(&part.mesh, h, [0.0, 0.0, 0.0]);
        let bcs = vec![
            BcSpec { kind: BcKind::Frictionless, tris: faces(3) },
            BcSpec { kind: BcKind::Frictionless, tris: faces(4) },
            BcSpec { kind: BcKind::Frictionless, tris: faces(5) },
            BcSpec { kind: BcKind::Pressure(-1.0), tris: faces(2) },
        ];
        let s = SolveSettings { e0: E0, nu, tol: 1e-8, max_iter: 4000, ..Default::default() };
        let (pg, levels) = pad_for_levels(&grid, s.max_levels);
        let asm = assemble(&part.mesh, &pg, &bcs, None, &s).expect("assemble");
        let sol = filasim_core::solve_nodes(&pg, levels, &asm.problem, &s).expect("solve");
        let mut f = Fields::new(&pg, &sol.u, &pg.scale, E0, nu);
        f.set_free(&part, &bcs);
        let mut res = Vec::new();
        for m in crate::readers::METHODS {
            let smp = read(m, &f, &work, &feature, &opts);
            let st = stat(&smp);
            md.push_str(&format!("| {h} ({:.0}) | {m} | {:.4} | {:+.2} | {:+.2} | {:+.2} |\n", a / h, st.max, pct(st.max, rref), pct(st.p999, rref), pct(st.p99, rref)));
            rows.i(&format!("T5.h{h}.{m}.peak_err_pct"), pct(st.max, rref));
            res.push((m.to_string(), pct(st.max, rref)));
        }
        println!("  T5 h={h}: {}", res.iter().map(|(m, e)| format!("{m} {e:+.1}%")).collect::<Vec<_>>().join(" | "));
        ladder.push(res);
        let _ = centroid;
    }
    md.push_str("\n| method | errors coarse→fine (%) | observed p | Richardson limit err % |\n|---|---|---|---|\n");
    for (mi, (m, _)) in ladder[0].iter().enumerate() {
        let errs: Vec<f64> = ladder.iter().map(|r| r[mi].1).collect();
        let vals: Vec<f64> = errs.iter().map(|e| rref * (1.0 + e / 100.0)).collect();
        let rr2 = metrics::ladder_tail(&vals, 2.0).unwrap();
        md.push_str(&format!(
            "| {m} | {} | {:.2} | {:+.2} |\n",
            errs.iter().map(|e| format!("{e:+.1}")).collect::<Vec<_>>().join(" / "),
            rr2.p,
            if rr2.f_ext.is_finite() { pct(rr2.f_ext, rref) } else { f64::NAN }
        ));
    }
}

/// T11 — L-shaped plate with a 270° re-entrant corner (sanity only). The
/// peak must grow like h^(λ₁−1) = h^(−0.4555) under refinement — 1.371× per
/// halving — and sit at the corner; a method that "converges" here is wrong.
pub fn t11(rows: &mut Rows, md: &mut String, nu: f64) {
    use crate::smooth::beam_box;
    // L = [0,20]² minus [10,20]², thickness 2, fixed on y = 0, shear on x = 0? —
    // simplest loading that opens the corner: fixed bottom edge, uniform +x
    // traction on the top edge of the upper arm.
    let t = 2.0;
    let mut tris: Vec<[f32; 9]> = Vec::new();
    let mut face: Vec<u32> = Vec::new();
    // Build from three boxes' faces would leave internal faces; instead
    // extrude the L outline as a prism with a quad grid per side.
    let outline: [[f64; 2]; 6] = [[0.0, 0.0], [20.0, 0.0], [20.0, 10.0], [10.0, 10.0], [10.0, 20.0], [0.0, 20.0]];
    let step = 0.25;
    let mut quad = |a: [f64; 3], b: [f64; 3], c: [f64; 3], d: [f64; 3], f: u32| {
        let g = |p: [f64; 3]| [p[0] as f32, p[1] as f32, p[2] as f32];
        let (a, b, c, d) = (g(a), g(b), g(c), g(d));
        tris.push([a[0], a[1], a[2], b[0], b[1], b[2], c[0], c[1], c[2]]);
        tris.push([a[0], a[1], a[2], c[0], c[1], c[2], d[0], d[1], d[2]]);
        face.push(f);
        face.push(f);
    };
    // Sides (CCW outline → outward normal = edge × ẑ).
    for k in 0..6 {
        let (p, q) = (outline[k], outline[(k + 1) % 6]);
        let len = ((q[0] - p[0]).powi(2) + (q[1] - p[1]).powi(2)).sqrt();
        let n = (len / step).ceil() as usize;
        let nz = (t / step).ceil() as usize;
        for i in 0..n {
            for j in 0..nz {
                let at = |s: f64, z: f64| [p[0] + s * (q[0] - p[0]), p[1] + s * (q[1] - p[1]), z];
                let (s0, s1) = (i as f64 / n as f64, (i + 1) as f64 / n as f64);
                let (z0, z1) = (t * j as f64 / nz as f64, t * (j + 1) as f64 / nz as f64);
                quad(at(s0, z0), at(s1, z0), at(s1, z1), at(s0, z1), k as u32);
            }
        }
    }
    // Top and bottom: two rectangles [0,20]×[0,10] and [0,10]×[10,20].
    for (x0, y0, x1, y1) in [(0.0, 0.0, 20.0, 10.0), (0.0, 10.0, 10.0, 20.0)] {
        let (nx, ny) = (((x1 - x0) / step) as usize, ((y1 - y0) / step) as usize);
        for i in 0..nx {
            for j in 0..ny {
                let (xa, xb) = (x0 + (x1 - x0) * i as f64 / nx as f64, x0 + (x1 - x0) * (i + 1) as f64 / nx as f64);
                let (ya, yb) = (y0 + (y1 - y0) * j as f64 / ny as f64, y0 + (y1 - y0) * (j + 1) as f64 / ny as f64);
                quad([xa, ya, t], [xb, ya, t], [xb, yb, t], [xa, yb, t], 6);
                quad([xa, ya, 0.0], [xa, yb, 0.0], [xb, yb, 0.0], [xb, ya, 0.0], 7);
            }
        }
    }
    let _ = beam_box;
    let part = Part { mesh: TriMesh::from_triangles(tris), face };
    let vol = 300.0 * t;
    let sv = crate::geom::signed_volume(&part.mesh);
    assert!((sv - vol).abs() / vol < 0.005, "L part volume {sv} vs {vol}");
    let work = working_mesh(&part);
    let opts = ShellOpts::new(E0, nu, None);
    // Feature: the two faces meeting at the re-entrant corner (10,10):
    // outline edges 2 ([20,10]→[10,10]) and 3 ([10,10]→[10,20]).
    let feature: Vec<usize> = (0..work.mesh.tris.len()).filter(|&i| work.face[i] == 2 || work.face[i] == 3).collect();
    let faces = |f: u32| -> Vec<u32> { (0..part.face.len() as u32).filter(|&i| part.face[i as usize] == f).collect() };
    md.push_str(&format!("\n### T11 L-shaped re-entrant corner (sanity; nu = {nu})\n\nPeak σ₁ on the two faces meeting at the corner; exact growth per halving of h is 2^0.4555 = 1.371 (singular — never graded on a value).\n\n| h | method | peak | growth vs previous h | distance of peak from corner (cells) |\n|---|---|---|---|---|\n"));
    let mut prev: Vec<f64> = vec![f64::NAN; crate::readers::METHODS.len()];
    for &h in &[0.5f64, 0.25, 0.125] {
        let grid = crate::geom::voxelize_aligned(&part.mesh, h, [0.0, 0.0, 0.0]);
        let bcs = vec![
            BcSpec { kind: BcKind::Fixed, tris: faces(0) },
            BcSpec { kind: BcKind::Force([20.0, 0.0, 0.0]), tris: faces(4) },
        ];
        let s = SolveSettings { e0: E0, nu, tol: 1e-8, max_iter: 4000, ..Default::default() };
        let (pg, levels) = pad_for_levels(&grid, s.max_levels);
        let asm = assemble(&part.mesh, &pg, &bcs, None, &s).expect("assemble");
        let sol = filasim_core::solve_nodes(&pg, levels, &asm.problem, &s).expect("solve");
        let mut f = Fields::new(&pg, &sol.u, &pg.scale, E0, nu);
        f.set_free(&part, &bcs);
        for (k, m) in crate::readers::METHODS.iter().enumerate() {
            let smp = read(m, &f, &work, &feature, &opts);
            let st = stat(&smp);
            let d = ((st.at[0] - 10.0).powi(2) + (st.at[1] - 10.0).powi(2)).sqrt() / h;
            let g = st.max / prev[k];
            md.push_str(&format!("| {h} | {m} | {:.3} | {} | {d:.1} |\n", st.max, if g.is_finite() { format!("{g:.3}") } else { "-".into() }));
            rows.i(&format!("T11.h{h}.{m}.peak"), st.max);
            prev[k] = st.max;
        }
    }
}

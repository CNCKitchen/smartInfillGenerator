// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 Stefan Hermann (CNC Kitchen) <stefan@cnckitchen.com>

//! Status-quo ladders on the plate-with-hole cases (T2 = the repo's Kirsch
//! quarter plate through the app's STEP path; T3 thin FDM plates; T4 the
//! thick block), graded against the body-fitted 3-D Q2 reference of
//! [`crate::plate3d`], with one comparison image per rung: the reference σ₁
//! on the unrolled bore beside every reader, on one colour scale.

use crate::geom::{centroid, Part};
use crate::metrics::{self, pct};
use crate::plate3d::{self, Plate, PlateSol};
use crate::readers::{read, surface_values, working_mesh, Fields};
use crate::render::{self, Canvas, Panel};
use crate::shaftcase::{stat, E0};
use crate::tsv::Rows;
use filasim_core::attach::{assemble, BcKind, BcSpec};
use filasim_core::stress::principals;
use filasim_core::surfshell::ShellOpts;
use filasim_core::{pad_for_levels, SolveSettings, VoxelGrid};
use std::f64::consts::PI;

/// Face ids of a quarter plate (kirschbench classification, by geometry).
pub struct PlateFaces {
    pub load: Vec<u32>,
    pub symy: Vec<u32>,
    pub symx: Vec<u32>,
    pub zlo: Vec<u32>,
    pub bore: u32,
}

pub fn classify(part: &Part, p: &Plate) -> PlateFaces {
    let nface = part.face.iter().copied().max().unwrap() as usize + 1;
    let mut cent = vec![[0f64; 3]; nface];
    let mut nrm = vec![[0f64; 3]; nface];
    let mut area = vec![0f64; nface];
    for (ti, t) in part.mesh.tris.iter().enumerate() {
        let f = part.face[ti] as usize;
        let n = crate::geom::tri_normal(t);
        let u = [(t[3] - t[0]) as f64, (t[4] - t[1]) as f64, (t[5] - t[2]) as f64];
        let v = [(t[6] - t[0]) as f64, (t[7] - t[1]) as f64, (t[8] - t[2]) as f64];
        let a = 0.5 * ((u[1] * v[2] - u[2] * v[1]).powi(2) + (u[2] * v[0] - u[0] * v[2]).powi(2) + (u[0] * v[1] - u[1] * v[0]).powi(2)).sqrt();
        let c = centroid(t);
        area[f] += a;
        for d in 0..3 {
            cent[f][d] += a * c[d];
            nrm[f][d] += a * n[d];
        }
    }
    let mut out = PlateFaces { load: vec![], symy: vec![], symx: vec![], zlo: vec![], bore: u32::MAX };
    for f in 0..nface {
        if area[f] <= 0.0 {
            continue;
        }
        let c = [cent[f][0] / area[f], cent[f][1] / area[f], cent[f][2] / area[f]];
        let nl = (nrm[f][0].powi(2) + nrm[f][1].powi(2) + nrm[f][2].powi(2)).sqrt();
        let n = [nrm[f][0] / nl, nrm[f][1] / nl, nrm[f][2] / nl];
        let tris: Vec<u32> = (0..part.face.len() as u32).filter(|&i| part.face[i as usize] == f as u32).collect();
        if n[0] < -0.99 && (c[0] + p.lx).abs() < 1e-3 {
            out.load = tris;
        } else if n[1] < -0.99 && c[1].abs() < 1e-3 {
            out.symy = tris;
        } else if n[0] > 0.99 && c[0].abs() < 1e-3 {
            out.symx = tris;
        } else if n[2] < -0.99 && c[2].abs() < 1e-3 {
            out.zlo = tris;
        } else if (c[0] * c[0] + c[1] * c[1]).sqrt() < 1.5 * p.a && n[2].abs() < 0.1 {
            out.bore = f as u32;
        }
    }
    out
}

/// Synthetic quarter plate with a quarter hole at the origin, faces by
/// construction: 0 load (x = −lx), 1 symy (y = 0), 2 BORE, 3 symx (x = 0),
/// 4 free (y = wy), 5 top (z = tz), 6 bottom (z = 0).
pub fn quarter_plate(p: &Plate, nt: usize, step: f64) -> Part {
    let mut tris: Vec<[f32; 9]> = Vec::new();
    let mut face: Vec<u32> = Vec::new();
    let mut tri = |a: [f64; 3], b: [f64; 3], c: [f64; 3], f: u32| {
        tris.push([a[0] as f32, a[1] as f32, a[2] as f32, b[0] as f32, b[1] as f32, b[2] as f32, c[0] as f32, c[1] as f32, c[2] as f32]);
        face.push(f);
    };
    let Plate { lx, wy, a, tz, .. } = *p;
    let nz = ((tz / step).ceil() as usize).max(2);
    // Outer boundary of the quarter (from (0,wy) along y = wy to (−lx,wy),
    // down x = −lx to (−lx,0)) sampled to match the bore's nt divisions.
    let per = lx + wy;
    let outer = |k: usize| -> [f64; 2] {
        let s = per * k as f64 / nt as f64;
        if s <= lx { [-s, wy] } else { [-lx, wy - (s - lx)] }
    };
    let inner = |k: usize| -> [f64; 2] {
        let th = 0.5 * PI + 0.5 * PI * k as f64 / nt as f64;
        [a * th.cos(), a * th.sin()]
    };
    let nr = ((per / nt as f64 / step).ceil() as usize).max(4) * 3;
    let ring = |k: usize, j: usize| -> [f64; 2] {
        let f = (j as f64 / nr as f64).powi(2);
        let (i, o) = (inner(k), outer(k));
        [i[0] + f * (o[0] - i[0]), i[1] + f * (o[1] - i[1])]
    };
    for k in 0..nt {
        for j in 0..nr {
            let (p0, p1, q0, q1) = (ring(k, j), ring(k + 1, j), ring(k, j + 1), ring(k + 1, j + 1));
            // Top z = tz (normal +z) and bottom (−z).
            let up = |x: [f64; 2]| [x[0], x[1], tz];
            let dn = |x: [f64; 2]| [x[0], x[1], 0.0];
            // The (k: θ increasing, j: radial outward) frame at θ ∈ [90°,180°]
            // is clockwise seen from +z, so wind the top as p0, p1, q1, q0.
            tri(up(p0), up(q1), up(p1), 5);
            tri(up(p0), up(q0), up(q1), 5);
            tri(dn(p0), dn(p1), dn(q1), 6);
            tri(dn(p0), dn(q1), dn(q0), 6);
        }
        for m in 0..nz {
            let (z0, z1) = (tz * m as f64 / nz as f64, tz * (m + 1) as f64 / nz as f64);
            let (i0, i1) = (inner(k), inner(k + 1));
            // Bore: solid outward normal points AT the axis.
            // (θ̂+ẑ)×θ̂ = −r̂ and ẑ×(θ̂+ẑ) = −r̂.
            tri([i0[0], i0[1], z0], [i1[0], i1[1], z1], [i1[0], i1[1], z0], 2);
            tri([i0[0], i0[1], z0], [i0[0], i0[1], z1], [i1[0], i1[1], z1], 2);
            let (o0, o1) = (outer(k), outer(k + 1));
            let fo = if o0[1] >= wy - 1e-9 && o1[1] >= wy - 1e-9 { 4 } else { 0 };
            // d×(d+ẑ) = d×ẑ points out of the plate for d along the boundary.
            tri([o0[0], o0[1], z0], [o1[0], o1[1], z0], [o1[0], o1[1], z1], fo);
            tri([o0[0], o0[1], z0], [o1[0], o1[1], z1], [o0[0], o0[1], z1], fo);
        }
    }
    // Symmetry faces x = 0 (y from a to wy) and y = 0 (x from −a to −lx).
    for j in 0..nr {
        for m in 0..nz {
            let (z0, z1) = (tz * m as f64 / nz as f64, tz * (m + 1) as f64 / nz as f64);
            let (a0, a1) = (ring(0, j), ring(0, j + 1));
            // x = 0: ŷ×(ŷ+ẑ) = +x̂.  y = 0: (−x̂+ẑ)×(−x̂) = −ŷ.
            tri([a0[0], a0[1], z0], [a1[0], a1[1], z0], [a1[0], a1[1], z1], 3);
            tri([a0[0], a0[1], z0], [a1[0], a1[1], z1], [a0[0], a0[1], z1], 3);
            let (b0, b1) = (ring(nt, j), ring(nt, j + 1));
            tri([b0[0], b0[1], z0], [b1[0], b1[1], z1], [b1[0], b1[1], z0], 1);
            tri([b0[0], b0[1], z0], [b0[0], b0[1], z1], [b1[0], b1[1], z1], 1);
        }
    }
    let part = Part { mesh: filasim_core::TriMesh::from_triangles(tris), face };
    // The analytic-volume guard (surfshell_validate idiom): an inside-out face
    // poisons the winding number and nothing downstream would say so.
    let vol = lx * wy * tz - 0.25 * PI * a * a * tz;
    let sv = crate::geom::signed_volume(&part.mesh);
    assert!((sv - vol).abs() / vol < 0.005, "quarter plate volume {sv:.3} vs analytic {vol:.3}: a face is wound inside-out");
    part
}

/// Reference σ₁ on the bore at (φ, z) from the body-fitted solution.
fn ref_s1(sol: &PlateSol, p: &Plate, phi: f64, z: f64, nu: f64) -> f64 {
    let a = p.a + 1e-9;
    let pt = [a * phi.cos(), a * phi.sin(), z.clamp(1e-9, p.tz - 1e-9)];
    for el in 0..sol.mesh.elems.len() {
        let mut lo = [f64::MAX; 3];
        let mut hi = [f64::MIN; 3];
        for &n in &sol.mesh.elems[el] {
            for d in 0..3 {
                lo[d] = lo[d].min(sol.mesh.nodes[n as usize][d]);
                hi[d] = hi[d].max(sol.mesh.nodes[n as usize][d]);
            }
        }
        if !(0..3).all(|d| pt[d] >= lo[d] - 1e-6 && pt[d] <= hi[d] + 1e-6) {
            continue;
        }
        if let Some(xi) = crate::fem3d::locate(&sol.mesh, el, pt) {
            let (s, _) = crate::fem3d::stress_at(&sol.mesh, &sol.u, el, xi, E0, nu);
            return principals(s)[0];
        }
    }
    f64::NAN
}

/// Status-quo ladder on one plate case.
#[allow(clippy::too_many_arguments)]
pub fn run(id: &str, part: &Part, p: &Plate, nu: f64, hs: &[f64], aligned: bool, rows: &mut Rows, md: &mut String, img_dir: &std::path::Path) {
    // Reference: body-fitted 3-D Q2, levels 0..2, plus its level-2 field.
    let mut rmd = String::new();
    let (rref, rgci, _) = plate3d::reference(p, E0, nu, 2, &mut rmd, rows, id);
    md.push_str(&rmd);
    let inside = |_: [f64; 3]| true;
    let spec = crate::fem3d::ElemSpec { gauss_n: 3, sub_m: 1, alpha: 1.0, inside: &inside };
    let m2 = plate3d::mesh2d(p, 4, 6, 2);
    let zs = plate3d::zlayers(p.tz, 3, 2, 4.0);
    let rsol = plate3d::solve_mesh(crate::fem3d::extrude(crate::fem3d::Kind::Hex27, &m2, &zs), p, E0, nu, &spec, false);
    let dw = 2.0 * p.a / (2.0 * p.wy);
    let heywood = (2.0 + (1.0 - dw).powi(3)) / (1.0 - dw);
    md.push_str(&format!(
        "\n**{id}** reference σ₁ peak {rref:.4} MPa (3-D, GCI {rgci:.3} %); plane-stress Heywood {heywood:.4} ({:+.2} % vs 3-D)\n\n",
        pct(heywood, rref)
    ));
    let faces = classify(part, p);
    let work = working_mesh(part);
    let feature: Vec<usize> = (0..work.mesh.tris.len()).filter(|&i| work.face[i] == faces.bore).collect();
    let opts = ShellOpts::new(E0, nu, None);
    let mut ladder: Vec<Vec<(String, f64)>> = Vec::new();
    for &h in hs {
        let grid = if aligned { crate::geom::voxelize_aligned(&part.mesh, h, [-p.lx, 0.0, 0.0]) } else { VoxelGrid::voxelize(&part.mesh, h) };
        let bcs = vec![
            BcSpec { kind: BcKind::Frictionless, tris: faces.symy.clone() },
            BcSpec { kind: BcKind::Frictionless, tris: faces.symx.clone() },
            BcSpec { kind: BcKind::Frictionless, tris: faces.zlo.clone() },
            BcSpec { kind: BcKind::Pressure(-p.sigma), tris: faces.load.clone() },
        ];
        let s = SolveSettings { e0: E0, nu, tol: 1e-8, max_iter: 4000, ..Default::default() };
        let (pg, levels) = pad_for_levels(&grid, s.max_levels);
        let asm = assemble(&part.mesh, &pg, &bcs, None, &s).expect("assemble");
        let sol = filasim_core::solve_nodes(&pg, levels, &asm.problem, &s).expect("solve");
        let mut f = Fields::new(&pg, &sol.u, &pg.scale, E0, nu);
        f.set_free(part, &bcs);
        md.push_str(&format!(
            "\n| {id} h={h} ({:.1} c/a{}) | n | max | err % vs 3-D | err % vs Heywood | p99.9 % | p99 % |\n|---|---|---|---|---|---|---|\n",
            p.a / h,
            if aligned { ", aligned grid" } else { "" }
        ));
        let mut res = Vec::new();
        for m in crate::readers::METHODS {
            let smp = read(m, &f, &work, &feature, &opts);
            if smp.is_empty() {
                continue;
            }
            let st = stat(&smp);
            md.push_str(&format!(
                "| {m} | {} | {:.4} | {:+.2} | {:+.2} | {:+.2} | {:+.2} |\n",
                st.n,
                st.max,
                pct(st.max, rref),
                pct(st.max, heywood),
                pct(st.p999, rref),
                pct(st.p99, rref)
            ));
            let key = format!("{id}.h{h}.{m}");
            rows.i(&format!("{key}.peak_err_pct"), pct(st.max, rref));
            rows.i(&format!("{key}.peak_err_heywood_pct"), pct(st.max, heywood));
            res.push((m.to_string(), pct(st.max, rref)));
        }
        md.push_str(&format!("\nsolve: {} cells, {} iters\n", pg.cell_count(), sol.iterations));
        println!("  {id} h={h}: {}", res.iter().map(|(m, e)| format!("{m} {e:+.1}%")).collect::<Vec<_>>().join(" | "));
        // Image: unrolled bore u = a·(φ − 90°), v = z.
        let file = format!("{id}_h{h}.png");
        image(&f, &work, &feature, &opts, p, &rsol, rref, nu, &img_dir.join(&file), &format!("{id} H={h} ({:.1} C/A): S1 ON THE UNROLLED BORE", p.a / h));
        md.push_str(&format!("\n![{id} h={h}](stressbench-img/{file})\n"));
        ladder.push(res);
    }
    if ladder.len() >= 3 {
        md.push_str("\n| method | errors coarse→fine (%) | observed p | Richardson limit err % | GCI % |\n|---|---|---|---|---|\n");
        for (mi, (m, _)) in ladder[0].iter().enumerate() {
            let errs: Vec<f64> = ladder.iter().map(|r| r.get(mi).map(|x| x.1).unwrap_or(f64::NAN)).collect();
            let vals: Vec<f64> = errs.iter().map(|e| rref * (1.0 + e / 100.0)).collect();
            let rr = metrics::ladder_tail(&vals, 2.0).unwrap();
            let lim = if rr.f_ext.is_finite() { pct(rr.f_ext, rref) } else { f64::NAN };
            md.push_str(&format!(
                "| {m} | {} | {:.2} | {:+.2} | {:.2} |\n",
                errs.iter().map(|e| format!("{e:+.1}")).collect::<Vec<_>>().join(" / "),
                rr.p,
                lim,
                100.0 * rr.gci_fine
            ));
            rows.i(&format!("{id}.{m}.order_p"), rr.p);
        }
    }
}

const PANELS: [&str; 7] = ["nearest", "painted", "mapT", "shell", "shellS", "A1", "A1u"];

#[allow(clippy::too_many_arguments)]
pub fn image(f: &Fields, work: &Part, feature: &[usize], opts: &ShellOpts, p: &Plate, rsol: &PlateSol, rref: f64, nu: f64, path: &std::path::Path, title: &str) {
    let chart = |q: [f64; 3]| -> [f64; 2] { [p.a * (q[1].atan2(q[0]) - 0.5 * PI), q[2]] };
    let (u0, u1, v0, v1) = (0.0, 0.5 * PI * p.a, 0.0, p.tz);
    let mut fmask = vec![false; work.mesh.tris.len()];
    for &i in feature {
        fmask[i] = true;
    }
    let vals: Vec<Vec<[f64; 3]>> = PANELS.iter().map(|m| surface_values(m, f, work, feature, &fmask, opts)).collect();
    // Reference on a coarse grid (it is smooth), reused for every pixel.
    let (gu, gv) = (60usize, 24usize);
    let mut rg = vec![0.0; (gu + 1) * (gv + 1)];
    let mut lo = f64::MAX;
    for i in 0..=gu {
        for j in 0..=gv {
            let u = u0 + (u1 - u0) * i as f64 / gu as f64;
            let v = v0 + (v1 - v0) * j as f64 / gv as f64;
            let r = ref_s1(rsol, p, 0.5 * PI + u / p.a, v, nu);
            rg[i * (gv + 1) + j] = r;
            lo = lo.min(r);
        }
    }
    let mut hi = rref;
    for vs in &vals {
        for t in vs {
            for &x in t {
                if x.is_finite() {
                    hi = hi.max(x);
                }
            }
        }
    }
    let lo = lo.max(0.0).min(0.5 * hi);
    let bands = 12;
    let color = |x: f64| if x.is_finite() { render::fea_color((x - lo) / (hi - lo), bands) } else { render::MASK };
    let pw = 300i64;
    let ph = ((pw as f64) * (v1 - v0) / (u1 - u0)).clamp(60.0, 360.0) as i64;
    let (top, gap) = (40i64, 30i64);
    let w = 20 + 4 * (pw + 20) + 110;
    let hgt = top + 2 * (ph + gap) + 20;
    let mut cv = Canvas::new(w as usize, hgt as usize);
    cv.text(20, 10, title, 2, render::BLACK);
    let panel = |k: i64| Panel { x0: 20 + (k % 4) * (pw + 20), y0: top + gap + (k / 4) * (ph + gap) - 10, w: pw, h: ph, u0, u1, v0, v1 };
    let p0 = panel(0);
    for y in p0.y0..p0.y0 + p0.h {
        for x in p0.x0..p0.x0 + p0.w {
            let q = p0.world(x as f64 + 0.5, y as f64 + 0.5);
            let fi = ((q[0] - u0) / (u1 - u0) * gu as f64).clamp(0.0, gu as f64 - 1e-9);
            let fj = ((q[1] - v0) / (v1 - v0) * gv as f64).clamp(0.0, gv as f64 - 1e-9);
            let (i, j) = (fi as usize, fj as usize);
            let (ti, tj) = (fi - i as f64, fj - j as f64);
            let g = |a: usize, b: usize| rg[a * (gv + 1) + b];
            let v = (1.0 - ti) * (1.0 - tj) * g(i, j) + ti * (1.0 - tj) * g(i + 1, j) + (1.0 - ti) * tj * g(i, j + 1) + ti * tj * g(i + 1, j + 1);
            cv.set(x, y, color(v));
        }
    }
    cv.frame(p0.x0, p0.y0, p0.x0 + p0.w, p0.y0 + p0.h, render::BLACK);
    cv.text(p0.x0, p0.y0 - 12, &format!("REFERENCE (3-D Q2) {rref:.3}"), 1, render::BLACK);
    for (k, m) in PANELS.iter().enumerate() {
        let pn = panel(k as i64 + 1);
        cv.rect(pn.x0, pn.y0, pn.x0 + pn.w, pn.y0 + pn.h, render::GREY);
        let mut best = (f64::MIN, [0.0; 2]);
        for (j, &ti) in feature.iter().enumerate() {
            let t = &work.mesh.tris[ti];
            let q: [[f64; 2]; 3] = std::array::from_fn(|v| chart([t[3 * v] as f64, t[3 * v + 1] as f64, t[3 * v + 2] as f64]));
            cv.tri([pn.px(q[0][0], q[0][1]), pn.px(q[1][0], q[1][1]), pn.px(q[2][0], q[2][1])], vals[k][j], pn.clip(), &color);
            for vv in 0..3 {
                if vals[k][j][vv].is_finite() && vals[k][j][vv] > best.0 {
                    best = (vals[k][j][vv], if *m == "shell" { chart(centroid(t)) } else { q[vv] });
                }
            }
        }
        if best.0 > f64::MIN {
            pn.marker(&mut cv, best.1[0], best.1[1]);
        }
        cv.frame(pn.x0, pn.y0, pn.x0 + pn.w, pn.y0 + pn.h, render::BLACK);
        cv.text(pn.x0, pn.y0 - 12, &format!("{} {:.3} ({:+.1}%)", m.to_uppercase(), best.0, pct(best.0, rref)), 1, render::BLACK);
    }
    render::legend(&mut cv, w - 95, top + gap, 2 * (ph + gap) - gap, lo, hi, bands, "S1 MPA");
    cv.text(20, hgt - 14, "U = ARC LENGTH FROM THE PEAK LINE (PHI = 90 DEG) ALONG THE BORE, V = Z (0 = MID-PLANE / SYMMETRY)", 1, render::BLACK);
    cv.save_png(path);
}

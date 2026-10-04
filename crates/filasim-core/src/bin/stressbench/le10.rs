// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 Stefan Hermann (CNC Kitchen) <stefan@cnckitchen.com>

//! T10 — NAFEMS LE10 "thick plate pressure", scaled ×10 to mm-class (stress
//! is invariant under geometric scaling with a pressure load): quarter of an
//! elliptic annulus, inner (x/20)² + (y/10)² = 1, outer (x/32.5)² + (y/27.5)² = 1,
//! z ∈ [−3, 3]; 1 MPa pressure on z = +3; u_y = 0 on y = 0, u_x = 0 on x = 0,
//! u_x = u_y = 0 on the outer curved face, u_z = 0 on the outer face's
//! mid-plane line. Target σ_yy at D = (20, 0, 3): −5.38 MPa (published;
//! converged p-FEM −5.24/−5.25 per ESRD, the line constraint being
//! incompatible with 3-D elasticity). E is free; ν = 0.3 as specified.

use crate::fem2d::{BlockMesher, Mesh2, P2};
use crate::fem3d::{self, ElemSpec, Kind, Mesh3, Quad};
use crate::geom::{centroid, Part};
use crate::metrics::{self, pct};
use crate::shaftcase::E0;
use crate::tsv::Rows;
use filasim_core::attach::{assemble, BcKind, BcSpec};
use filasim_core::eps::material_factor;
use filasim_core::solve::active_nodes;
use filasim_core::stress::{cell_field_cut, cut_normals, recover_nodal, FieldKind};
use filasim_core::surfshell::{shell_stress, ShellOpts};
use filasim_core::{pad_for_levels, SolveSettings, TriMesh};
use std::f64::consts::PI;

const AI: (f64, f64) = (20.0, 10.0);
const AO: (f64, f64) = (32.5, 27.5);
const TZ: f64 = 3.0;
const PUB: f64 = -5.38;

fn ell(a: (f64, f64)) -> impl Fn(f64) -> P2 {
    move |s| {
        let t = 0.5 * PI * s;
        [a.0 * t.cos(), a.1 * t.sin()]
    }
}

fn mesh2d(level: u32) -> Mesh2 {
    let mut m = BlockMesher::new();
    let v00 = m.vert([AI.0, 0.0]);
    let v10 = m.vert([AO.0, 0.0]);
    let v01 = m.vert([0.0, AI.1]);
    let v11 = m.vert([0.0, AO.1]);
    let (nt, nr) = (6usize, 3usize);
    // Radial edges graded finer at the inner ellipse (first/last = 1/2).
    let e_b = m.edge(v00, v10, nr, "symy", crate::fem2d::graded_line([AI.0, 0.0], [AO.0, 0.0], 0.5));
    let e_t = m.edge(v01, v11, nr, "symx", crate::fem2d::graded_line([0.0, AI.1], [0.0, AO.1], 0.5));
    let e_l = m.edge(v00, v01, nt, "inner", ell(AI));
    let e_r = m.edge(v10, v11, nt, "outer", ell(AO));
    m.block((e_b, false), (e_r, false), (e_t, false), (e_l, false));
    m.build(level)
}

fn on_outer(p: [f64; 3]) -> bool {
    ((p[0] / AO.0).powi(2) + (p[1] / AO.1).powi(2) - 1.0).abs() < 1e-6
}

/// Body-fitted HEX27 reference ladder for σ_yy at D.
pub fn reference(nu: f64, levels: u32) -> (Vec<f64>, metrics::Richardson) {
    let inside = |_: [f64; 3]| true;
    let spec = ElemSpec { gauss_n: 3, sub_m: 1, alpha: 1.0, inside: &inside };
    let mut vals = Vec::new();
    for l in 0..=levels {
        let m2 = mesh2d(l);
        let nz = 4usize << l;
        let zs: Vec<f64> = (0..=2 * nz).map(|k| -TZ + 2.0 * TZ * k as f64 / (2 * nz) as f64).collect();
        let m: Mesh3 = fem3d::extrude(Kind::Hex27, &m2, &zs);
        let mut fixed = vec![false; 3 * m.nodes.len()];
        for (n, x) in m.nodes.iter().enumerate() {
            if x[1].abs() < 1e-9 {
                fixed[3 * n + 1] = true;
            }
            if x[0].abs() < 1e-9 {
                fixed[3 * n] = true;
            }
            if on_outer(*x) {
                fixed[3 * n] = true;
                fixed[3 * n + 1] = true;
                if x[2].abs() < 1e-9 {
                    fixed[3 * n + 2] = true;
                }
            }
        }
        let key = |_: usize| -> Option<u64> { None };
        let op = fem3d::build_operator(&m, E0, nu, &spec, &key, fixed);
        let mut f = vec![0.0; op.ndof];
        fem3d::face_traction(&m, &|x| (x[2] - TZ).abs() < 1e-9, [0.0, 0.0, -1.0], &mut f);
        let mg = fem3d::PMg::new(&m, &op, E0, nu, &spec);
        let out = fem3d::pcg(&op, &mg, &f, 1e-10, 3000);
        // D = (20, 0, 3): the element containing it.
        let d = [AI.0 + 1e-9, 1e-9, TZ - 1e-9];
        let mut v = f64::NAN;
        for el in 0..m.elems.len() {
            if let Some(xi) = fem3d::locate(&m, el, d) {
                let (s, _) = fem3d::stress_at(&m, &out.u, el, xi, E0, nu);
                v = s[1];
                break;
            }
        }
        println!("  LE10 ref level {l}: {} elems, {} iters, sigma_yy(D) = {v:.5}", m.elems.len(), out.iters);
        vals.push(v);
        let _ = Quad::Full(1.0);
    }
    let r = metrics::ladder_tail(&vals, 2.0).unwrap();
    (vals, r)
}

/// Triangle mesh of the LE10 quarter. Faces: 0 inner, 1 outer, 2 y = 0,
/// 3 x = 0, 4 top (pressure), 5 bottom.
pub fn part(nt: usize, nr: usize, nz: usize) -> Part {
    let mut tris: Vec<[f32; 9]> = Vec::new();
    let mut face: Vec<u32> = Vec::new();
    let mut quad = |a: [f64; 3], b: [f64; 3], c: [f64; 3], d: [f64; 3], f: u32| {
        let g = |p: [f64; 3]| [p[0] as f32, p[1] as f32, p[2] as f32];
        let (a, b, c, d) = (g(a), g(b), g(c), g(d));
        tris.push([a[0], a[1], a[2], b[0], b[1], b[2], c[0], c[1], c[2]]);
        tris.push([a[0], a[1], a[2], c[0], c[1], c[2], d[0], d[1], d[2]]);
        face.push(f);
        face.push(f);
    };
    let at = |i: usize, j: usize, z: f64| -> [f64; 3] {
        let t = 0.5 * PI * i as f64 / nt as f64;
        let s = j as f64 / nr as f64;
        let (pi, po) = ([AI.0 * t.cos(), AI.1 * t.sin()], [AO.0 * t.cos(), AO.1 * t.sin()]);
        [pi[0] + s * (po[0] - pi[0]), pi[1] + s * (po[1] - pi[1]), z]
    };
    let zz = |k: usize| -TZ + 2.0 * TZ * k as f64 / nz as f64;
    // In (t, s) the frame θ̂ × r̂ is −ẑ (t runs CCW from +x to +y, s outward).
    for i in 0..nt {
        for j in 0..nr {
            // Top (+z): r̂ first then θ̂.
            quad(at(i, j, TZ), at(i, j + 1, TZ), at(i + 1, j + 1, TZ), at(i + 1, j, TZ), 4);
            quad(at(i, j, -TZ), at(i + 1, j, -TZ), at(i + 1, j + 1, -TZ), at(i, j + 1, -TZ), 5);
        }
        for k in 0..nz {
            // Inner (normal toward the centre): θ̂ then −… (θ̂ × ẑ = r̂ ⇒ reverse).
            quad(at(i, 0, zz(k)), at(i, 0, zz(k + 1)), at(i + 1, 0, zz(k + 1)), at(i + 1, 0, zz(k)), 0);
            quad(at(i, nr, zz(k)), at(i + 1, nr, zz(k)), at(i + 1, nr, zz(k + 1)), at(i, nr, zz(k + 1)), 1);
        }
    }
    for j in 0..nr {
        for k in 0..nz {
            // y = 0 (t = 0): normal −y; x = 0 (t = 90°): normal −x.
            quad(at(0, j, zz(k)), at(0, j + 1, zz(k)), at(0, j + 1, zz(k + 1)), at(0, j, zz(k + 1)), 2);
            quad(at(nt, j, zz(k)), at(nt, j, zz(k + 1)), at(nt, j + 1, zz(k + 1)), at(nt, j + 1, zz(k)), 3);
        }
    }
    let p = Part { mesh: TriMesh::from_triangles(tris), face };
    let vol = 0.25 * PI * (AO.0 * AO.1 - AI.0 * AI.1) * 2.0 * TZ;
    let sv = crate::geom::signed_volume(&p.mesh);
    // Chordal faceting of the ellipses: allow 1 %.
    assert!((sv - vol).abs() / vol < 0.01, "LE10 volume {sv:.2} vs {vol:.2}: a face is inside-out");
    p
}

pub fn t10(rows: &mut Rows, md: &mut String) {
    let nu = 0.3;
    let (vals, r) = reference(nu, 2);
    md.push_str(&format!(
        "\n### T10 NAFEMS LE10 (×10 scale, nu = 0.3): σ_yy at D\n\nBody-fitted HEX27 levels 0–2: {}; best {:.4} ({}) — NOT accepted: D sits on the edge where the pressure face meets the free inner face (traction-discontinuity singularity; ESRD: the line constraint is incompatible with 3-D elasticity). All columns below are graded against the published NAFEMS target {PUB} ({:+.2} % vs our finest rung).\n\n",
        vals.iter().map(|v| format!("{v:.4}")).collect::<Vec<_>>().join(" / "),
        r.best(),
        metrics::fmt_rich(&r),
        pct(PUB, r.best())
    ));
    rows.i("ref.T10.syy_D", r.best());
    rows.i("ref.T10.gci_pct", 100.0 * r.uncertainty());
    let p = part(180, 40, 24);
    let faces = |f: u32| -> Vec<u32> { (0..p.face.len() as u32).filter(|&i| p.face[i as usize] == f).collect() };
    // The outer face's mid-plane LINE: outer triangles touching z = 0.
    let line: Vec<u32> = faces(1)
        .into_iter()
        .filter(|&i| {
            let t = &p.mesh.tris[i as usize];
            (0..3).any(|v| (t[3 * v + 2] as f64).abs() < 1e-6)
        })
        .collect();
    let d = [AI.0, 0.0, TZ];
    md.push_str("| h | cells | painted σyy(D) | vs ours % | vs NAFEMS % | mapT σyy(D) | vs ours % | shell σyy (inner face, nearest D) | vs ours % |\n|---|---|---|---|---|---|---|---|---|\n");
    for &h in &[1.0f64, 0.5, 0.25] {
        let grid = crate::geom::voxelize_aligned(&p.mesh, h, [0.0, 0.0, -TZ]);
        let bcs = vec![
            BcSpec { kind: BcKind::Frictionless, tris: faces(2) },
            BcSpec { kind: BcKind::Frictionless, tris: faces(3) },
            BcSpec { kind: BcKind::Displacement([true, true, false], [0.0; 3]), tris: faces(1) },
            BcSpec { kind: BcKind::Displacement([false, false, true], [0.0; 3]), tris: line.clone() },
            BcSpec { kind: BcKind::Pressure(1.0), tris: faces(4) },
        ];
        let s = SolveSettings { e0: E0, nu, tol: 1e-8, max_iter: 4000, ..Default::default() };
        let (pg, levels) = pad_for_levels(&grid, s.max_levels);
        let asm = assemble(&p.mesh, &pg, &bcs, None, &s).expect("assemble");
        let sol = filasim_core::solve_nodes(&pg, levels, &asm.problem, &s).expect("solve");
        // σ_yy readers at D.
        let mat = material_factor(&pg, &pg.scale);
        let cut = cut_normals(&pg);
        let syy = cell_field_cut(&pg, &sol.u, E0, nu, &mat, None, [0.0; 3], FieldKind::Syy, Some(&cut));
        let nodal = recover_nodal(&pg, &syy);
        let f = crate::readers::Fields::new(&pg, &sol.u, &pg.scale, E0, nu);
        // painted: the app's trilinear nodal sample at D.
        let painted = {
            let mut ff = crate::readers::Fields::new(&pg, &sol.u, &pg.scale, E0, nu);
            ff.s1_nodal = nodal.clone();
            ff.s1_cells = syy.clone();
            ff.painted_at(d)
        };
        let mapt = f.tensor_at(d, false).map(|t| t[1]).unwrap_or(f64::NAN);
        // Shell on the inner (traction-free) face: element nearest D.
        let work = crate::readers::working_mesh(&p);
        let inner: Vec<usize> = (0..work.mesh.tris.len()).filter(|&i| work.face[i] == 0).collect();
        let itris: Vec<[f32; 9]> = inner.iter().map(|&i| work.mesh.tris[i]).collect();
        let opts = ShellOpts::new(E0, nu, None);
        let act = active_nodes(&pg);
        let sh = shell_stress(&pg, &sol.u, &act, &itris, &opts);
        let mut best = (f64::MAX, f64::NAN);
        for (k, t) in itris.iter().enumerate() {
            if !sh.tris[k].ok {
                continue;
            }
            let c = centroid(t);
            let dd = (c[0] - d[0]).powi(2) + (c[1] - d[1]).powi(2) + (c[2] - d[2]).powi(2);
            if dd < best.0 {
                best = (dd, sh.tris[k].sigma[1] as f64);
            }
        }
        let rb = PUB; // the own ladder does not converge at D (edge singularity) — grade vs NAFEMS
        md.push_str(&format!(
            "| {h} | {} | {painted:.4} | {:+.2} | {:+.2} | {mapt:.4} | {:+.2} | {:.4} | {:+.2} |\n",
            pg.solid_count(),
            pct(painted, rb),
            pct(painted, PUB),
            pct(mapt, rb),
            best.1,
            pct(best.1, rb)
        ));
        println!("  LE10 h={h}: painted {painted:.4} ({:+.2} %), mapT {mapt:.4}, shell {:.4}", pct(painted, rb), best.1);
        rows.i(&format!("T10.h{h}.painted_err_pct"), pct(painted, rb));
        rows.i(&format!("T10.h{h}.mapT_err_pct"), pct(mapt, rb));
        rows.i(&format!("T10.h{h}.shell_err_pct"), pct(best.1, rb));
    }
}

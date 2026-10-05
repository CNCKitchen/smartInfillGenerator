// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 Stefan Hermann (CNC Kitchen) <stefan@cnckitchen.com>

//! **Stage 1.5 — readers at sharp edges.** The hook study (§11) found A1u
//! reading +5 % high at the 30° chamfer creases inside the §27 box, and the
//! shell readers winning there while losing on the shaft fillets. Three
//! crease rules for A1u were fixed BEFORE any of the runs below
//! (`readers::EdgeMode`): every one ignores sharp-edge neighbours in the
//! curvature estimate (A1e); A1es takes the shellS value at crease
//! vertices; A1eq refits crease vertices with a quadratic.
//!
//! Held-out guard, **T12**: a prismatic bar in PURE oblique bending, whose
//! Saint-Venant solution is exact for any section — σ_xx linear in (y, z),
//! every other component zero, so the state is uniaxial everywhere,
//! including ON a convex edge, where both faces are traction-free. Two
//! sections (sharp 90° edges; hook-style chamfers at 30° to the side face)
//! and two load cases (LC-A: σ ∝ y, uniform across the side face as on the
//! hook; LC-C: oblique, the peak on an edge with a gradient running into
//! it — the case that punishes any rule which simply reads edges from
//! inside the face).

use crate::geom::{centroid, rotate_part, rotate_point, signed_volume, voxelize_aligned, Part};
use crate::hookcase::{box_fields, solve, E_STEEL, NU, OFFSETS};
use crate::metrics::pct;
use crate::readers::{surface_values, working_mesh, Fields};
use crate::tsv::Rows;
use filasim_core::attach::{BcKind, BcSpec};
use filasim_core::mesh::TriMesh;
use filasim_core::surfshell::ShellOpts;
use filasim_core::VoxelGrid;

/// Readers graded in Stage 1.5.
pub const EDGE_READERS: [&str; 7] = ["painted", "shell", "shellS", "A1u", "A1e", "A1es", "A1eq"];

const L: f64 = 60.0;
const S0: f64 = 10.0;

/// T12 bar: convex section `poly` (CCW in (y, z)) extruded along x ∈ [0, L].
/// Face ids: 0 root cap, 1 tip cap, 2 + i the side through poly[i]→poly[i+1].
/// Long faces in strips of `seg` mm; caps fanned from the centroid and each
/// fan triangle subdivided to edges ≤ `cap` (a fine traction mesh).
pub(crate) fn bar(poly: &[[f64; 2]], seg: f64, cap: f64) -> Part {
    let mut tris: Vec<[f32; 9]> = Vec::new();
    let mut face = Vec::new();
    let v3 = |x: f64, q: [f64; 2]| [x, q[0], q[1]];
    let mut push = |a: [f64; 3], b: [f64; 3], c: [f64; 3], f: u32| {
        tris.push([a[0] as f32, a[1] as f32, a[2] as f32, b[0] as f32, b[1] as f32, b[2] as f32, c[0] as f32, c[1] as f32, c[2] as f32]);
        face.push(f);
    };
    let nx = (L / seg).ceil() as usize;
    let n = poly.len();
    for i in 0..n {
        let (a, b) = (poly[i], poly[(i + 1) % n]);
        for k in 0..nx {
            let (x0, x1) = (L * k as f64 / nx as f64, L * (k + 1) as f64 / nx as f64);
            // Outward normal (dz, −dy) for a CCW polygon: order so that
            // (p1 − p0) × (p2 − p0) points outward.
            push(v3(x0, a), v3(x0, b), v3(x1, b), 2 + i as u32);
            push(v3(x0, a), v3(x1, b), v3(x1, a), 2 + i as u32);
        }
    }
    let c = [poly.iter().map(|p| p[0]).sum::<f64>() / n as f64, poly.iter().map(|p| p[1]).sum::<f64>() / n as f64];
    for i in 0..n {
        let (a, b) = (poly[i], poly[(i + 1) % n]);
        let emax = [((a[0] - c[0]).hypot(a[1] - c[1])), ((b[0] - c[0]).hypot(b[1] - c[1])), ((b[0] - a[0]).hypot(b[1] - a[1]))].iter().cloned().fold(0.0, f64::max);
        let m = ((emax / cap).ceil() as usize).max(1);
        let pt = |u: f64, v: f64| [c[0] + u * (a[0] - c[0]) + v * (b[0] - c[0]), c[1] + u * (a[1] - c[1]) + v * (b[1] - c[1])];
        let mf = m as f64;
        for ii in 0..m {
            for jj in 0..(m - ii) {
                let (u0, v0) = (ii as f64 / mf, jj as f64 / mf);
                let p00 = pt(u0, v0);
                let p10 = pt(u0 + 1.0 / mf, v0);
                let p01 = pt(u0, v0 + 1.0 / mf);
                // Tip cap (+x outward): (c, a, b) order is CCW seen from +x.
                push(v3(L, p00), v3(L, p10), v3(L, p01), 1);
                push(v3(0.0, p00), v3(0.0, p01), v3(0.0, p10), 0);
                if ii + jj + 1 < m {
                    let p11 = pt(u0 + 1.0 / mf, v0 + 1.0 / mf);
                    push(v3(L, p10), v3(L, p11), v3(L, p01), 1);
                    push(v3(0.0, p10), v3(0.0, p01), v3(0.0, p11), 0);
                }
            }
        }
    }
    let part = Part { mesh: TriMesh::from_triangles(tris), face };
    // Analytic-volume guard: an inside-out face aborts the run.
    let area = 0.5 * (0..n).map(|i| poly[i][0] * poly[(i + 1) % n][1] - poly[(i + 1) % n][0] * poly[i][1]).sum::<f64>();
    let vol = signed_volume(&part.mesh);
    assert!((vol - area * L).abs() < 1e-3 * area * L, "T12 bar volume {vol} vs {}", area * L);
    part
}

pub(crate) struct Section {
    pub id: &'static str,
    pub poly: Vec<[f64; 2]>,
}

pub(crate) fn sections() -> Vec<Section> {
    let (b2, t2) = (5.0, 3.0);
    // Chamfer: normal 30° from the side face's (+y), like the hook's
    // (|n_z| = 0.5): Δz = 1.5 down the side, Δy = 1.5·tan 30° along the top.
    let (dz, dy) = (1.5, 1.5 * 30f64.to_radians().tan());
    vec![
        Section { id: "sharp", poly: vec![[b2, -t2], [b2, t2], [-b2, t2], [-b2, -t2]] },
        Section {
            id: "chamfer30",
            poly: vec![
                [b2, -t2 + dz],
                [b2, t2 - dz],
                [b2 - dy, t2],
                [-b2 + dy, t2],
                [-b2, t2 - dz],
                [-b2, -t2 + dz],
                [-b2 + dy, -t2],
                [b2 - dy, -t2],
            ],
        },
    ]
}

/// σ_xx(y, z) of each load case (MPa); pure bending, zero resultant force.
pub(crate) fn load_cases() -> Vec<(&'static str, [f64; 2])> {
    vec![("LC-A", [S0 / 5.0, 0.0]), ("LC-C", [S0 / 5.0, 0.25 * S0 / 3.0])]
}

/// Root fixed; the tip cap carries the linear σ_xx as 16 bins of cap
/// triangles grouped by their centroid stress, each bin loaded with its
/// resultant Σ σ·A along the bar axis (one spec per triangle makes `assemble`
/// crawl). Statically equivalent to the pure moment; Saint-Venant restores
/// the exact field within a section depth, and the graded window is ≥ 20 mm
/// from the tip.
pub(crate) fn tip_load(part: &Part, sigma: &dyn Fn([f64; 3]) -> f64, rot: &dyn Fn([f64; 3]) -> [f64; 3]) -> Vec<BcSpec> {
    let mut out = vec![BcSpec { kind: BcKind::Fixed, tris: (0..part.face.len() as u32).filter(|&i| part.face[i as usize] == 0).collect() }];
    let cap: Vec<(u32, f64, f64)> = (0..part.face.len())
        .filter(|&i| part.face[i] == 1)
        .map(|i| {
            let t = &part.mesh.tris[i];
            let a = [t[3] as f64 - t[0] as f64, t[4] as f64 - t[1] as f64, t[5] as f64 - t[2] as f64];
            let b = [t[6] as f64 - t[0] as f64, t[7] as f64 - t[1] as f64, t[8] as f64 - t[2] as f64];
            let area = 0.5 * ((a[1] * b[2] - a[2] * b[1]).powi(2) + (a[2] * b[0] - a[0] * b[2]).powi(2) + (a[0] * b[1] - a[1] * b[0]).powi(2)).sqrt();
            (i as u32, sigma(centroid(t)), area)
        })
        .collect();
    let lo = cap.iter().map(|c| c.1).fold(f64::MAX, f64::min);
    let hi = cap.iter().map(|c| c.1).fold(f64::MIN, f64::max);
    const BINS: usize = 16;
    for b in 0..BINS {
        let (b0, b1) = (lo + (hi - lo) * b as f64 / BINS as f64, lo + (hi - lo) * (b + 1) as f64 / BINS as f64);
        let sel: Vec<&(u32, f64, f64)> = cap.iter().filter(|c| c.1 >= b0 && (c.1 < b1 || (b == BINS - 1 && c.1 <= b1))).collect();
        if sel.is_empty() {
            continue;
        }
        let f: f64 = sel.iter().map(|c| c.1 * c.2).sum();
        out.push(BcSpec { kind: BcKind::Force(rot([f, 0.0, 0.0])), tris: sel.iter().map(|c| c.0).collect() });
    }
    out
}

struct Grade {
    peak: f64,
    crease_mean: f64,
    crease_min: f64,
    face_mean: f64,
}

/// Grade one reader's per-corner values against the exact σ_xx: peak error
/// vs the exact max over the scored corners; mean / min signed error (% of
/// the exact max) over crease corners and over face-interior corners.
fn grade(vals: &[[f64; 3]], work: &Part, tris: &[usize], body: &dyn Fn([f64; 3]) -> [f64; 3], sigma: &dyn Fn([f64; 3]) -> f64, crease_yz: &[[f64; 2]], smax: f64) -> Grade {
    let (mut pk, mut cs, mut cn, mut cmin, mut fs, mut fnn) = (f64::NAN, 0.0, 0usize, f64::NAN, 0.0, 0usize);
    for (j, &i) in tris.iter().enumerate() {
        let t = &work.mesh.tris[i];
        for k in 0..3 {
            let v = vals[j][k];
            if !v.is_finite() {
                continue;
            }
            let p = body([t[3 * k] as f64, t[3 * k + 1] as f64, t[3 * k + 2] as f64]);
            let ex = sigma(p).abs();
            pk = pk.max(v);
            let e = 100.0 * (v - ex) / smax;
            if crease_yz.iter().any(|q| (q[0] - p[1]).abs() < 1e-3 && (q[1] - p[2]).abs() < 1e-3) {
                cs += e;
                cn += 1;
                cmin = cmin.min(e);
            } else {
                fs += e;
                fnn += 1;
            }
        }
    }
    Grade {
        peak: pct(pk, smax),
        crease_mean: if cn > 0 { cs / cn as f64 } else { f64::NAN },
        crease_min: cmin,
        face_mean: if fnn > 0 { fs / fnn as f64 } else { f64::NAN },
    }
}

/// T12 over placements, global field and §27 box, every reader.
pub fn t12(rows: &mut Rows, md: &mut String, hs: &[f64]) {
    t12_with(rows, md, hs, &EDGE_READERS)
}

/// [`t12`] with an explicit reader list (the §28.3 port check adds `A1eqc`).
pub fn t12_with(rows: &mut Rows, md: &mut String, hs: &[f64], readers: &[&str]) {
    let opts = ShellOpts::new(E_STEEL, NU, None);
    let n3 = (1.0f64 + 4.0 + 9.0).sqrt();
    let rots: Vec<(&str, [f64; 3], f64)> = vec![
        ("roll15", [1.0, 0.0, 0.0], 15.0),
        ("roll30", [1.0, 0.0, 0.0], 30.0),
        ("yaw10", [0.0, 0.0, 1.0], 10.0),
        ("obl37", [1.0 / n3, 2.0 / n3, 3.0 / n3], 37.0),
    ];
    for sec in sections() {
        let base = bar(&sec.poly, 1.0, 0.25);
        let crease_yz = sec.poly.clone();
        for (lc, coef) in load_cases() {
            let sigma = |p: [f64; 3]| coef[0] * p[1] + coef[1] * p[2];
            let smax = sec.poly.iter().map(|q| coef[0] * q[0] + coef[1] * q[1]).fold(f64::MIN, f64::max);
            for &h in hs {
                md.push_str(&format!(
                    "\n#### T12 {} {lc}, h = {h} (σ_max = {smax:.3} MPa; cell entries: peak % / crease mean % / face mean %)\n\n| placement | field | {} |\n|---|---|{}\n",
                    sec.id,
                    readers.join(" | "),
                    "---|".repeat(readers.len())
                ));
                let mut acc: Vec<Vec<(f64, f64, f64, f64)>> = vec![Vec::new(); 2 * readers.len()];
                let mut placements: Vec<(String, [f64; 3], f64, Option<[f64; 3]>)> = Vec::new();
                for (key, d) in OFFSETS.iter().take(4).chain(OFFSETS.iter().skip(7)) {
                    placements.push((key.to_string(), [1.0, 0.0, 0.0], 0.0, Some(*d)));
                }
                for (key, axis, deg) in &rots {
                    placements.push((key.to_string(), *axis, *deg, None));
                }
                for (key, axis, deg, off) in placements {
                    let ang = deg.to_radians();
                    let part = if deg == 0.0 { Part { mesh: base.mesh.clone(), face: base.face.clone() } } else { rotate_part(&base, axis, ang) };
                    let rot = |q: [f64; 3]| rotate_point(q, axis, ang);
                    let body = |q: [f64; 3]| rotate_point(q, axis, -ang);
                    let bc = tip_load(&part, &|q| sigma(body(q)), &rot);
                    let grid = match off {
                        Some(d) => {
                            let (lo, _) = part.mesh.bounds().expect("empty");
                            voxelize_aligned(&part.mesh, h, [lo[0] - d[0] * h, lo[1] - d[1] * h, lo[2] - d[2] * h])
                        }
                        None => VoxelGrid::voxelize(&part.mesh, h),
                    };
                    let run = solve(&part, grid, &bc);
                    let mut f = Fields::new_vm(&run.grid, &run.u, &run.grid.scale, E_STEEL, NU);
                    f.set_free(&part, &bc);
                    let work = working_mesh(&part);
                    // Scored: side + chamfer faces over x ∈ [27, 33] (pure
                    // bending is uniform along x; 6 mm = 12–24 cells keeps the
                    // A1u-family cost down), tension side within half the max.
                    let feature: Vec<usize> = (0..work.mesh.tris.len())
                        .filter(|&i| {
                            let c = body(centroid(&work.mesh.tris[i]));
                            work.face[i] >= 2 && c[0] > 27.0 && c[0] < 33.0 && sigma(c) > 0.5 * smax
                        })
                        .collect();
                    let (ff, bfeat, _) = box_fields(&part, &work, &feature, &opts, &f, &run, &bc, h);
                    for (fi, (label, fld, tris)) in [("global", &f, &feature), ("box", &ff, &bfeat)].into_iter().enumerate() {
                        let mut mask = vec![false; work.mesh.tris.len()];
                        for &i in tris.iter() {
                            mask[i] = true;
                        }
                        let mut cells = Vec::new();
                        for (k, m) in readers.iter().enumerate() {
                            let vals = surface_values(m, fld, &work, tris, &mask, &opts);
                            let g = grade(&vals, &work, tris, &body, &sigma, &crease_yz, smax);
                            acc[fi * readers.len() + k].push((g.peak, g.crease_mean, g.face_mean, g.crease_min));
                            let tag = format!("T12.{}.{lc}.h{h}.{key}.{label}.{m}", sec.id);
                            rows.i(&format!("{tag}.peak_pct"), g.peak);
                            rows.i(&format!("{tag}.crease_mean_pct"), g.crease_mean);
                            cells.push(format!("{:+.1} / {:+.1} / {:+.1}", g.peak, g.crease_mean, g.face_mean));
                        }
                        md.push_str(&format!("| {key} | {label} | {} |\n", cells.join(" | ")));
                    }
                    println!("  T12 {} {lc} h={h} {key} done", sec.id);
                }
                // Summary per field: peak min…max, crease mean, worst crease vertex.
                for (fi, label) in ["global", "box"].iter().enumerate() {
                    let cells: Vec<String> = (0..readers.len())
                        .map(|k| {
                            let v = &acc[fi * readers.len() + k];
                            let pmin = v.iter().map(|x| x.0).fold(f64::MAX, f64::min);
                            let pmax = v.iter().map(|x| x.0).fold(f64::MIN, f64::max);
                            let cm = v.iter().map(|x| x.1).sum::<f64>() / v.len() as f64;
                            let cw = v.iter().map(|x| x.3).fold(f64::MAX, f64::min);
                            let m = readers[k];
                            rows.i(&format!("T12.{}.{lc}.h{h}.{label}.{m}.peak_min_pct", sec.id), pmin);
                            rows.i(&format!("T12.{}.{lc}.h{h}.{label}.{m}.peak_max_pct", sec.id), pmax);
                            rows.i(&format!("T12.{}.{lc}.h{h}.{label}.{m}.crease_mean_pct", sec.id), cm);
                            format!("**{pmin:+.1} … {pmax:+.1}** / {cm:+.1} (worst {cw:+.1})")
                        })
                        .collect();
                    md.push_str(&format!("| **summary** | {label} | {} |\n", cells.join(" | ")));
                }
            }
        }
    }
}

/// The Stage-1 shaft-fillet box cases (§10.6) re-read with the Stage-1.5
/// readers: the crease rules must leave tangent fillets alone.
pub fn shafts_box(rows: &mut Rows, md: &mut String, cases: &[crate::shaftcase::ShaftCase]) {
    shafts_box_with(rows, md, cases, &EDGE_READERS)
}

/// [`shafts_box`] with an explicit reader list.
pub fn shafts_box_with(rows: &mut Rows, md: &mut String, cases: &[crate::shaftcase::ShaftCase], readers: &[&str]) {
    use crate::geom::Profile;
    use crate::readers::read;
    use crate::shaftcase::{self, E0};
    use filasim_core::submodel::{self, RefineRequest};
    use filasim_core::surfshell::scored_tris;
    use filasim_core::SolveSettings;
    use std::f64::consts::PI;
    let peak = |s: &[crate::readers::Sample]| s.iter().map(|x| x.v).filter(|v| v.is_finite()).fold(f64::NAN, f64::max);
    md.push_str(&format!(
        "\n#### Shaft fillets in the §27 box (§10.6 cases), σ₁, signed peak error vs the axisymmetric reference (%)\n\n| case | LC | driver h_c | {} |\n|---|---|---|{}\n",
        readers.join(" | "),
        "---|".repeat(readers.len())
    ));
    for case in cases {
        let nu = case.nu;
        let sh = case.shaft;
        let prof = Profile::shaft(sh.rb, sh.rs, sh.rf, sh.zs, sh.len);
        let work = working_mesh(&case.part);
        let opts = ShellOpts::new(E0, nu, None);
        let hcs: Vec<f64> = if case.id.starts_with("T8") { vec![0.4] } else { vec![0.5, 0.25] };
        for (lc, load) in case.loads.clone() {
            let rf = shaftcase::reference(case, load, 3);
            let bcs = shaftcase::bcs_for(&case.part, sh.len, load);
            for &hc in &hcs {
                let grid = VoxelGrid::voxelize(&case.part.mesh, hc);
                let sv = shaftcase::solve(&case.part, grid, 0.0, &bcs, nu);
                let phi = if rf.axisymmetric { PI } else { rf.at_theta };
                let q = prof.at(rf.at_s);
                let center = [q[0], q[1] * phi.cos(), q[1] * phi.sin()];
                let s = SolveSettings { e0: E0, nu, tol: 1e-8, max_iter: 4000, ..Default::default() };
                let req = RefineRequest {
                    mesh: &case.part.mesh,
                    global: &sv.grid,
                    u_global: &sv.u,
                    eps_global: None,
                    bcs: &bcs,
                    settings: &s,
                    accel: [0.0; 3],
                    density: 1.24e-9,
                    printed: None,
                    center,
                    half_cells: 8,
                    refine: 4,
                    cell_cap: 12_000_000,
                };
                let (plan, run, _) = submodel::refine(&req).expect("refine");
                let mut ff = Fields::new(&run.grid, &run.u, &run.eps, E0, nu);
                ff.set_free(&case.part, &bcs);
                let ftris: Vec<[f32; 9]> = (0..work.mesh.tris.len()).filter(|&i| work.face[i] == case.fillet_face).map(|i| work.mesh.tris[i]).collect();
                let keep = scored_tris(&run.grid, &ftris, plan.lo, plan.hi, plan.open, 2.0 * hc, None);
                let inbox = |t: &[f32; 9]| (0..3).all(|d| centroid(t)[d] >= plan.lo[d] && centroid(t)[d] <= plan.hi[d]);
                let feature: Vec<usize> = (0..work.mesh.tris.len())
                    .filter(|&i| work.face[i] == case.fillet_face)
                    .enumerate()
                    .filter(|&(k, i)| keep[k] && inbox(&work.mesh.tris[i]))
                    .map(|(_, i)| i)
                    .collect();
                let cells: Vec<String> = readers
                    .iter()
                    .map(|m| {
                        let v = pct(peak(&read(m, &ff, &work, &feature, &opts)), rf.s1);
                        rows.i(&format!("S15box.{}.{lc}.hc{hc}.{m}.pct", case.id), v);
                        format!("{v:+.1}")
                    })
                    .collect();
                md.push_str(&format!("| {} | {lc} | {hc} | {} |\n", case.id, cells.join(" | ")));
                println!("  shafts box {} {lc} hc={hc} done", case.id);
            }
        }
    }
}

// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 Stefan Hermann (CNC Kitchen) <stefan@cnckitchen.com>

//! **Deep probe on an STL import** (2026-10-06). Stefan's screenshot of
//! `hook5 v3.stl`: the §28 headline (A1eq) read 12.67 MPa where the box's own
//! cells read 20.30 and Ansys 19.8 — the overlay coloured only a sliver of
//! triangles. The §28.3 validation ran every family as a STEP import, so this
//! runs the SAME production probe on the same part both ways: the STL with the
//! app's STL working mesh (barycentric subdivision, 10° patches as face ids),
//! and the STEP with the app's STEP working mesh (capped edges, CAD faces).
//! Same loads (the Ansys hook case, carried onto the STL by nearest STEP
//! face), same click rule (painted max on the throat wall). No
//! re-tessellation on either, to isolate the surface.

use crate::geom::{centroid, Part};
use crate::metrics::pct;
use crate::readers::{read, working_mesh, Fields};
use crate::s28::{load_step_part, root};
use crate::shaftcase::stat;
use filasim_core::attach::{assemble, BcKind, BcSpec};
use filasim_core::deepprobe::{deep_probe, DeepRequest, PeakKind, GATE_CELLS};
use filasim_core::submodel::RefineRequest;
use filasim_core::surfshell::ShellOpts;
use filasim_core::{pad_for_levels, TriMesh, VoxelGrid};
use std::time::Instant;

/// Closest point on triangle `t` to `p` (Ericson, Real-Time Collision
/// Detection §5.1.5).
fn closest_on_tri(p: [f64; 3], t: &[f32; 9]) -> [f64; 3] {
    let v = |k: usize| [t[3 * k] as f64, t[3 * k + 1] as f64, t[3 * k + 2] as f64];
    let (a, b, c) = (v(0), v(1), v(2));
    let sub = |x: [f64; 3], y: [f64; 3]| [x[0] - y[0], x[1] - y[1], x[2] - y[2]];
    let dot = |x: [f64; 3], y: [f64; 3]| x[0] * y[0] + x[1] * y[1] + x[2] * y[2];
    let add = |x: [f64; 3], y: [f64; 3], s: f64| [x[0] + s * y[0], x[1] + s * y[1], x[2] + s * y[2]];
    let (ab, ac, ap) = (sub(b, a), sub(c, a), sub(p, a));
    let (d1, d2) = (dot(ab, ap), dot(ac, ap));
    if d1 <= 0.0 && d2 <= 0.0 {
        return a;
    }
    let bp = sub(p, b);
    let (d3, d4) = (dot(ab, bp), dot(ac, bp));
    if d3 >= 0.0 && d4 <= d3 {
        return b;
    }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        return add(a, ab, d1 / (d1 - d3));
    }
    let cp = sub(p, c);
    let (d5, d6) = (dot(ab, cp), dot(ac, cp));
    if d6 >= 0.0 && d5 <= d6 {
        return c;
    }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        return add(a, ac, d2 / (d2 - d6));
    }
    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
        return add(b, sub(c, b), (d4 - d3) / ((d4 - d3) + (d5 - d6)));
    }
    let den = 1.0 / (va + vb + vc);
    add(add(a, ab, vb * den), ac, vc * den)
}

fn dist(a: [f64; 3], b: [f64; 3]) -> f64 {
    (0..3).map(|k| (a[k] - b[k]).powi(2)).sum::<f64>().sqrt()
}

/// Dense STEP face of every triangle of `mesh`: the face of the nearest
/// triangle of `step` (centroid to triangle).
pub(crate) fn faces_by_proximity(mesh: &TriMesh, step: &Part) -> Vec<u32> {
    let bb: Vec<([f64; 3], [f64; 3])> = step
        .mesh
        .tris
        .iter()
        .map(|t| {
            let mut lo = [f64::MAX; 3];
            let mut hi = [f64::MIN; 3];
            for k in 0..3 {
                for d in 0..3 {
                    lo[d] = lo[d].min(t[3 * k + d] as f64);
                    hi[d] = hi[d].max(t[3 * k + d] as f64);
                }
            }
            (lo, hi)
        })
        .collect();
    mesh.tris
        .iter()
        .map(|t| {
            let c = centroid(t);
            let mut best = (f64::MAX, 0u32);
            for pad in [0.05, 0.5, 5.0] {
                for (i, s) in step.mesh.tris.iter().enumerate() {
                    let (lo, hi) = bb[i];
                    if (0..3).any(|d| c[d] < lo[d] - pad || c[d] > hi[d] + pad) {
                        continue;
                    }
                    let d = dist(closest_on_tri(c, s), c);
                    if d < best.0 {
                        best = (d, step.face[i]);
                    }
                }
                if best.0 < pad {
                    break;
                }
            }
            best.1
        })
        .collect()
}

/// The box surface with reading points at the box's own resolution: every
/// triangle reaching within `pad` of the box [`lo`, `hi`] is split 1→4 at its
/// edge midpoints `levels` times (the same count everywhere, so shared edges
/// split identically and the region stays conforming; T-junctions only where
/// it meets the untouched rest). Planar facets stay planar — the geometry, and
/// so the voxelization, is unchanged; only where A1eq can read moves. Faces
/// and BCs are inherited from the parent triangle.
fn subdivide_region(mesh: &TriMesh, face: &[u32], bcs: &[BcSpec], lo: [f64; 3], hi: [f64; 3], pad: f64, target: f64) -> (TriMesh, Vec<u32>, Vec<BcSpec>, usize) {
    let near = |t: &[f32; 9]| {
        (0..3).all(|d| {
            let a = (t[d] as f64).min(t[3 + d] as f64).min(t[6 + d] as f64);
            let b = (t[d] as f64).max(t[3 + d] as f64).max(t[6 + d] as f64);
            b >= lo[d] - pad && a <= hi[d] + pad
        })
    };
    let edge = |t: &[f32; 9]| -> f64 {
        let v = |k: usize| [t[3 * k] as f64, t[3 * k + 1] as f64, t[3 * k + 2] as f64];
        dist(v(0), v(1)).max(dist(v(1), v(2))).max(dist(v(2), v(0)))
    };
    let longest = mesh.tris.iter().filter(|t| near(t)).map(edge).fold(0.0, f64::max);
    let levels = if longest > target { (longest / target).log2().ceil() as usize } else { 0 };
    let mut bc_of: Vec<Vec<usize>> = vec![Vec::new(); mesh.tris.len()];
    for (bi, b) in bcs.iter().enumerate() {
        for &t in &b.tris {
            bc_of[t as usize].push(bi);
        }
    }
    let mut out = Vec::new();
    let mut ofs = Vec::new();
    let mut obcs: Vec<BcSpec> = bcs.iter().map(|b| BcSpec { kind: b.kind.clone(), tris: Vec::new() }).collect();
    for (i, t) in mesh.tris.iter().enumerate() {
        let mut cur = vec![*t];
        if near(t) {
            for _ in 0..levels {
                let mut nxt = Vec::with_capacity(cur.len() * 4);
                for q in &cur {
                    let m = |a: usize, b: usize| -> [f32; 3] { std::array::from_fn(|d| 0.5 * (q[3 * a + d] + q[3 * b + d])) };
                    let v = |k: usize| -> [f32; 3] { [q[3 * k], q[3 * k + 1], q[3 * k + 2]] };
                    let (a, b, c, ab, bc, ca) = (v(0), v(1), v(2), m(0, 1), m(1, 2), m(2, 0));
                    let tri = |x: [f32; 3], y: [f32; 3], z: [f32; 3]| [x[0], x[1], x[2], y[0], y[1], y[2], z[0], z[1], z[2]];
                    nxt.extend([tri(a, ab, ca), tri(ab, b, bc), tri(ca, bc, c), tri(ab, bc, ca)]);
                }
                cur = nxt;
            }
        }
        for q in cur {
            for &bi in &bc_of[i] {
                obcs[bi].tris.push(out.len() as u32);
            }
            out.push(q);
            ofs.push(face[i]);
        }
    }
    (TriMesh::from_triangles(out), ofs, obcs, levels)
}

/// `stressbench s28stl [--h 0.5,0.25] [--global]`. Without `--global` the click
/// is the painted max on the throat wall (the bench's scoped Ansys reference,
/// 11.56 MPa); with it, the painted max over every free triangle more than
/// 3 mm from a BC — the window corner where Ansys's own global max sits
/// (19.809 MPa on Stefan's 2026-10-06 screenshot, one mesh, not extrapolated).
pub fn run(md: &mut String, hs: &[f64], global: bool) {
    use filasim_core::stress::{cell_field_cut, cut_normals, FieldKind};
    let Some(sp) = load_step_part("hook", "CNCKTestHook.step") else { return };
    let rf = if global { 19.809 } else { crate::hookcase::ansys_reference().0 };
    let dense = |e: u32| sp.ents.iter().position(|&x| x == e).map(|d| d as u32).expect("hook entity");
    let (fx, ld) = (dense(crate::hookcase::FIXED_ENT), dense(crate::hookcase::LOAD_ENT));
    let scope: Vec<u32> = crate::hookcase::SCOPE_ENTS.iter().map(|&e| dense(e)).collect();
    let bytes = std::fs::read(root().join("hook5 v3.stl")).expect("hook5 v3.stl");
    let stl = TriMesh::from_stl(&bytes).expect("stl");
    let (slo, shi) = stl.bounds().unwrap();
    let (plo, phi) = sp.part.mesh.bounds().unwrap();
    md.push_str(&format!(
        "\n### Deep probe: hook as STL vs STEP\n\nSTL {} triangles, bounds {:.3?} … {:.3?}; STEP {} triangles, bounds {:.3?} … {:.3?}. Reference (Ansys, throat wall) {rf:.3} MPa.\n\n",
        stl.tris.len(),
        slo,
        shi,
        sp.part.mesh.tris.len(),
        plo,
        phi
    ));
    let t0 = Instant::now();
    let stl_face = faces_by_proximity(&stl, &sp.part);
    println!("  face mapping {:.1} s", t0.elapsed().as_secs_f64());
    // The app's working meshes: STL → barycentric subdivision + 10° patches;
    // STEP → capped edges + CAD faces.
    let diag = dist(slo, shi);
    let (sw, sparents) = stl.subdivided_with_parents(diag / 60.0, 160_000);
    let seg = filasim_core::segment::segment(&stl, 10.0);
    let stl_face_w: Vec<u32> = sparents.iter().map(|&p| stl_face[p as usize]).collect();
    let stl_patch_w: Vec<u32> = sparents.iter().map(|&p| seg.patch_of_tri[p as usize]).collect();
    let work = working_mesh(&sp.part);
    let cases: [(&str, &TriMesh, &[u32], &[u32]); 2] =
        [("STL", &sw, &stl_face_w, &stl_patch_w), ("STEP", &work.mesh, &work.face, &work.face)];
    md.push_str(&format!(
        "Working meshes: STL {} triangles ({} patches at 10°), STEP {} triangles.\n\n",
        sw.tris.len(),
        seg.patch_count,
        work.mesh.tris.len()
    ));
    md.push_str("| import | h | spot (click) | box h | A1eq first → deepest | err % | box cell max | err % | gate | ρ (cells) | in-box tris | scored | read | A1eq peak ↔ cell max (mm) | read tri ≤ 1.5 cells from the cell max |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
");
    for &h in hs {
        // Global mode: the clicks are the STL's top painted hot spots, reused
        // on the STEP so both imports are probed at the same places.
        let mut spots: Vec<[f64; 3]> = Vec::new();
        for (name, mesh, face, patch) in cases {
            let s = crate::hookcase::settings();
            let tris_of = |f: u32| -> Vec<u32> { (0..face.len() as u32).filter(|&i| face[i as usize] == f).collect() };
            let bcs = vec![
                BcSpec { kind: BcKind::Fixed, tris: tris_of(fx) },
                BcSpec { kind: BcKind::Force([0.0, -crate::hookcase::FORCE, 0.0]), tris: tris_of(ld) },
            ];
            let part = Part { mesh: mesh.clone(), face: face.to_vec() };
            let grid = VoxelGrid::voxelize(mesh, h);
            let (pg, levels) = pad_for_levels(&grid, s.max_levels);
            let asm = assemble(mesh, &pg, &bcs, None, &s).expect("assemble");
            let sol = filasim_core::solve_nodes(&pg, levels, &asm.problem, &s).expect("solve");
            let mut f = Fields::new_vm(&pg, &sol.u, &pg.scale, s.e0, s.nu);
            f.set_free(&part, &bcs);
            let opts = ShellOpts::new(s.e0, s.nu, None);
            let clicks: Vec<[f64; 3]> = if global {
                if spots.is_empty() {
                    let bc_c: Vec<[f64; 3]> = bcs.iter().flat_map(|b| b.tris.iter().map(|&t| centroid(&mesh.tris[t as usize]))).collect();
                    let all: Vec<usize> = (0..face.len()).filter(|&i| bc_c.iter().all(|b| dist(*b, centroid(&mesh.tris[i])) > 1.5)).collect();
                    let mut smp = read("painted", &f, &part, &all, &opts);
                    smp.retain(|x| x.v.is_finite());
                    smp.sort_by(|a, b| b.v.partial_cmp(&a.v).unwrap());
                    for x in &smp {
                        if spots.len() >= 6 {
                            break;
                        }
                        if spots.iter().all(|q| dist(*q, x.p) > 4.0) {
                            println!("  hot spot {}: {:.2?} painted {:.2}", spots.len(), x.p, x.v);
                            spots.push(x.p);
                        }
                    }
                }
                spots.clone()
            } else {
                let feature: Vec<usize> = (0..face.len()).filter(|&i| scope.contains(&face[i])).collect();
                vec![stat(&read("painted", &f, &part, &feature, &opts)).at]
            };
            for (si, &click) in clicks.iter().enumerate() {
              let plan0 = filasim_core::submodel::plan(&pg, click, 8, 4).expect("plan");
              let (smesh, sface, sbcs, levels) = subdivide_region(mesh, patch, &bcs, plan0.lo, plan0.hi, 6.0 * plan0.h, plan0.h);
              for (variant, mesh, patch, bcs) in [("as imported", mesh, patch, &bcs[..]), ("subdivided", &smesh, &sface[..], &sbcs[..])] {
                if variant == "subdivided" {
                    println!("    subdivided: {levels} levels, {} triangles", mesh.tris.len());
                }
                let req = DeepRequest {
                    refine: RefineRequest {
                        mesh,
                        global: &pg,
                        u_global: &sol.u,
                        eps_global: None,
                        bcs,
                        settings: &s,
                        accel: [0.0; 3],
                        density: 7.85e-9,
                        printed: None,
                        center: click,
                        half_cells: 8,
                        refine: 4,
                        cell_cap: 12_000_000,
                    },
                    face: patch,
                    kind: PeakKind::VonMises,
                    gate: Some(GATE_CELLS),
                };
                let res = match deep_probe(&req) {
                    Ok(r) => r,
                    Err(e) => {
                        println!("  {name} h={h} spot {si}: probe refused: {e}");
                        continue;
                    }
                };
                let d = res.deepest();
                let g = &d.run.grid;
                let mat = filasim_core::eps::material_factor(g, &d.run.eps);
                let cells = cell_field_cut(g, &d.run.u, s.e0, s.nu, &mat, None, [0.0; 3], FieldKind::VonMises, Some(&cut_normals(g)));
                let mut cmax = (f64::MIN, 0usize);
                for (ci, &v) in cells.iter().enumerate() {
                    if d.run.score.get(ci).copied().unwrap_or(false) && v.is_finite() && (v as f64) > cmax.0 {
                        cmax = (v as f64, ci);
                    }
                }
                let (nx, ny) = (g.nx, g.ny);
                let cc = [
                    g.origin[0] + ((cmax.1 % nx) as f64 + 0.5) * g.h,
                    g.origin[1] + (((cmax.1 / nx) % ny) as f64 + 0.5) * g.h,
                    g.origin[2] + ((cmax.1 / (nx * ny)) as f64 + 0.5) * g.h,
                ];
                let inbox = mesh.tris.iter().filter(|t| (0..3).all(|k| centroid(t)[k] >= d.plan.lo[k] && centroid(t)[k] <= d.plan.hi[k])).count();
                let near = d.reading.tris.iter().any(|&t| dist(closest_on_tri(cc, &mesh.tris[t as usize]), cc) <= 1.5 * g.h);
                let a1_first = res.first.reading.peak.map_or(f64::NAN, |p| p.2);
                let a1 = d.reading.peak.map_or(f64::NAN, |p| p.2);
                let gap = d.reading.peak.map_or(f64::NAN, |p| dist(p.3, cc));
                let spot = format!("{si} ({:.1}, {:.1}, {:.1}) {variant}", click[0], click[1], click[2]);
                md.push_str(&format!(
                    "| {name} | {h} | {spot} | {:.4} | {a1_first:.2} → {a1:.2} | {:+.1} | {:.2} | {:+.1} | {} | {:.1} | {inbox} | {} | {} | {gap:.2} | {} |
",
                    d.plan.h,
                    pct(a1, rf),
                    cmax.0,
                    pct(cmax.0, rf),
                    if res.gate_fired { if res.nested.is_some() { "nested" } else { "fired, no nest" } } else { "no" },
                    d.reading.rho_cells,
                    d.reading.scored,
                    d.reading.tris.len(),
                    if near { "yes" } else { "**no**" }
                ));
                println!(
                    "  {name} h={h} spot {spot}: A1eq {a1:.2}, cells {:.2} (A1eq/cells {:.2}), gate {}, rho {:.1}, in-box {inbox}, scored {}, read {}, peak-to-cellmax {gap:.2} mm, near {near}",
                    cmax.0,
                    a1 / cmax.0,
                    res.gate_fired,
                    d.reading.rho_cells,
                    d.reading.scored,
                    d.reading.tris.len()
                );
              }
            }
        }
    }
}

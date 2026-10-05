// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 Stefan Hermann (CNC Kitchen) <stefan@cnckitchen.com>

//! The §28 deep probe end to end on the shipping entry point
//! (`deepprobe::deep_probe`): a grooved shaft where the gate must fire, and a
//! smooth bar where it must not. Accuracy against references is stressbench's
//! job (`docs/stressbench-results.md` §15); this pins the CONTRACT:
//!
//! * the gate reads the groove radius in box cells and fires below 10;
//! * the nested box lands inside the first box's artificial cuts, is driven
//!   (slip ≈ 0), and resolves the radius to ≥ 10 of its own cells;
//! * the headline sits on the groove root;
//! * on a smooth bar nothing nests and the reading is the plain box's.
//!
//! ```bash
//! cargo test --release -p filasim-core --test deepprobe -- --nocapture
//! ```

use filasim_core::attach::{assemble, BcKind, BcSpec};
use filasim_core::deepprobe::{self, deep_probe, DeepRequest, PeakKind, GATE_CELLS, NEST_CLEAR};
use filasim_core::submodel::RefineRequest;
use filasim_core::{pad_for_levels, SolveSettings, TriMesh, VoxelGrid};

const E0: f64 = 200_000.0;
const NU: f64 = 0.3;

/// Surface of revolution about +X from an `(x, r)` profile with a face id per
/// profile segment, closed by flat caps (faces `ncap0`, `ncap1`).
fn revolve(profile: &[(f64, f64)], seg_face: &[u32], caps: [u32; 2], nt: usize) -> (TriMesh, Vec<u32>) {
    use std::f64::consts::PI;
    let p = |x: f64, r: f64, i: usize| -> [f32; 3] {
        let th = 2.0 * PI * i as f64 / nt as f64;
        [x as f32, (r * th.cos()) as f32, (r * th.sin()) as f32]
    };
    let mut tris: Vec<[f32; 9]> = Vec::new();
    let mut face = Vec::new();
    for (s, w) in profile.windows(2).enumerate() {
        let ((x0, r0), (x1, r1)) = (w[0], w[1]);
        for i in 0..nt {
            let j = (i + 1) % nt;
            let (a, b, c, d) = (p(x0, r0, i), p(x0, r0, j), p(x1, r1, j), p(x1, r1, i));
            tris.push([a[0], a[1], a[2], b[0], b[1], b[2], c[0], c[1], c[2]]);
            tris.push([a[0], a[1], a[2], c[0], c[1], c[2], d[0], d[1], d[2]]);
            face.push(seg_face[s]);
            face.push(seg_face[s]);
        }
    }
    for (k, (x, r, flip)) in [(profile[0].0, profile[0].1, true), (profile[profile.len() - 1].0, profile[profile.len() - 1].1, false)].into_iter().enumerate() {
        let c = [x as f32, 0.0, 0.0];
        for i in 0..nt {
            let j = (i + 1) % nt;
            let (a, b) = (p(x, r, i), p(x, r, j));
            tris.push(if flip { [c[0], c[1], c[2], b[0], b[1], b[2], a[0], a[1], a[2]] } else { [c[0], c[1], c[2], a[0], a[1], a[2], b[0], b[1], b[2]] });
            face.push(caps[k]);
        }
    }
    (TriMesh::from_triangles(tris), face)
}

/// Ø6 × 20 shaft, a semicircular groove of radius `rg` centred on the
/// surface at x = 10 (`rg = 0` → a plain bar). Faces: 0 / 2 cylinders,
/// 1 groove, 3 / 4 caps.
fn grooved_shaft(rg: f64) -> (TriMesh, Vec<u32>) {
    use std::f64::consts::PI;
    const R: f64 = 3.0;
    const XG: f64 = 10.0;
    let mut prof = vec![(0.0, R)];
    let mut seg = Vec::new();
    if rg > 0.0 {
        prof.push((XG - rg, R));
        seg.push(0);
        let n = 64;
        for i in 1..=n {
            let a = PI + PI * i as f64 / n as f64;
            prof.push((XG + rg * a.cos(), R + rg * a.sin()));
            seg.push(1);
        }
        prof.push((20.0, R));
        seg.push(2);
    } else {
        // Plain bar, cut every 0.25 mm along x like the app's working mesh
        // (edges capped at diag/60): a triangle spanning the whole bar would
        // never lie inside a box.
        for i in 1..=80 {
            prof.push((0.25 * i as f64, R));
            seg.push(0);
        }
    }
    revolve(&prof, &seg, [3, 4], 240)
}

fn tris_of(face: &[u32], f: u32) -> Vec<u32> {
    (0..face.len() as u32).filter(|&t| face[t as usize] == f).collect()
}

fn settings() -> SolveSettings {
    SolveSettings { e0: E0, nu: NU, tol: 1e-8, max_iter: 4000, ..Default::default() }
}

struct Global {
    grid: VoxelGrid,
    u: Vec<f32>,
}

fn solve(mesh: &TriMesh, bcs: &[BcSpec], h: f64) -> Global {
    let g = VoxelGrid::voxelize(mesh, h);
    let s = settings();
    let (pg, levels) = pad_for_levels(&g, s.max_levels);
    let asm = assemble(mesh, &pg, bcs, None, &s).expect("assemble");
    let sol = filasim_core::solve_nodes(&pg, levels, &asm.problem, &s).expect("solve");
    Global { grid: pg, u: sol.u }
}

#[test]
fn gate_fires_on_a_tight_groove_and_the_nested_box_resolves_it() {
    let rg = 0.5;
    let (mesh, face) = grooved_shaft(rg);
    let bcs = vec![
        BcSpec { kind: BcKind::Fixed, tris: tris_of(&face, 3) },
        BcSpec { kind: BcKind::Force([2000.0, 0.0, 0.0]), tris: tris_of(&face, 4) },
    ];
    let gl = solve(&mesh, &bcs, 0.5);
    let s = settings();
    // Clicked on the groove root on +y, as a user would.
    let center = [10.0, 3.0 - rg, 0.0];
    let req = DeepRequest {
        refine: RefineRequest {
            mesh: &mesh,
            global: &gl.grid,
            u_global: &gl.u,
            eps_global: None,
            bcs: &bcs,
            settings: &s,
            accel: [0.0; 3],
            density: 7.85e-9,
            printed: None,
            center,
            half_cells: 8,
            refine: 4,
            cell_cap: 12_000_000,
        },
        face: &face,
        kind: PeakKind::VonMises,
        gate: Some(GATE_CELLS),
    };
    let t0 = std::time::Instant::now();
    let res = deep_probe(&req).expect("deep probe");
    let first = &res.first;
    let (_, _, v1, p1) = first.reading.peak.expect("first box reads nothing");
    println!(
        "first: h {:.4}, {} scored tris, peak {v1:.2} at ({:.3}, {:.3}, {:.3}), rho {:.2} cells",
        first.plan.h,
        first.reading.tris.len(),
        p1[0],
        p1[1],
        p1[2],
        first.reading.rho_cells
    );
    // The gate reads the groove radius: 0.5 mm / 0.125 mm = 4 box cells.
    assert!((first.reading.rho_cells - rg / first.plan.h).abs() < 0.6, "gate signal {} cells", first.reading.rho_cells);
    assert!(res.gate_fired, "the gate must fire at 4 cells per radius");
    let nested = res.nested.as_ref().unwrap_or_else(|| panic!("nested box did not run: {:?}", res.nest_error));
    let (_, _, v2, p2) = nested.reading.peak.expect("nested box reads nothing");
    println!(
        "nested: h {:.4}, {} cells, {} scored tris, peak {v2:.2} at ({:.3}, {:.3}, {:.3}), rho {:.2} cells, slip {:.2e}, face {:.1} %, {:.1} s total",
        nested.plan.h,
        nested.plan.cells,
        nested.reading.tris.len(),
        p2[0],
        p2[1],
        p2[2],
        nested.reading.rho_cells,
        nested.run.diag.driver_slip,
        100.0 * nested.run.diag.face_stress,
        t0.elapsed().as_secs_f64()
    );
    // Inside the first box's cuts, by NEST_CLEAR first-box cells.
    for d in 0..3 {
        if first.plan.open[2 * d] {
            assert!(nested.plan.lo[d] >= first.plan.lo[d] + NEST_CLEAR as f64 * first.plan.h - 1e-9, "axis {d} low");
        }
        if first.plan.open[2 * d + 1] {
            assert!(nested.plan.hi[d] <= first.plan.hi[d] - NEST_CLEAR as f64 * first.plan.h + 1e-9, "axis {d} high");
        }
    }
    assert!(nested.run.diag.driven_nodes > 100);
    assert!(nested.run.diag.driver_slip < 5e-3, "nested driver slip {}", nested.run.diag.driver_slip);
    assert!(nested.reading.rho_cells >= GATE_CELLS, "nested box still under-resolved: {}", nested.reading.rho_cells);
    assert!(res.resolved());
    // The headline sits on the groove root (r = 2.5 within a few facets).
    let r2 = (p2[1] * p2[1] + p2[2] * p2[2]).sqrt();
    assert!((r2 - (3.0 - rg)).abs() < 0.05 && (p2[0] - 10.0).abs() < 0.15, "nested peak off the root: x {} r {r2}", p2[0]);
    // A finer read of an under-resolved notch reads higher, not lower.
    assert!(v2 > 0.98 * v1, "nested {v2} vs first {v1}");
    // Every scored corner of the overlay is finite or masked; the drawn max is
    // the headline.
    let vals = deepprobe::corner_values(&nested.reading, PeakKind::VonMises);
    let drawn = vals.iter().copied().filter(|v| v.is_finite()).fold(f32::MIN, f32::max) as f64;
    assert!((drawn - v2).abs() <= 1e-4 * v2, "drawn max {drawn} vs headline {v2}");
}

#[test]
fn gate_stays_off_on_a_smooth_bar() {
    let (mesh, face) = grooved_shaft(0.0);
    let bcs = vec![
        BcSpec { kind: BcKind::Fixed, tris: tris_of(&face, 3) },
        BcSpec { kind: BcKind::Force([0.0, 100.0, 0.0]), tris: tris_of(&face, 4) },
    ];
    let gl = solve(&mesh, &bcs, 0.5);
    let s = settings();
    let req = DeepRequest {
        refine: RefineRequest {
            mesh: &mesh,
            global: &gl.grid,
            u_global: &gl.u,
            eps_global: None,
            bcs: &bcs,
            settings: &s,
            accel: [0.0; 3],
            density: 7.85e-9,
            printed: None,
            center: [6.0, -3.0, 0.0],
            half_cells: 8,
            refine: 4,
            cell_cap: 12_000_000,
        },
        face: &face,
        kind: PeakKind::S1,
        gate: Some(GATE_CELLS),
    };
    let res = deep_probe(&req).expect("deep probe");
    let r = &res.first.reading;
    println!("smooth bar: rho {:.1} cells (radius 3 mm = {:.0} box cells), peak {:?}", r.rho_cells, 3.0 / res.first.plan.h, r.peak.map(|p| p.2));
    assert!(!res.gate_fired && res.nested.is_none());
    assert!(r.rho_cells > GATE_CELLS);
    // Bending: σ₁ = M·c/I at the scored section, tension side −y.
    let (_, _, v, p) = r.peak.expect("no reading");
    let m = 100.0 * (20.0 - p[0]);
    let sig = m * 3.0 / (std::f64::consts::PI * 3f64.powi(4) / 4.0);
    println!("  peak {v:.3} at x {:.2} vs beam theory {sig:.3}", p[0]);
    assert!(p[1] < 0.0);
    assert!((v - sig).abs() < 0.06 * sig, "smooth-bar reading {v} vs beam {sig}");
}

/// The re-tessellation request: the groove (ρ 0.5) asks for facets of a
/// quarter box cell (it can trip the gate), the cylinders of a box cell, and
/// the flat caps nothing.
#[test]
fn retess_request_targets_curved_faces_only() {
    let (mesh, face) = grooved_shaft(0.5);
    let g = VoxelGrid::voxelize(&mesh, 0.5);
    let plan = filasim_core::submodel::plan(&g, [10.0, 2.5, 0.0], 8, 4).unwrap();
    let req = deepprobe::retess_request(&mesh, &face, &plan, GATE_CELLS, 15.0, 0.5);
    for o in &req {
        println!("face {}: rho {:.3} mm, h {:.4}, ndev {:.2} deg, maxEdge {:.3}", o.face, o.rho_mm, o.h_target, o.normal_dev_deg, o.max_edge);
    }
    let groove = req.iter().find(|o| o.face == 1).expect("groove not requested");
    assert!((groove.rho_mm - 0.5).abs() < 0.03);
    assert!((groove.h_target - plan.h / 4.0).abs() < 1e-12);
    assert!((groove.normal_dev_deg - (plan.h / 4.0 / 0.5).to_degrees().max(2.0)).abs() < 0.2);
    // The Ø6 cylinders: ρ 3, h_f = box cell → 2.4°, and today's 15° facets
    // (capped by maxEdge 0.5 → 9.5°) kink more than that.
    assert!(req.iter().any(|o| o.face == 0 || o.face == 2));
    assert!(req.iter().all(|o| o.face != 3 && o.face != 4), "flat caps must not be re-tessellated");
}

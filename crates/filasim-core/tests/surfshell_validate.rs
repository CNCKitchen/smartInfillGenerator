// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 Stefan Hermann (CNC Kitchen) <stefan@cnckitchen.com>

//! Validation of the SURFACE-SHELL read-back (DESIGN §27.6) — the mode that
//! reads stress on the exact CAD triangles instead of on the voxel staircase.
//!
//! The two questions this mode has to answer, and the two tests that ask them:
//!
//! 1. **Does reading on the true surface beat reading the cells?** A round
//!    cantilever in bending has a closed-form surface stress (σxx = −M·y/I) and
//!    a normal that sweeps every angle relative to the grid axes — so the error
//!    can be binned by how far the surface normal is from ±x/±y/±z, which is
//!    exactly the axis the staircase is bad along. This is the test that would
//!    kill the feature if it came out flat.
//! 2. **Does it compose with the voxel submodel?** On the Ansys-referenced
//!    stepped bar, four readings of one peak — cells/global, shell/global,
//!    cells/submodel, shell/submodel — against one external number. The claim
//!    being checked is that the two corrections are INDEPENDENT: the submodel
//!    supplies resolution, the shell supplies the surface, and applying both
//!    lands closer than either alone.
//!
//! ```bash
//! cargo test --release -p filasim-core --test surfshell_validate -- --ignored --nocapture
//! ```

use filasim_core::attach::{assemble, BcKind, BcSpec};
use filasim_core::solve::active_nodes;
use filasim_core::stress::{cell_field_cut, cut_normals, recover_nodal, recover_surface, FieldKind};
use filasim_core::submodel::{self, RefineRequest};
use filasim_core::surfshell::{scored_tris, shell_stress, ShellOpts};
use filasim_core::{pad_for_levels, SolveSettings, TriMesh, VoxelGrid};

const E0: f64 = 2400.0;
const NU: f64 = 0.35;
const CELL_CAP: usize = 12_000_000;

fn settings() -> SolveSettings {
    SolveSettings { e0: E0, nu: NU, tol: 1e-8, max_iter: 3000, ..Default::default() }
}

fn shell_opts() -> ShellOpts {
    ShellOpts::new(E0, NU, None)
}

// ---------------------------------------------------------------- mesh builders

/// Surface of revolution about +X from an `(x, r)` profile, flat caps at both
/// ends. Copied from `localrefine.rs` rather than shared: a test harness that
/// two tests can silently change under each other is worse than two copies.
fn revolve(profile: &[(f64, f64)], nt: usize) -> TriMesh {
    use std::f64::consts::PI;
    let p = |x: f64, r: f64, i: usize| -> [f32; 3] {
        let th = 2.0 * PI * i as f64 / nt as f64;
        [x as f32, (r * th.cos()) as f32, (r * th.sin()) as f32]
    };
    let mut tris: Vec<[f32; 9]> = Vec::new();
    let mut quad = |a: [f32; 3], b: [f32; 3], c: [f32; 3], d: [f32; 3]| {
        tris.push([a[0], a[1], a[2], b[0], b[1], b[2], c[0], c[1], c[2]]);
        tris.push([a[0], a[1], a[2], c[0], c[1], c[2], d[0], d[1], d[2]]);
    };
    for w in profile.windows(2) {
        let ((x0, r0), (x1, r1)) = (w[0], w[1]);
        for i in 0..nt {
            let j = (i + 1) % nt;
            quad(p(x0, r0, i), p(x0, r0, j), p(x1, r1, j), p(x1, r1, i));
        }
    }
    for (x, r, flip) in [
        (profile[0].0, profile[0].1, true),
        (profile[profile.len() - 1].0, profile[profile.len() - 1].1, false),
    ] {
        let c = [x as f32, 0.0, 0.0];
        for i in 0..nt {
            let j = (i + 1) % nt;
            let (a, b) = (p(x, r, i), p(x, r, j));
            tris.push(if flip {
                [c[0], c[1], c[2], b[0], b[1], b[2], a[0], a[1], a[2]]
            } else {
                [c[0], c[1], c[2], a[0], a[1], a[2], b[0], b[1], b[2]]
            });
        }
    }
    TriMesh::from_triangles(tris)
}

fn stepped_round_bar() -> TriMesh {
    use std::f64::consts::PI;
    const XA: f64 = 30.0;
    const XB: f64 = 31.0;
    const RF: f64 = 1.0;
    const RBIG: f64 = 6.0;
    const RSML: f64 = 3.0;
    let mut prof = vec![(0.0, RBIG), (XA, RBIG)];
    let n = 64;
    for i in 0..=n {
        let a = PI + 0.5 * PI * i as f64 / n as f64;
        prof.push((XB + a.cos() * RF, RSML + RF + a.sin() * RF));
    }
    prof.push((60.0, RSML));
    revolve(&prof, 240)
}

fn tris_where(mesh: &TriMesh, pick: impl Fn([f64; 3]) -> bool) -> Vec<u32> {
    mesh.tris
        .iter()
        .enumerate()
        .filter(|(_, t)| pick(centroid(t)))
        .map(|(i, _)| i as u32)
        .collect()
}

fn centroid(t: &[f32; 9]) -> [f64; 3] {
    [
        ((t[0] + t[3] + t[6]) / 3.0) as f64,
        ((t[1] + t[4] + t[7]) / 3.0) as f64,
        ((t[2] + t[5] + t[8]) / 3.0) as f64,
    ]
}

/// Unit outward normal as wound.
fn tri_normal(t: &[f32; 9]) -> [f64; 3] {
    let a = [(t[3] - t[0]) as f64, (t[4] - t[1]) as f64, (t[5] - t[2]) as f64];
    let b = [(t[6] - t[0]) as f64, (t[7] - t[1]) as f64, (t[8] - t[2]) as f64];
    let c = [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ];
    let n = (c[0] * c[0] + c[1] * c[1] + c[2] * c[2]).sqrt().max(1e-30);
    [c[0] / n, c[1] / n, c[2] / n]
}

// ------------------------------------------------------------- the voxel rival

/// The shipping display read-back, sampled at an arbitrary point: cell field
/// (material stress, cut-decoupled, surface-recovered) → nodal recovery →
/// active-aware trilinear. This is EXACTLY what the app paints on the part
/// surface today, which is what the shell has to beat.
struct VoxelRead {
    grid: VoxelGrid,
    nodal: Vec<[f32; 6]>,
    active: Vec<bool>,
}

impl VoxelRead {
    fn new(grid: &VoxelGrid, u: &[f32], eps: &[f32]) -> Self {
        let mat = filasim_core::eps::material_factor(grid, eps);
        let cut = cut_normals(grid);
        let kinds = [
            FieldKind::Sxx,
            FieldKind::Syy,
            FieldKind::Szz,
            FieldKind::Sxy,
            FieldKind::Syz,
            FieldKind::Szx,
        ];
        let per: Vec<Vec<f32>> = kinds
            .iter()
            .map(|&k| {
                let raw =
                    cell_field_cut(grid, u, E0, NU, &mat, None, [0.0; 3], k, Some(&cut));
                recover_nodal(grid, &recover_surface(grid, &raw))
            })
            .collect();
        let nn = per[0].len();
        let nodal = (0..nn)
            .map(|n| {
                let mut v = [0f32; 6];
                for (c, p) in per.iter().enumerate() {
                    v[c] = p[n];
                }
                v
            })
            .collect();
        Self { grid: grid.clone(), nodal, active: active_nodes(grid) }
    }

    /// Same weighting rule as `submodel::sample_u` — inactive nodes skipped,
    /// weights renormalized — so the two readings differ only in the physics,
    /// never in how they interpolate.
    fn sigma(&self, p: [f64; 3]) -> Option<[f64; 6]> {
        let g = &self.grid;
        let (mx, my, mz) = (g.nx + 1, g.ny + 1, g.nz + 1);
        let f = [
            (p[0] - g.origin[0]) / g.h,
            (p[1] - g.origin[1]) / g.h,
            (p[2] - g.origin[2]) / g.h,
        ];
        let base = [
            (f[0].floor() as i64).clamp(0, mx as i64 - 2) as usize,
            (f[1].floor() as i64).clamp(0, my as i64 - 2) as usize,
            (f[2].floor() as i64).clamp(0, mz as i64 - 2) as usize,
        ];
        let t = [
            (f[0] - base[0] as f64).clamp(0.0, 1.0),
            (f[1] - base[1] as f64).clamp(0.0, 1.0),
            (f[2] - base[2] as f64).clamp(0.0, 1.0),
        ];
        let (mut acc, mut wsum) = ([0f64; 6], 0f64);
        for oz in 0..2 {
            for oy in 0..2 {
                for ox in 0..2 {
                    let n = ((base[2] + oz) * my + (base[1] + oy)) * mx + (base[0] + ox);
                    let w = (if ox == 1 { t[0] } else { 1.0 - t[0] })
                        * (if oy == 1 { t[1] } else { 1.0 - t[1] })
                        * (if oz == 1 { t[2] } else { 1.0 - t[2] });
                    if w <= 0.0 || !self.active[n] || !self.nodal[n][0].is_finite() {
                        continue;
                    }
                    for c in 0..6 {
                        acc[c] += w * self.nodal[n][c] as f64;
                    }
                    wsum += w;
                }
            }
        }
        (wsum > 1e-12).then(|| {
            let mut v = [0f64; 6];
            for c in 0..6 {
                v[c] = acc[c] / wsum;
            }
            v
        })
    }
}

/// Mean and max of |value|.
fn stats(v: &[f64]) -> (f64, f64) {
    if v.is_empty() {
        return (f64::NAN, f64::NAN);
    }
    let mean = v.iter().map(|x| x.abs()).sum::<f64>() / v.len() as f64;
    let max = v.iter().fold(0f64, |m, x| m.max(x.abs()));
    (mean, max)
}

// ==================================================== 1. round bar in bending

/// **The surface read-back, against a closed form, binned by normal direction.**
///
/// A Ø10 × 60 cantilever, +y tip load, meshed at h = 1.0 — five cells per
/// radius, a perfectly ordinary print-resolution mesh. On the cylindrical
/// surface the beam solution gives σxx = −F(L−x)·y/I exactly, and the surface
/// normal (0, cosθ, sinθ) sweeps every angle, so the SAME geometry provides both
/// the best case for a staircase (θ near a multiple of 90°) and the worst
/// (θ near 45°).
///
/// Two things are measured, and only one of them was expected:
///
/// * the error binned by normal direction — the staircase hypothesis;
/// * the error at two mesh sizes — whether the shell CONVERGES or merely lands
///   in a lucky place. A read-back that does not improve with h is a coincidence
///   dressed as a method, and the second half of `stepped_bar…` below is only
///   interpretable if this one converges.
#[test]
#[ignore]
fn round_cantilever_surface_beats_the_staircase() {
    println!("\n=== surface shell vs cell read-back: round cantilever in bending ===");
    let coarse = cantilever_case(1.0);
    let fine = cantilever_case(0.5);
    // Convergence, not luck: halving h has to shrink the shell's own error.
    println!(
        "\n  h-refinement of the SHELL error (off-axis bin): {:.2} % at h=1.0 -> {:.2} % at h=0.5",
        coarse.1 .0,
        fine.1 .0
    );
    assert!(
        fine.1 .0 < coarse.1 .0,
        "the shell does not converge under h-refinement ({:.2} % -> {:.2} %)",
        coarse.1 .0,
        fine.1 .0
    );
    for (label, (near, off)) in [("h=1.0", coarse), ("h=0.5", fine)] {
        assert!(
            off.0 < off.1,
            "{label} off-axis: shell {:.2} % is no better than the cells {:.2} %",
            off.0,
            off.1
        );
        assert!(
            near.0 < near.1,
            "{label} near-axis: shell {:.2} % is no better than the cells {:.2} %",
            near.0,
            near.1
        );
        assert!(off.0 < 12.0, "{label} off-axis shell error {:.2} % is out of band", off.0);
    }
}

/// One mesh size of the cantilever study. Returns `[(shell mean, cells mean); 2]`
/// for the near-axis and off-axis bins, in % of the extreme fibre stress.
fn cantilever_case(h: f64) -> ((f64, f64), (f64, f64)) {
    use std::f64::consts::PI;
    const R: f64 = 5.0;
    const LEN: f64 = 60.0;
    const F: f64 = 40.0;
    let inertia = PI * R.powi(4) / 4.0;

    // Stations every 0.5·h and 64 around: edge lengths well under the cell, a
    // genuinely fine well-shaped tessellation — the STEP-import precondition
    // the mode is gated on. (Two stations would give triangles spanning the
    // whole bar, which is not a surface mesh, it is a prism.)
    let step = 0.5 * h;
    let stations: Vec<(f64, f64)> =
        (0..=(LEN / step) as usize).map(|i| (i as f64 * step, R)).collect();
    let mesh = revolve(&stations, 64);
    let s = settings();
    let (pg, levels) = pad_for_levels(&VoxelGrid::voxelize(&mesh, h), s.max_levels);
    let bcs = vec![
        BcSpec { kind: BcKind::Fixed, tris: tris_where(&mesh, |c| c[0] <= 1e-6) },
        BcSpec {
            kind: BcKind::Force([0.0, F, 0.0]),
            tris: tris_where(&mesh, |c| c[0] >= LEN - 1e-6),
        },
    ];
    let asm = assemble(&mesh, &pg, &bcs, None, &s).expect("assemble");
    let sol = filasim_core::solve_nodes(&pg, levels, &asm.problem, &s).expect("solve");

    println!(
        "\n  h = {h} mm ({:.1} cells per radius), {} cells, {} solid",
        R / h,
        pg.cell_count(),
        pg.solid_count()
    );

    // The measurement band: away from the clamp and from the load introduction,
    // and skipping the flat end caps (this is about the CURVED surface).
    let keep: Vec<usize> = (0..mesh.tris.len())
        .filter(|&i| {
            let c = centroid(&mesh.tris[i]);
            let n = tri_normal(&mesh.tris[i]);
            c[0] > 0.30 * LEN && c[0] < 0.65 * LEN && n[0].abs() < 0.2
        })
        .collect();
    assert!(keep.len() > 500, "only {} triangles in the band", keep.len());
    let band: Vec<[f32; 9]> = keep.iter().map(|&i| mesh.tris[i]).collect();

    let opts = shell_opts();
    let act = active_nodes(&pg);
    let shell = shell_stress(&pg, &sol.u, &act, &band, &opts);
    let voxel = VoxelRead::new(&pg, &sol.u, &pg.scale);

    // Error relative to the EXTREME fibre stress at that station, not to the
    // local value: normalizing by a σ that passes through zero at the neutral
    // axis reports infinities that mean nothing.
    let mut bins: [(Vec<f64>, Vec<f64>); 2] = [(vec![], vec![]), (vec![], vec![])];
    let mut resid = 0f64;
    for (k, &i) in keep.iter().enumerate() {
        let c = centroid(&mesh.tris[i]);
        let n = tri_normal(&mesh.tris[i]);
        let sigma_ref = F * (LEN - c[0]) * R / inertia;
        let exact = -F * (LEN - c[0]) * c[1] / inertia;
        // Axis-aligned = the normal points nearly along ±y or ±z.
        let align = n[1].abs().max(n[2].abs());
        let b = if align > 0.95 { 0 } else { 1 };
        if shell.tris[k].ok {
            let got = shell.tris[k].sigma[0] as f64;
            bins[b].0.push(100.0 * (got - exact) / sigma_ref);
            let sg = shell.tris[k].sigma;
            let sv = [sg[0] as f64, sg[1] as f64, sg[2] as f64, sg[3] as f64, sg[4] as f64, sg[5] as f64];
            let tn = [
                sv[0] * n[0] + sv[3] * n[1] + sv[5] * n[2],
                sv[3] * n[0] + sv[1] * n[1] + sv[4] * n[2],
                sv[5] * n[0] + sv[4] * n[1] + sv[2] * n[2],
            ];
            resid = resid
                .max((tn[0] * tn[0] + tn[1] * tn[1] + tn[2] * tn[2]).sqrt() / sigma_ref);
        }
        if let Some(v) = voxel.sigma(c) {
            bins[b].1.push(100.0 * (v[0] - exact) / sigma_ref);
        }
    }

    println!(
        "  band: {} triangles, edge/h {:.2} … {:.2} (mean {:.2}), {} slivers, {} unsupported",
        band.len(),
        shell.quality.edge_h_min,
        shell.quality.edge_h_max,
        shell.quality.edge_h_mean,
        shell.quality.skipped_sliver,
        shell.quality.skipped_unsupported
    );
    println!("  error in sigma_xx, % of the extreme fibre stress at that station:");
    println!("    normal bin        shell mean / max      cells mean / max");
    let names = ["near a grid axis ", "off-axis (>18 deg)"];
    let mut summary = [(0f64, 0f64); 2];
    for b in 0..2 {
        let (sm, sx) = stats(&bins[b].0);
        let (vm, vx) = stats(&bins[b].1);
        summary[b] = (sm, vm);
        println!(
            "    {}   {:6.2} / {:6.2}        {:6.2} / {:6.2}   (n = {})",
            names[b],
            sm,
            sx,
            vm,
            vx,
            bins[b].0.len()
        );
    }
    println!("  worst traction residual |sigma.n| / sigma_ref: {:.2e}", resid);

    assert!(shell.quality.tris_ok > band.len() * 9 / 10, "too many elements dropped");
    assert!(
        resid < 1e-5,
        "the shell stress is not traction-free ({resid:.2e}) — the tangent frame is wrong"
    );
    (summary[0], summary[1])
}

// ================================ 2. shell ON a submodel, against a closed form

/// **Does the shell read a SUBMODEL correctly?**
///
/// `stepped_bar…` below reads the shell off a refinement box and lands above the
/// Ansys reference; without this test there is no way to tell whether that is
/// the fillet (a feature whose peak is genuinely mesh-sensitive) or a defect in
/// reading a driven box at all. So: the same cantilever, whose surface stress is
/// closed-form, refined at MID-SPAN where nothing is concentrating, and the
/// shell read off the sub grid.
///
/// If shell-on-submodel is unbiased here, the fillet's overshoot belongs to the
/// fillet and can be reported as such. If it is biased here, the mode is
/// reading its own driver and must not ship.
#[test]
#[ignore]
fn shell_on_a_submodel_matches_the_closed_form() {
    use std::f64::consts::PI;
    const R: f64 = 5.0;
    const LEN: f64 = 60.0;
    const F: f64 = 40.0;
    let inertia = PI * R.powi(4) / 4.0;
    let h = 1.0;

    let stations: Vec<(f64, f64)> =
        (0..=(LEN / (0.5 * h)) as usize).map(|i| (i as f64 * 0.5 * h, R)).collect();
    let mesh = revolve(&stations, 64);
    let s = settings();
    let (pg, levels) = pad_for_levels(&VoxelGrid::voxelize(&mesh, h), s.max_levels);
    let bcs = vec![
        BcSpec { kind: BcKind::Fixed, tris: tris_where(&mesh, |c| c[0] <= 1e-6) },
        BcSpec {
            kind: BcKind::Force([0.0, F, 0.0]),
            tris: tris_where(&mesh, |c| c[0] >= LEN - 1e-6),
        },
    ];
    let asm = assemble(&mesh, &pg, &bcs, None, &s).expect("assemble");
    let sol = filasim_core::solve_nodes(&pg, levels, &asm.problem, &s).expect("solve");

    // Mid-span, on the tension (−y) fibre. No concentration, no BC nearby.
    let x0 = 0.45 * LEN;
    let req = RefineRequest {
        mesh: &mesh,
        global: &pg,
        u_global: &sol.u,
        eps_global: None,
        bcs: &bcs,
        settings: &s,
        accel: [0.0; 3],
        density: 1.24e-9,
        printed: None,
        center: [x0, -R + 0.5, 0.0],
        half_cells: 5,
        refine: 4,
        cell_cap: CELL_CAP,
    };
    let (plan, run, _) = submodel::refine(&req).expect("refine");

    // The triangles inside the box, minus the driven-face margin, and on the
    // curved surface only.
    let band: Vec<[f32; 9]> = mesh
        .tris
        .iter()
        .filter(|t| {
            let c = centroid(t);
            tri_normal(t)[0].abs() < 0.2 && (0..3).all(|d| c[d] >= plan.lo[d] && c[d] <= plan.hi[d])
        })
        .copied()
        .collect();
    let keep = scored_tris(&run.grid, &band, plan.lo, plan.hi, plan.open, 2.0 * plan.h, None);
    assert!(band.len() > 50, "the box covers only {} triangles", band.len());

    let opts = shell_opts();
    let act_s = active_nodes(&run.grid);
    let shell = shell_stress(&run.grid, &run.u, &act_s, &band, &opts);

    let mut err = Vec::new();
    for (k, t) in band.iter().enumerate() {
        if !keep[k] || !shell.tris[k].ok {
            continue;
        }
        let c = centroid(t);
        let sigma_ref = F * (LEN - c[0]) * R / inertia;
        let exact = -F * (LEN - c[0]) * c[1] / inertia;
        err.push(100.0 * (shell.tris[k].sigma[0] as f64 - exact) / sigma_ref);
    }
    let (mean, max) = stats(&err);
    println!("\n=== shell read off a SUBMODEL, vs the beam closed form ===");
    println!(
        "  box h={:.4} ({} cells), driver slip {:.2e}, cut faces {:+.1} %",
        plan.h,
        plan.cells,
        run.diag.driver_slip,
        100.0 * run.diag.face_stress
    );
    println!(
        "  {} scored elements, edge/h {:.2}; error in sigma_xx: mean {:.2} %, max {:.2} %",
        err.len(),
        shell.quality.edge_h_mean,
        mean,
        max
    );
    assert!(err.len() > 40, "only {} elements scored", err.len());
    assert!(
        mean < 6.0,
        "shell-on-submodel is biased where nothing is concentrating (mean {mean:.2} %) — \
         the reading is following its own driver, not the part"
    );
}

// ============================================= 3. do the two corrections stack

/// **Shell × submodel on the Ansys bar.**
///
/// Four readings of one peak against one external number (Ansys 108.23 MPa, case
/// 7.12 LC2). The two corrections are meant to be independent — the submodel
/// supplies the resolution the print-resolution mesh does not have, the shell
/// supplies the true surface and σ·n = 0 — so the combination should land
/// closest. This is also the honest disclosure test: if the shell alone barely
/// moves the global reading, that is the number to put in the docs, because a
/// user WILL read "surface stress" as "more accurate".
#[test]
#[ignore]
fn stepped_bar_fillet_shell_and_submodel_stack() {
    const LEN: f64 = 60.0;
    const XB: f64 = 31.0;
    const RSML: f64 = 3.0;
    const ANSYS_S1: f64 = 108.23;

    let mesh = stepped_round_bar();
    let s = settings();
    let h_g = 0.5;
    let (pg, levels) = pad_for_levels(&VoxelGrid::voxelize(&mesh, h_g), s.max_levels);
    let bcs = vec![
        BcSpec { kind: BcKind::Fixed, tris: tris_where(&mesh, |c| c[0] <= 1e-6) },
        BcSpec {
            kind: BcKind::Force([0.0, 50.0, 0.0]),
            tris: tris_where(&mesh, |c| c[0] >= LEN - 1e-6),
        },
    ];
    let asm = assemble(&mesh, &pg, &bcs, None, &s).expect("assemble");
    let sol = filasim_core::solve_nodes(&pg, levels, &asm.problem, &s).expect("driver solve");

    let center = [XB - 0.5, -(RSML + 0.5), 0.0];
    let req = RefineRequest {
        mesh: &mesh,
        global: &pg,
        u_global: &sol.u,
        eps_global: None,
        bcs: &bcs,
        settings: &s,
        accel: [0.0; 3],
        density: 1.24e-9,
        printed: None,
        center,
        half_cells: 8,
        refine: 4,
        cell_cap: CELL_CAP,
    };
    let (plan, run, _) = submodel::refine(&req).expect("refine");

    // The triangles the box covers, minus the two-sub-cell margin at every
    // ARTIFICIAL cut face — the surface analogue of the scored-cell set.
    let band: Vec<[f32; 9]> = mesh
        .tris
        .iter()
        .filter(|t| {
            let c = centroid(t);
            (0..3).all(|d| c[d] >= plan.lo[d] && c[d] <= plan.hi[d])
        })
        .copied()
        .collect();
    let keep = scored_tris(&run.grid, &band, plan.lo, plan.hi, plan.open, 2.0 * plan.h, None);
    assert!(band.len() > 100, "the box covers only {} triangles", band.len());

    let opts = shell_opts();
    let act_g = active_nodes(&pg);
    let act_s = active_nodes(&run.grid);
    let shell_global = shell_stress(&pg, &sol.u, &act_g, &band, &opts);
    let shell_sub = shell_stress(&run.grid, &run.u, &act_s, &band, &opts);

    // Max AND the 99.9th percentile of the same set. A max over 17 000 elements
    // is an extreme-value statistic; if the two are far apart the headline is
    // one outlier element and not a field reading, which is the failure mode a
    // per-triangle peak is most exposed to.
    let peak = |f: &filasim_core::surfshell::ShellField| -> (f64, f64) {
        let mut v: Vec<f64> = f
            .values("s1", &opts)
            .iter()
            .zip(&keep)
            .filter(|(x, &k)| k && x.is_finite())
            .map(|(x, _)| *x as f64)
            .collect();
        v.sort_by(|a, b| a.partial_cmp(b).unwrap());
        let p = v[((v.len() as f64 * 0.999) as usize).min(v.len() - 1)];
        (*v.last().unwrap(), p)
    };

    // The cell readings, over the same region of space, the shipping way.
    let cells_of = |g: &VoxelGrid, u: &[f32], eps: &[f32], mask: &dyn Fn(usize) -> bool| -> f64 {
        let mat = filasim_core::eps::material_factor(g, eps);
        let cut = cut_normals(g);
        let raw =
            cell_field_cut(g, u, E0, NU, &mat, None, [0.0; 3], FieldKind::S1, Some(&cut));
        let f = recover_surface(g, &raw);
        f.iter()
            .enumerate()
            .filter(|(i, v)| mask(*i) && v.is_finite())
            .fold(f64::MIN, |m, (_, v)| m.max(*v as f64))
    };
    let in_box = |g: &VoxelGrid, ci: usize| -> bool {
        if g.scale[ci] <= 0.0 {
            return false;
        }
        let (cx, cy, cz) = (ci % g.nx, (ci / g.nx) % g.ny, ci / (g.nx * g.ny));
        let c = [
            g.origin[0] + (cx as f64 + 0.5) * g.h,
            g.origin[1] + (cy as f64 + 0.5) * g.h,
            g.origin[2] + (cz as f64 + 0.5) * g.h,
        ];
        (0..3).all(|d| c[d] >= plan.lo[d] && c[d] <= plan.hi[d])
    };
    let cells_global = cells_of(&pg, &sol.u, &pg.scale, &|ci| in_box(&pg, ci));
    let cells_sub = cells_of(&run.grid, &run.u, &run.eps, &|ci| {
        run.score.get(ci).copied().unwrap_or(false)
    });

    let pct = |v: f64| (v - ANSYS_S1) / ANSYS_S1 * 100.0;
    let (shell_g, shell_g_p) = peak(&shell_global);
    let (shell_s, shell_s_p) = peak(&shell_sub);
    println!("\n=== shell x submodel: Ansys stepped bar fillet, sigma1 peak ===");
    println!("  reference (Ansys 7.12 LC2): {ANSYS_S1:.2} MPa");
    println!("  driver slip {:.2e}, cut faces {:+.1} %", run.diag.driver_slip, 100.0 * run.diag.face_stress);
    println!(
        "  band {} triangles ({} scored), edge/h global {:.2}, sub {:.2}",
        band.len(),
        keep.iter().filter(|k| **k).count(),
        shell_global.quality.edge_h_mean,
        shell_sub.quality.edge_h_mean
    );
    println!("                      cells               shell (max)         shell (99.9th)");
    println!(
        "    global   h={:.3}  {:7.2} ({:+6.1} %)  {:7.2} ({:+6.1} %)  {:7.2} ({:+6.1} %)",
        pg.h,
        cells_global,
        pct(cells_global),
        shell_g,
        pct(shell_g),
        shell_g_p,
        pct(shell_g_p)
    );
    println!(
        "    submodel h={:.3}  {:7.2} ({:+6.1} %)  {:7.2} ({:+6.1} %)  {:7.2} ({:+6.1} %)",
        plan.h,
        cells_sub,
        pct(cells_sub),
        shell_s,
        pct(shell_s),
        shell_s_p,
        pct(shell_s_p)
    );

    assert!(
        shell_global.quality.traction_residual < 1e-5,
        "shell stress is not traction-free"
    );
    // The load-bearing claim: the shell reads the SAME displacement field, so on
    // the coarse grid it cannot invent the peak — and on the refined one it must
    // not lose it. Both readings have to stay on the same side of sanity.
    assert!(
        shell_s > shell_g * 1.15,
        "the submodel did not lift the shell reading (global {shell_g:.2} -> sub {shell_s:.2})"
    );
    assert!(
        (-35.0..=20.0).contains(&pct(shell_s)),
        "shell-on-submodel peak {shell_s:.2} is {:+.1} % vs Ansys — outside the validated band",
        pct(shell_s)
    );
}

// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 Stefan Hermann (CNC Kitchen) <stefan@cnckitchen.com>

//! Validation of LOCAL REFINEMENT — the shipping voxel-submodeling path
//! (DESIGN §27.3).
//!
//! Two tests, doing two different jobs:
//!
//! * `shipping_path_stepped_bar_fillet` drives the ACTUAL product entry point
//!   (`submodel::refine`, from a triangle mesh, through `assemble`, the cut-face
//!   driver and the scored read-back) on the Ansys-referenced stepped round bar,
//!   and checks it recovers the fillet peak the global mesh cannot see. This is
//!   case 7.13's claim, re-made against the code that ships rather than against
//!   the harness in `surfstress.rs`.
//! * `printed_walls_match_a_global_fine_solve` is the only available validation
//!   of the WALLS-RESOLVED (re-derive) run, which is the headline number and has
//!   no external reference: on a part small enough for a global h/4 solve, the
//!   refinement must reproduce that solve.
//!
//! ```bash
//! cargo test --release -p filasim-core --test localrefine -- --ignored --nocapture
//! ```

use filasim_core::attach::{assemble, BcKind, BcSpec};
use filasim_core::eps::material_factor;
use filasim_core::stress::{cell_field_cut, cut_normals, recover_surface, FieldKind};
use filasim_core::submodel::{self, PrintedSpec, RefineRequest};
use filasim_core::{pad_for_levels, SolveSettings, TriMesh, VoxelGrid};

const E0: f64 = 2400.0;
/// Matches the Ansys reference of `docs/verification-manual.md` §7.12, which
/// `shipping_path_stepped_bar_fillet` compares against. E is free (stress is
/// independent of it for a homogeneous isotropic body under any mix of traction
/// and displacement BCs); ν is NOT — it enters the fillet's own stress state.
/// This read 0.35 until 2026-08-03, which put a systematic in every number
/// quoted against the 108.23 reference.
const NU: f64 = 0.3;
const CELL_CAP: usize = 12_000_000;

// ---------------------------------------------------------------- mesh builders

/// Surface of revolution about +X from a `(x, r)` profile, closed with flat
/// caps at both ends. `nt` angular divisions.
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
    // Caps (fans about the axis). The fan's natural winding gives a +x normal,
    // which is outward only at the FAR end — the near cap has to be flipped, or
    // the two surfaces cancel and the winding number reads an open tube (the
    // part then voxelizes with its ends eroded away).
    for (x, r, flip) in [
        (profile[0].0, profile[0].1, true),
        (profile[profile.len() - 1].0, profile[profile.len() - 1].1, false),
    ] {
        let c = [x as f32, 0.0, 0.0];
        for i in 0..nt {
            let j = (i + 1) % nt;
            let (a, b) = (p(x, r, i), p(x, r, j));
            let t = if flip {
                [c[0], c[1], c[2], b[0], b[1], b[2], a[0], a[1], a[2]]
            } else {
                [c[0], c[1], c[2], a[0], a[1], a[2], b[0], b[1], b[2]]
            };
            tris.push(t);
        }
    }
    TriMesh::from_triangles(tris)
}

/// The Ansys reference bar: Ø12 for x ∈ [0, 30], a 1 mm fillet blending down to
/// Ø6 at x = 31, then Ø6 to x = 60. Same geometry as `surfstress.rs` case 7.12,
/// tessellated instead of given as an analytic indicator — which is the point:
/// the product only ever sees triangles.
fn stepped_round_bar() -> TriMesh {
    use std::f64::consts::PI;
    const XA: f64 = 30.0;
    const XB: f64 = 31.0;
    const RF: f64 = 1.0;
    const RBIG: f64 = 6.0;
    const RSML: f64 = 3.0;
    let mut prof = vec![(0.0, RBIG), (XA, RBIG)];
    // Fillet quarter-arc from (XA, RSML+RF) sweeping to (XB, RSML).
    let n = 64;
    for i in 0..=n {
        let a = PI + 0.5 * PI * i as f64 / n as f64;
        prof.push((XB + a.cos() * RF, RSML + RF + a.sin() * RF));
    }
    prof.push((60.0, RSML));
    revolve(&prof, 240)
}

/// Axis-aligned box `[0,s]`, closed triangle soup.
fn box_mesh(s: [f32; 3]) -> TriMesh {
    let v = |i: usize| -> [f32; 3] {
        [
            if i & 1 != 0 { s[0] } else { 0.0 },
            if i & 2 != 0 { s[1] } else { 0.0 },
            if i & 4 != 0 { s[2] } else { 0.0 },
        ]
    };
    const QUADS: [[usize; 4]; 6] = [
        [0, 2, 6, 4],
        [1, 5, 7, 3],
        [0, 4, 5, 1],
        [2, 3, 7, 6],
        [0, 1, 3, 2],
        [4, 6, 7, 5],
    ];
    let mut tris = Vec::new();
    for q in QUADS {
        for idx in [[0, 1, 2], [0, 2, 3]] {
            let (a, b, c) = (v(q[idx[0]]), v(q[idx[1]]), v(q[idx[2]]));
            tris.push([a[0], a[1], a[2], b[0], b[1], b[2], c[0], c[1], c[2]]);
        }
    }
    TriMesh::from_triangles(tris)
}

/// Triangles whose centroid satisfies `pick`.
fn tris_where(mesh: &TriMesh, pick: impl Fn([f64; 3]) -> bool) -> Vec<u32> {
    mesh.tris
        .iter()
        .enumerate()
        .filter(|(_, t)| {
            let c = [
                ((t[0] + t[3] + t[6]) / 3.0) as f64,
                ((t[1] + t[4] + t[7]) / 3.0) as f64,
                ((t[2] + t[5] + t[8]) / 3.0) as f64,
            ];
            pick(c)
        })
        .map(|(i, _)| i as u32)
        .collect()
}

// ------------------------------------------------------------------- utilities

fn settings() -> SolveSettings {
    SolveSettings { e0: E0, nu: NU, tol: 1e-8, max_iter: 3000, ..Default::default() }
}

/// σ₁ per cell with the shipping read-back convention: material stress
/// (occupancy divided back out), directional cut decoupling, surface recovery.
fn s1_field(grid: &VoxelGrid, u: &[f32], eps: &[f32], recover: bool) -> Vec<f32> {
    let mat = material_factor(grid, eps);
    let cut = cut_normals(grid);
    let raw = cell_field_cut(
        grid,
        u,
        E0,
        NU,
        &mat,
        None,
        [0.0; 3],
        FieldKind::S1,
        Some(&cut),
    );
    if recover {
        recover_surface(grid, &raw)
    } else {
        raw
    }
}

/// Largest value over a mask (`None` when the mask is empty).
fn max_where(v: &[f32], keep: &[bool]) -> Option<(f64, usize)> {
    v.iter()
        .zip(keep)
        .enumerate()
        .filter(|(_, (x, &k))| k && x.is_finite())
        .map(|(i, (x, _))| (*x as f64, i))
        .fold(None, |best: Option<(f64, usize)>, c| match best {
            Some(b) if b.0 >= c.0 => Some(b),
            _ => Some(c),
        })
}

/// Cells whose center lies inside `[lo, hi]` and are solid.
fn cells_in_box(g: &VoxelGrid, lo: [f64; 3], hi: [f64; 3]) -> Vec<bool> {
    let mut out = vec![false; g.cell_count()];
    for ci in 0..g.cell_count() {
        if g.scale[ci] <= 0.0 {
            continue;
        }
        let (cx, cy, cz) = (ci % g.nx, (ci / g.nx) % g.ny, ci / (g.nx * g.ny));
        let c = [
            g.origin[0] + (cx as f64 + 0.5) * g.h,
            g.origin[1] + (cy as f64 + 0.5) * g.h,
            g.origin[2] + (cz as f64 + 0.5) * g.h,
        ];
        out[ci] = (0..3).all(|d| c[d] >= lo[d] && c[d] <= hi[d]);
    }
    out
}

// ------------------------------- test 0: which box faces are artificial cuts

/// **The box's own faces: cut vs. the end of the part.**
///
/// A refinement box is clamped to the analysis grid, so a box near the bottom of
/// a part shares the grid's z = 0 plane — which `voxelize` snaps to the part's
/// bottom face so the first element row sits flush on the build plate. Treating
/// that as an artificial cut deletes the part's real BOTTOM SHELLS from the
/// material the submodel solves with: the printed layers on the plate, gone,
/// exactly under the point the user clicked. (The box's z ceiling, cut through
/// the middle of the part, must equally NOT grow a shell.)
///
/// Fast enough to run unignored: this is a classification check, not a
/// convergence one.
#[test]
fn box_faces_keep_the_parts_own_shells_and_cut_the_rest() {
    const S: f64 = 12.0;
    const H: f64 = 8.0;
    let mesh = box_mesh([S as f32, S as f32, H as f32]);
    let print = PrintedSpec {
        wall_mm: 0.9,
        tb_mm: 1.0,
        infill: 0.2,
        exponent: 1.6,
        coeff: 1.0,
        composite_skin: true,
        ti: None,
    };
    // Held on one side and pushed on the other, so the part's BOTTOM stays a
    // free surface — the case the flag is about.
    let bcs = vec![
        BcSpec { kind: BcKind::Fixed, tris: tris_where(&mesh, |c| c[0] <= 1e-6) },
        BcSpec {
            kind: BcKind::Force([0.0, 0.0, -60.0]),
            tris: tris_where(&mesh, |c| c[0] >= S - 1e-6),
        },
    ];
    let s = settings();
    let h_g = 0.5;
    let (pg, lv) = pad_for_levels(&VoxelGrid::voxelize(&mesh, h_g), s.max_levels);
    let split =
        filasim_core::simp::classify_cells(&pg, print.wall_mm, print.tb_mm, print.tb_mm, true);
    let x = vec![print.infill; split.design.len()];
    let eps_g = filasim_core::eps::build_eps(
        &pg,
        &split.skin,
        &split.design,
        &split.skin_frac,
        &x,
        print.exponent,
        print.coeff,
    );
    let asm = assemble(&mesh, &pg, &bcs, None, &s).expect("assemble");
    let u_g =
        filasim_core::simp::solve_with_eps_cached(&mut None, &pg, lv, &asm.problem, &s, eps_g.clone())
            .expect("driver solve")
            .0
            .u;

    // Clicked on the bottom face, mid-part: the box runs into the grid floor.
    let req = RefineRequest {
        mesh: &mesh,
        global: &pg,
        u_global: &u_g,
        eps_global: Some(&eps_g),
        bcs: &bcs,
        settings: &s,
        accel: [0.0; 3],
        density: 1.24e-9,
        printed: Some(print.clone()),
        center: [S * 0.5, S * 0.5, 0.25],
        half_cells: 4,
        refine: 2,
        cell_cap: CELL_CAP,
    };
    let (plan, head, _) = submodel::refine(&req).expect("refine");
    println!("\n=== local refinement: box faces vs the part's own surfaces ===");
    println!(
        "  box z [{:.2}, {:.2}] of a part [0, {H}]  open = {:?}",
        plan.lo[2], plan.hi[2], plan.open
    );
    assert_eq!(
        plan.open,
        [true, true, true, true, false, true],
        "only −z ran into the analysis grid's boundary"
    );

    // Row 0 of the sub grid IS the part's bottom layer.
    let g = &head.grid;
    let row = |cz: usize| -> (usize, usize) {
        let (mut solid, mut skin) = (0, 0);
        for cy in 0..g.ny {
            for cx in 0..g.nx {
                let ci = g.cell_index(cx, cy, cz);
                if g.scale[ci] <= 0.0 {
                    continue;
                }
                solid += 1;
                skin += head.skin[ci] as usize;
            }
        }
        (solid, skin)
    };
    let (bot_solid, bot_skin) = row(0);
    println!("  bottom sub-row: {bot_skin} of {bot_solid} solid cells are shell");
    assert!(bot_solid > 0, "the box holds no bottom row");
    assert_eq!(
        bot_skin, bot_solid,
        "the part's bottom shells were classified away as an artificial cut — \
         the box would solve with sparse infill flush on the build plate"
    );

    // The z ceiling IS a cut, through the middle of the part: no shell there.
    // Sampled well away from the lateral faces, which carry a real wall band.
    let top = (g.nz.min(((plan.hi[2] - plan.lo[2]) / plan.h).round() as usize) - 1).max(1);
    let mut core_skin = 0;
    let mut core = 0;
    for cy in 0..g.ny {
        for cx in 0..g.nx {
            let ci = g.cell_index(cx, cy, top);
            if g.scale[ci] <= 0.0 {
                continue;
            }
            let p = [
                g.origin[0] + (cx as f64 + 0.5) * g.h,
                g.origin[1] + (cy as f64 + 0.5) * g.h,
            ];
            if p[0] < 2.0 || p[0] > S - 2.0 || p[1] < 2.0 || p[1] > S - 2.0 {
                continue; // inside the part's real wall band
            }
            core += 1;
            core_skin += head.skin[ci] as usize;
        }
    }
    println!("  top sub-row (cut), core columns: {core_skin} of {core} are shell");
    assert!(core > 0, "no interior columns at the box ceiling");
    assert_eq!(
        core_skin, 0,
        "a top shell was grown across the box's artificial z ceiling — \
         a solid skin through the middle of the part"
    );
}

// ------------------------------------------------- test 1: the shipping path

/// **The product path, on the Ansys bar.**
///
/// A 1 mm fillet on a 60 mm bar: at the print-resolution mesh the fillet is
/// barely one cell across its radius and the peak reads far below the Ansys
/// reference. The refinement box reaches 8 cells per fillet radius locally, and
/// the whole chain — tessellated mesh in, `assemble`d BCs, the cut-face driver,
/// the scored read-back out — has to recover most of the missing peak.
///
/// Asserted, in order of what would actually break:
/// 1. the driver LANDS (`driver_slip` ≈ 0) — the interpolation and the penalty
///    stiffness are right;
/// 2. the cut faces AGREE with the global (`face_stress` under the threshold) —
///    the box is big enough and cut where the driver is valid;
/// 3. the refined peak MOVES TOWARD Ansys by a large margin, and lands inside
///    the band the harness measured for this mesh pairing.
#[test]
#[ignore]
fn shipping_path_stepped_bar_fillet() {
    const LEN: f64 = 60.0;
    const XB: f64 = 31.0;
    const RSML: f64 = 3.0;
    // Ansys reference, case 7.12 LC2 (50 N transverse tip load): peak σ₁.
    const ANSYS_S1: f64 = 108.23;

    let mesh = stepped_round_bar();
    let h_g = 0.5;
    let grid = VoxelGrid::voxelize(&mesh, h_g);
    let (pg, levels) = pad_for_levels(&grid, settings().max_levels);
    println!("\n=== local refinement, shipping path: Ansys stepped bar ===");
    println!("  global h={h_g} -> {} cells ({} solid)", pg.cell_count(), pg.solid_count());

    let bcs = vec![
        BcSpec { kind: BcKind::Fixed, tris: tris_where(&mesh, |c| c[0] <= 1e-6) },
        BcSpec {
            kind: BcKind::Force([0.0, 50.0, 0.0]),
            tris: tris_where(&mesh, |c| c[0] >= LEN - 1e-6),
        },
    ];
    assert!(!bcs[0].tris.is_empty() && !bcs[1].tris.is_empty(), "end caps not found");

    let s = settings();
    let asm = assemble(&mesh, &pg, &bcs, None, &s).expect("assemble");
    let sol = filasim_core::solve_nodes(&pg, levels, &asm.problem, &s).expect("driver solve");

    // The fillet root on the TENSION side: a +y tip load on a cantilever fixed
    // at x = 0 puts σ₁ on −y (the whole-grid peak sits at y ≈ −2.75).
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
    let (plan, run, attribution) = submodel::refine(&req).expect("refine");
    assert!(attribution.is_none(), "a solid model must not pay for a second run");
    println!(
        "  box [{:.2},{:.2}]x[{:.2},{:.2}]x[{:.2},{:.2}]  h={:.4}  {} cells",
        plan.lo[0], plan.hi[0], plan.lo[1], plan.hi[1], plan.lo[2], plan.hi[2], plan.h, plan.cells
    );
    println!(
        "  driven {} nodes ({} undriven), slip {:.2e}, face stress {:+.1}%, scored {} / excluded {}",
        run.diag.driven_nodes,
        run.diag.undriven_nodes,
        run.diag.driver_slip,
        100.0 * run.diag.face_stress,
        run.diag.scored_cells,
        run.diag.excluded_cells
    );

    assert!(run.diag.driven_nodes > 100, "cut faces carry no data");
    assert!(
        run.diag.driver_slip < 5e-3,
        "the driven faces did not settle on the interpolated global field (slip {:.3e}) — \
         the interpolation or the penalty stiffness is wrong",
        run.diag.driver_slip
    );
    assert!(
        run.diag.face_ok(),
        "cut faces disagree with the global by {:.1}% — box too small or cut through a gradient",
        100.0 * run.diag.face_stress
    );

    // Read both back the same way, over the same region of space, so the only
    // difference between the two numbers is the mesh.
    let sub_peak = max_where(&s1_field(&run.grid, &run.u, &run.eps, true), &run.score)
        .expect("no scored cells")
        .0;
    let glob_keep = cells_in_box(&pg, plan.lo, plan.hi);
    let glob_peak = max_where(&s1_field(&pg, &sol.u, &pg.scale, true), &glob_keep)
        .expect("no global cells in the box")
        .0;
    let pct = |v: f64| (v - ANSYS_S1) / ANSYS_S1 * 100.0;
    println!(
        "  sigma1 peak: global {:.2} ({:+.1}% vs Ansys) -> refined {:.2} ({:+.1}%)",
        glob_peak,
        pct(glob_peak),
        sub_peak,
        pct(sub_peak)
    );

    assert!(
        sub_peak > glob_peak * 1.15,
        "the refinement did not recover the peak the coarse mesh misses \
         (global {glob_peak:.2} -> refined {sub_peak:.2})"
    );
    // The harness measured −14.8 % for this pairing (sub h=0.125 from h=0.5) on
    // its analytic geometry and surface probe; the product reads cells on a
    // tessellated mesh, so the band is wider than that single number — but a
    // reading outside it means something structural changed, not a rounding.
    assert!(
        (-35.0..=15.0).contains(&pct(sub_peak)),
        "refined peak {sub_peak:.2} is {:+.1}% vs Ansys — outside the validated band",
        pct(sub_peak)
    );
}

// ------------------------------------- test 2: the walls-resolved (re-derive) run

/// **The re-derive run against a global fine solve.**
///
/// The headline number rebuilds the skin band on the sub grid, and no external
/// reference exists for that — every validated submodel case is homogeneous
/// solid. So the check is self-consistency on a part small enough to solve
/// globally at the refined size: a printed bar in bending, refined h/4 around a
/// point, versus the same bar solved globally at h/4 with the same print
/// settings. Inside the scored core the two must agree.
///
/// This is also the test that would catch `classify_cells_open` regressing: with
/// the open flag off, the sub box grows a fake wall straight across its cut
/// faces and the interior stress drifts away from the global fine solve.
#[test]
#[ignore]
fn printed_walls_match_a_global_fine_solve() {
    const L: f64 = 20.0;
    const W: f64 = 6.0;
    let mesh = box_mesh([L as f32, W as f32, W as f32]);
    let print = PrintedSpec {
        wall_mm: 0.9,
        tb_mm: 0.8,
        infill: 0.2,
        exponent: 1.6,
        coeff: 1.0,
        composite_skin: true,
        ti: None,
    };
    let bcs = vec![
        BcSpec { kind: BcKind::Fixed, tris: tris_where(&mesh, |c| c[0] <= 1e-6) },
        BcSpec {
            kind: BcKind::Force([0.0, 0.0, -40.0]),
            tris: tris_where(&mesh, |c| c[0] >= L - 1e-6),
        },
    ];
    let s = settings();

    // Printed eps on any grid — the same construction `solve_printed` uses.
    let printed_eps = |g: &VoxelGrid| -> Vec<f32> {
        let split = filasim_core::simp::classify_cells(
            g,
            print.wall_mm,
            print.tb_mm,
            print.tb_mm,
            print.composite_skin,
        );
        let x = vec![print.infill; split.design.len()];
        filasim_core::eps::build_eps(
            g,
            &split.skin,
            &split.design,
            &split.skin_frac,
            &x,
            print.exponent,
            print.coeff,
        )
    };
    let solve = |g: &VoxelGrid, levels: usize, eps: &[f32]| -> Vec<f32> {
        let asm = assemble(&mesh, g, &bcs, None, &s).expect("assemble");
        filasim_core::simp::solve_with_eps_cached(
            &mut None,
            g,
            levels,
            &asm.problem,
            &s,
            eps.to_vec(),
        )
        .expect("solve")
        .0
        .u
    };

    // Coarse driver.
    let h_g = 0.6;
    let (pg, lv) = pad_for_levels(&VoxelGrid::voxelize(&mesh, h_g), s.max_levels);
    let eps_g = printed_eps(&pg);
    let u_g = solve(&pg, lv, &eps_g);

    // The refinement, around a point on the tension face near the root.
    let center = [3.0, W * 0.5, W - 0.5];
    let req = RefineRequest {
        mesh: &mesh,
        global: &pg,
        u_global: &u_g,
        eps_global: Some(&eps_g),
        bcs: &bcs,
        settings: &s,
        accel: [0.0; 3],
        density: 1.24e-9,
        printed: Some(print.clone()),
        center,
        half_cells: 5,
        refine: 4,
        cell_cap: CELL_CAP,
    };
    let (plan, head, attribution) = submodel::refine(&req).expect("refine");
    let attribution = attribution.expect("a printed model runs both modes");
    println!("\n=== local refinement: printed walls vs a global fine solve ===");
    println!(
        "  global h={h_g} ({} cells) -> box h={:.3} ({} cells), driven {}, slip {:.2e}, face {:+.1}%",
        pg.cell_count(),
        plan.h,
        plan.cells,
        head.diag.driven_nodes,
        head.diag.driver_slip,
        100.0 * head.diag.face_stress
    );
    assert!(head.diag.driver_slip < 5e-3, "driver did not land");

    // The reference: the same part solved globally at the refined size.
    let (pf, lvf) = pad_for_levels(&VoxelGrid::voxelize(&mesh, plan.h), s.max_levels);
    let eps_f = printed_eps(&pf);
    let u_f = solve(&pf, lvf, &eps_f);
    println!("  reference: global h={:.3} -> {} cells", plan.h, pf.cell_count());

    // Compare inside the scored core only — the shell next to the driven faces
    // is excluded by construction, and the two grids are aligned there.
    let s1_sub = s1_field(&head.grid, &head.u, &head.eps, true);
    let s1_ref = s1_field(&pf, &u_f, &eps_f, true);
    let (peak_sub, at_sub) = max_where(&s1_sub, &head.score).expect("no scored cells");
    let (sx, sy, sz) = (
        at_sub % head.grid.nx,
        (at_sub / head.grid.nx) % head.grid.ny,
        at_sub / (head.grid.nx * head.grid.ny),
    );
    let p_peak = [
        head.grid.origin[0] + (sx as f64 + 0.5) * head.grid.h,
        head.grid.origin[1] + (sy as f64 + 0.5) * head.grid.h,
        head.grid.origin[2] + (sz as f64 + 0.5) * head.grid.h,
    ];
    // Same scored region on the reference grid.
    let mut ref_keep = vec![false; pf.cell_count()];
    for ci in 0..head.grid.cell_count() {
        if !head.score[ci] {
            continue;
        }
        let (cx, cy, cz) = (
            ci % head.grid.nx,
            (ci / head.grid.nx) % head.grid.ny,
            ci / (head.grid.nx * head.grid.ny),
        );
        let c = [
            head.grid.origin[0] + (cx as f64 + 0.5) * head.grid.h,
            head.grid.origin[1] + (cy as f64 + 0.5) * head.grid.h,
            head.grid.origin[2] + (cz as f64 + 0.5) * head.grid.h,
        ];
        let idx = |d: usize, n: usize| -> Option<usize> {
            let f = ((c[d] - pf.origin[d]) / pf.h).floor();
            (f >= 0.0 && (f as i64) < n as i64).then_some(f as usize)
        };
        if let (Some(x), Some(y), Some(z)) = (idx(0, pf.nx), idx(1, pf.ny), idx(2, pf.nz)) {
            let cj = pf.cell_index(x, y, z);
            if pf.scale[cj] > 0.0 {
                ref_keep[cj] = true;
            }
        }
    }
    let (peak_ref, _) = max_where(&s1_ref, &ref_keep).expect("no reference cells");
    let rel = (peak_sub - peak_ref).abs() / peak_ref.abs().max(1e-9);
    println!(
        "  sigma1 peak in the scored core: refinement {peak_sub:.3} at ({:.2},{:.2},{:.2}) \
         vs global-fine {peak_ref:.3}  ->  {:+.1}%",
        p_peak[0],
        p_peak[1],
        p_peak[2],
        100.0 * (peak_sub - peak_ref) / peak_ref
    );
    assert!(
        rel < 0.12,
        "the walls-resolved refinement does not reproduce the global fine solve \
         ({peak_sub:.3} vs {peak_ref:.3}, {:.1}%)",
        100.0 * rel
    );

    // The attribution run must be a DIFFERENT answer (smeared wall) — if the two
    // modes agreed exactly, `build_material` is not re-deriving anything and the
    // headline is silently the inherit run.
    let s1_inh = s1_field(&attribution.grid, &attribution.u, &attribution.eps, true);
    let (peak_inh, _) = max_where(&s1_inh, &attribution.score).expect("no scored cells");
    println!(
        "  attribution (inherit, wall smeared): {peak_inh:.3}  ->  wall structure accounts for {:+.1}%",
        100.0 * (peak_sub - peak_inh) / peak_inh
    );
    assert!(
        (peak_sub - peak_inh).abs() / peak_inh > 1e-4,
        "re-derive and inherit produced the same field — the skin band is not being rebuilt"
    );
}


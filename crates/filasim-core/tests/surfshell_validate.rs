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
/// **ν must match the Ansys reference (0.3), and E need not.** Stress is
/// independent of E for a homogeneous isotropic body under any mix of traction
/// and displacement BCs, so the harness E0 costs nothing — but Poisson's ratio
/// enters the fillet's own stress state, and comparing a ν=0.35 solve against a
/// ν=0.3 reference puts a systematic in every number. `localrefine.rs` has the
/// same reference and the same defect (docs/verification-manual.md §7.12).
const NU: f64 = 0.3;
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
    stepped_round_bar_at(240, 64)
}

/// The same bar at a chosen tessellation density — `nt` divisions around,
/// `n_arc` points across the fillet. Element size relative to the CELL size
/// turns out to govern how much noise the depth extrapolation amplifies, so it
/// has to be a knob, not a constant.
fn stepped_round_bar_at(nt: usize, n_arc: usize) -> TriMesh {
    use std::f64::consts::PI;
    const XA: f64 = 30.0;
    const XB: f64 = 31.0;
    const RF: f64 = 1.0;
    const RBIG: f64 = 6.0;
    const RSML: f64 = 3.0;
    let mut prof = vec![(0.0, RBIG), (XA, RBIG)];
    for i in 0..=n_arc {
        let a = PI + 0.5 * PI * i as f64 / n_arc as f64;
        prof.push((XB + a.cos() * RF, RSML + RF + a.sin() * RF));
    }
    prof.push((60.0, RSML));
    revolve(&prof, nt)
}

/// Hollow tube about +X: outer and inner cylindrical surfaces plus annular end
/// caps. The inner surface is wound INWARD — a tube whose bore normals point the
/// wrong way voxelizes as a solid rod, and the winding-number test will not say
/// so, it will just quietly fill the hole.
fn tube(ro: f64, ri: f64, len: f64, nt: usize, nx: usize) -> TriMesh {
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
    for k in 0..nx {
        let (x0, x1) = (len * k as f64 / nx as f64, len * (k + 1) as f64 / nx as f64);
        for i in 0..nt {
            let j = (i + 1) % nt;
            // Outer: normal +r. Inner: the same quad wound the other way.
            quad(p(x0, ro, i), p(x0, ro, j), p(x1, ro, j), p(x1, ro, i));
            quad(p(x0, ri, j), p(x0, ri, i), p(x1, ri, i), p(x1, ri, j));
        }
    }
    // Annular caps: −x at the near end, +x at the far end.
    for (x, flip) in [(0.0, true), (len, false)] {
        for i in 0..nt {
            let j = (i + 1) % nt;
            let (a, b, c, d) = (p(x, ri, i), p(x, ro, i), p(x, ro, j), p(x, ri, j));
            if flip {
                quad(d, c, b, a);
            } else {
                quad(a, b, c, d);
            }
        }
    }
    TriMesh::from_triangles(tris)
}

/// Rectangular plate `2hx × 2hy × t` with a central through-hole of radius `a`.
/// Faces are meshed as a ring-to-perimeter transition graded toward the hole, so
/// the bore — where the Kirsch peak lives — carries the finest elements.
fn plate_with_hole(hx: f64, hy: f64, t: f64, a: f64, nt: usize, nr: usize) -> TriMesh {
    use std::f64::consts::PI;
    // Rectangle perimeter walked CCW from (hx, 0), sampled at equal arc length —
    // corners land exactly, so the side walls are watertight.
    let per = 4.0 * (hx + hy);
    let peri = |s: f64| -> [f64; 2] {
        let s = s.rem_euclid(per);
        if s < hy {
            [hx, s]
        } else if s < hy + 2.0 * hx {
            [hx - (s - hy), hy]
        } else if s < 3.0 * hy + 2.0 * hx {
            [-hx, hy - (s - hy - 2.0 * hx)]
        } else if s < 3.0 * hy + 4.0 * hx {
            [-hx + (s - 3.0 * hy - 2.0 * hx), -hy]
        } else {
            [hx, -hy + (s - 3.0 * hy - 4.0 * hx)]
        }
    };
    let inner = |k: usize| -> [f64; 2] {
        let th = 2.0 * PI * (k % nt) as f64 / nt as f64;
        [a * th.cos(), a * th.sin()]
    };
    let outer = |k: usize| -> [f64; 2] { peri(per * (k % nt) as f64 / nt as f64) };
    // Graded radially: j² clusters rings near the bore.
    let ring = |k: usize, j: usize| -> [f64; 2] {
        let f = (j as f64 / nr as f64).powi(2);
        let (i, o) = (inner(k), outer(k));
        [i[0] + f * (o[0] - i[0]), i[1] + f * (o[1] - i[1])]
    };
    let mut tris: Vec<[f32; 9]> = Vec::new();
    let mut quad = |a: [f64; 3], b: [f64; 3], c: [f64; 3], d: [f64; 3]| {
        let f = |p: [f64; 3]| [p[0] as f32, p[1] as f32, p[2] as f32];
        let (a, b, c, d) = (f(a), f(b), f(c), f(d));
        tris.push([a[0], a[1], a[2], b[0], b[1], b[2], c[0], c[1], c[2]]);
        tris.push([a[0], a[1], a[2], c[0], c[1], c[2], d[0], d[1], d[2]]);
    };
    let (zt, zb) = (0.5 * t, -0.5 * t);
    for k in 0..nt {
        for j in 0..nr {
            let (p0, p1) = (ring(k, j), ring(k + 1, j));
            let (q0, q1) = (ring(k, j + 1), ring(k + 1, j + 1));
            // Top (+z): r̂ × θ̂ = +ẑ, so go radially first, then round.
            quad(
                [p0[0], p0[1], zt],
                [q0[0], q0[1], zt],
                [q1[0], q1[1], zt],
                [p1[0], p1[1], zt],
            );
            // Bottom (−z): the same loop reversed.
            quad(
                [p0[0], p0[1], zb],
                [p1[0], p1[1], zb],
                [q1[0], q1[1], zb],
                [q0[0], q0[1], zb],
            );
        }
        // Vertical walls, SUBDIVIDED through the thickness. A bore quad spanning
        // the full 6 mm against a 0.16 mm arc is an aspect-36 sliver, which
        // `surfshell` drops on sight — correctly, and then there is nothing left
        // to read. `nz` keeps the bore elements roughly square.
        let arc = 2.0 * PI * a / nt as f64;
        let nz = ((t / arc).round() as usize).max(2);
        let (i0, i1) = (inner(k), inner(k + 1));
        let (o0, o1) = (outer(k), outer(k + 1));
        for m in 0..nz {
            let z0 = zb + t * m as f64 / nz as f64;
            let z1 = zb + t * (m + 1) as f64 / nz as f64;
            // Bore: the outward normal of the SOLID points AT the axis (−r̂),
            // since the material is outside it. +z then +θ: ẑ × θ̂ = −r̂.
            quad(
                [i0[0], i0[1], z0],
                [i0[0], i0[1], z1],
                [i1[0], i1[1], z1],
                [i1[0], i1[1], z0],
            );
            // Outer wall: normal away from the centre (+r̂). θ̂ × ẑ = +r̂.
            quad(
                [o0[0], o0[1], z0],
                [o1[0], o1[1], z0],
                [o1[0], o1[1], z1],
                [o0[0], o0[1], z1],
            );
        }
    }
    TriMesh::from_triangles(tris)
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
    /// The SHIPPING default (case 7.14): F1 cut decoupling, **no** F3 surface
    /// recovery, mean nodal recovery. This is the field the app paints.
    fn shipping(grid: &VoxelGrid, u: &[f32], eps: &[f32]) -> Self {
        Self::build(grid, u, eps, false)
    }

    fn new(grid: &VoxelGrid, u: &[f32], eps: &[f32]) -> Self {
        Self::build(grid, u, eps, true)
    }

    fn build(grid: &VoxelGrid, u: &[f32], eps: &[f32], f3: bool) -> Self {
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
                let f = if f3 { recover_surface(grid, &raw) } else { raw };
                recover_nodal(grid, &f)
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

// ================================ 3. does the shell CONVERGE at a concentration

/// **The question `surfstress`'s D1/D2 rows forced.**
///
/// The cell-side candidates — same depth extrapolation, no tangent frame —
/// converge from below up to h≈0.9 and then diverge UPWARD, reaching +35 % at
/// h=0.125 where the shipping read-back is −18 %. If the shell inherits that,
/// its good fillet number is a zero crossing rather than an answer, and the mode
/// must not be trusted at a stress concentration — which is the only place
/// anyone would reach for it.
///
/// So: one geometry, one load case, four meshes, the shell against Ansys. A
/// method that is right is right at every h; a method that crosses is not.
///
/// LC2 (bending, 50 N) and LC3 (torsion, 1000 N·mm — pure shear at the fillet
/// root, `σ₁/SEQV = 1/√3`, the corner nothing else here tests).
#[test]
#[ignore]
fn shell_h_ladder_on_the_ansys_fillet() {
    const LEN: f64 = 60.0;
    const XA: f64 = 30.0;
    const XB: f64 = 31.0;
    // (name, ansys SEQV, ansys S1) — docs/verification-manual.md §7.12.
    let cases: [(&str, [f64; 3], f64, f64); 2] =
        [("LC2 bending 50N", [0.0, 50.0, 0.0], 98.16, 108.23),
         ("LC3 torsion 1000Nmm", [0.0; 3], 51.82, 29.92)];

    let mesh = stepped_round_bar();
    let s = settings();
    let opts = shell_opts();

    // The fillet blend only — the peak's home, and where Ansys puts its marker.
    let band: Vec<[f32; 9]> = mesh
        .tris
        .iter()
        .filter(|t| {
            let c = centroid(t);
            c[0] >= XA - 0.05 && c[0] <= XB + 0.05
        })
        .copied()
        .collect();
    assert!(band.len() > 500, "only {} fillet triangles", band.len());

    println!("\n=== does the SHELL converge at the fillet? (Ansys 7.12) ===");
    println!("  {} fillet elements; nu={NU} both codes", band.len());
    println!(
        "\n  {:<22} {:>6} {:>9} {:>10} {:>10} {:>10} {:>10} {:>9} {:>10}",
        "case", "h", "cells/rf", "max S1", "vs ansys", "99.9th", "vs ansys", "99th", "vs ansys"
    );

    let mut trend: Vec<(f64, f64)> = Vec::new();
    for &h in &[1.0f64, 0.5, 0.25, 0.125] {
        let (pg, levels) = pad_for_levels(&VoxelGrid::voxelize(&mesh, h), s.max_levels);
        let tip = tris_where(&mesh, |c| c[0] >= LEN - 1e-6);
        let fixed = tris_where(&mesh, |c| c[0] <= 1e-6);
        for (name, force, _a_seqv, a_s1) in &cases {
            let bcs = vec![
                BcSpec { kind: BcKind::Fixed, tris: fixed.clone() },
                BcSpec {
                    // LC3 is a torque about the bar axis, applied as a moment on
                    // the tip cap rather than as a force resultant.
                    kind: if name.starts_with("LC3") {
                        BcKind::Moment([1000.0, 0.0, 0.0])
                    } else {
                        BcKind::Force(*force)
                    },
                    tris: tip.clone(),
                },
            ];
            let asm = assemble(&mesh, &pg, &bcs, None, &s).expect("assemble");
            let u = filasim_core::solve_nodes(&pg, levels, &asm.problem, &s).expect("solve").u;
            let act = active_nodes(&pg);
            let f = shell_stress(&pg, &u, &act, &band, &opts);
            // Max AND the 99.9th percentile. The extrapolation amplifies any
            // noise in the two depth samples by 1.58×, and a max over 31 200
            // elements is an extreme-value statistic — so if the two agree the
            // overshoot is a real field bias, and if they do not it is the tail
            // and the reported quantity is the thing to change.
            let mut vals: Vec<f64> = f
                .values("s1", &opts)
                .iter()
                .filter(|v| v.is_finite())
                .map(|v| *v as f64)
                .collect();
            vals.sort_by(|a, b| a.partial_cmp(b).unwrap());
            let peak = *vals.last().unwrap();
            let p999 = vals[((vals.len() as f64 * 0.999) as usize).min(vals.len() - 1)];
            let p99 = vals[((vals.len() as f64 * 0.99) as usize).min(vals.len() - 1)];
            let pct = (peak - a_s1) / a_s1 * 100.0;
            if name.starts_with("LC2") {
                trend.push((h, pct));
            }
            println!(
                "  {:<22} {h:>6} {:>9.0} {peak:>10.2} {:>+9.1}% {p999:>10.2} {:>+9.1}% {p99:>9.2} {:>+9.1}%",
                *name,
                1.0 / h,
                pct,
                (p999 - a_s1) / a_s1 * 100.0,
                (p99 - a_s1) / a_s1 * 100.0
            );
        }
    }

    // The verdict, and it must not be "|last| < |first|". A sequence that starts
    // low, CROSSES ZERO and settles high is not converging — the good number it
    // passes through on the way is a cancellation, and reading it as convergence
    // is exactly the mistake this test exists to prevent.
    let first = trend.first().copied().unwrap_or((0.0, 0.0)).1;
    let last = trend.last().copied().unwrap_or((0.0, 0.0)).1;
    let crossed = first.signum() != last.signum();
    println!(
        "\n  LC2 trend h=1.0 -> h=0.125: {:+.1}% -> {:+.1}%  ({})",
        first,
        last,
        if crossed {
            "CROSSES ZERO — the good number in between is a cancellation, not an answer"
        } else if last.abs() < first.abs() {
            "converging"
        } else {
            "DIVERGING"
        }
    );
    println!("  (cell read-back on the same ladder, from surfstress 7.12: -60.3% -> -18.0%)");
    assert!(trend.len() == 4, "the ladder did not complete");
}

// ============================================ 4. the thin wall — the FDM regime

/// **The case most likely to kill whole-model use, and V&V case 7.4's geometry.**
///
/// The reading samples strain at 0.5 h and 1.5 h BELOW the surface. On a wall
/// only two cells thick the deeper sample sits half a cell from the *other*
/// free surface, and its trilinear support reaches nodes that touch nothing —
/// which `sample_full` refuses outright rather than renormalizing. So the
/// expected failure here is not a wrong number, it is **no number**: elements
/// dropped for want of support.
///
/// That distinction matters for the product. A mode that reads a printed part's
/// thin walls as blank is honest but useless; one that reads them wrongly is
/// worse. This measures which.
///
/// Ø20 × 2 mm wall cantilever in bending, where `σxx = −M·y/I` is closed-form on
/// the outer surface, at walls of 2, 4 and 8 cells.
#[test]
#[ignore]
fn thin_wall_tube_is_honest_about_what_it_cannot_read() {
    use std::f64::consts::PI;
    const RO: f64 = 10.0;
    const RI: f64 = 8.0;
    const LEN: f64 = 60.0;
    const F: f64 = 60.0;
    let inertia = PI * (RO.powi(4) - RI.powi(4)) / 4.0;

    println!("\n=== thin wall: Ø20 x 2 mm tube in bending ===");
    println!(
        "  {:<10} {:>7} {:>9} {:>10} {:>12} {:>12}",
        "wall/cells", "h", "coverage", "dropped", "shell err", "cells err"
    );

    let s = settings();
    let opts = shell_opts();
    let mut rows: Vec<(f64, f64, f64, f64)> = Vec::new(); // (wall cells, coverage, shell, cells)
    for &h in &[1.0f64, 0.5, 0.25] {
        // Elements ~0.5 h so the tessellation is never the limiting factor.
        let mesh = tube(RO, RI, LEN, 96, (LEN / (0.5 * h)) as usize);
        let (pg, levels) = pad_for_levels(&VoxelGrid::voxelize(&mesh, h), s.max_levels);
        let bcs = vec![
            BcSpec { kind: BcKind::Fixed, tris: tris_where(&mesh, |c| c[0] <= 1e-6) },
            BcSpec {
                kind: BcKind::Force([0.0, F, 0.0]),
                tris: tris_where(&mesh, |c| c[0] >= LEN - 1e-6),
            },
        ];
        let asm = assemble(&mesh, &pg, &bcs, None, &s).expect("assemble");
        let u = filasim_core::solve_nodes(&pg, levels, &asm.problem, &s).expect("solve").u;

        // The OUTER surface, mid-span, away from both ends.
        let keep: Vec<usize> = (0..mesh.tris.len())
            .filter(|&i| {
                let c = centroid(&mesh.tris[i]);
                let r = (c[1] * c[1] + c[2] * c[2]).sqrt();
                let n = tri_normal(&mesh.tris[i]);
                c[0] > 0.30 * LEN && c[0] < 0.65 * LEN && n[0].abs() < 0.2 && r > 0.5 * (RO + RI)
            })
            .collect();
        let band: Vec<[f32; 9]> = keep.iter().map(|&i| mesh.tris[i]).collect();
        let act = active_nodes(&pg);
        let shell = shell_stress(&pg, &u, &act, &band, &opts);
        let voxel = VoxelRead::new(&pg, &u, &pg.scale);

        let (mut se, mut ve) = (Vec::new(), Vec::new());
        for (k, &i) in keep.iter().enumerate() {
            let c = centroid(&mesh.tris[i]);
            let sigma_ref = F * (LEN - c[0]) * RO / inertia;
            let exact = -F * (LEN - c[0]) * c[1] / inertia;
            if shell.tris[k].ok {
                se.push(100.0 * (shell.tris[k].sigma[0] as f64 - exact) / sigma_ref);
            }
            if let Some(v) = voxel.sigma(c) {
                ve.push(100.0 * (v[0] - exact) / sigma_ref);
            }
        }
        let cov = 100.0 * shell.quality.tris_ok as f64 / band.len() as f64;
        let (sm, _) = stats(&se);
        let (vm, _) = stats(&ve);
        rows.push(((RO - RI) / h, cov, sm, vm));
        println!(
            "  {:<10.0} {h:>7} {cov:>8.1}% {:>10} {:>11.2}% {:>11.2}%",
            (RO - RI) / h,
            shell.quality.skipped_unsupported + shell.quality.skipped_sliver,
            if se.is_empty() { f64::NAN } else { sm },
            vm
        );
    }

    println!("\n  Coverage is the headline: a wall too thin for two clean depth");
    println!("  samples must report NOTHING, never a renormalized guess.");
    // Whatever it DOES report has to be right — a mode that reads thin walls
    // wrongly is worse than one that declines to read them.
    for (wall, cov, sm, vm) in &rows {
        if *cov > 5.0 {
            assert!(
                sm.is_finite() && *sm < 12.0,
                "at {wall:.0} cells of wall the shell reports {cov:.0}% of elements \
                 at {sm:.1}% error (cells {vm:.1}%) — it is reading, and reading wrong"
            );
        }
    }
}

// ================================ 5. a SECOND concentration — is the bias general?

/// **One fillet is not a pattern.** `shell_h_ladder…` shows the reading crossing
/// the reference and settling high on a shoulder fillet. This asks whether that
/// is a property of the method or of that geometry, on a completely different
/// concentration topology: a hole in a plate under tension.
///
/// Reference: Howland's finite-width correction to Kirsch,
/// `Kt_gross = 3.00 − 3.13(d/W) + 3.66(d/W)² − 1.53(d/W)³`, which at d/W = 1/6
/// gives 2.573 on the GROSS section — the same family of correction the repo's
/// `kirschbench` already uses. The peak sits on the bore at θ = ±90°.
#[test]
#[ignore]
fn hole_in_a_plate_second_concentration() {
    const HX: f64 = 60.0; // half length (x, the tension axis)
    const HY: f64 = 30.0; // half width
    const T: f64 = 6.0;
    const A: f64 = 5.0; // hole radius
    const P: f64 = 3600.0; // total tension
    // The Howland/Heywood polynomial is Kt_NET — referred to the ligament, not
    // the gross section. It has to be: it FALLS below 3 as the hole grows, and a
    // bigger hole cannot concentrate less relative to gross stress. (The repo's
    // own `kirschbench` quotes Kt_gross = 3.032 > 3 for its geometry, which is
    // the same statement from the other side.) Reading it as gross put the
    // reference 20 % low and made the cell read-back look like it overshot.
    let dw = 2.0 * A / (2.0 * HY);
    let kt_net = 3.00 - 3.13 * dw + 3.66 * dw * dw - 1.53 * dw * dw * dw;
    let sigma_net = P / ((2.0 * HY - 2.0 * A) * T);
    let reference = kt_net * sigma_net;

    let s = settings();
    let opts = shell_opts();
    println!("\n=== second concentration: hole in a plate under tension ===");
    println!(
        "  d/W = {dw:.4}, Howland Kt_net = {kt_net:.3}, sigma_net = {sigma_net:.2} MPa \
         -> reference peak {reference:.2} MPa"
    );
    println!(
        "\n  {:<10} {:>7} {:>10} {:>10} {:>10} {:>10}",
        "cells/a", "h", "cells S1", "vs ref", "shell S1", "vs ref"
    );

    let mesh = plate_with_hole(HX, HY, T, A, 192, 24);
    // Guard the mesh before trusting anything read off it: a bore wound the
    // wrong way voxelizes as a solid plate and nothing downstream would say so.
    let vol = (2.0 * HX) * (2.0 * HY) * T - std::f64::consts::PI * A * A * T;
    for &h in &[1.0f64, 0.5, 0.25] {
        let grid = VoxelGrid::voxelize(&mesh, h);
        let solid = grid.solid_count() as f64 * h * h * h;
        assert!(
            (solid - vol).abs() / vol < 0.05,
            "voxelized volume {solid:.0} vs analytic {vol:.0} at h={h} — the hole did not survive"
        );
        let (pg, levels) = pad_for_levels(&grid, s.max_levels);
        let bcs = vec![
            BcSpec { kind: BcKind::Fixed, tris: tris_where(&mesh, |c| c[0] <= -HX + 1e-6) },
            BcSpec {
                kind: BcKind::Force([P, 0.0, 0.0]),
                tris: tris_where(&mesh, |c| c[0] >= HX - 1e-6),
            },
        ];
        let asm = assemble(&mesh, &pg, &bcs, None, &s).expect("assemble");
        let u = filasim_core::solve_nodes(&pg, levels, &asm.problem, &s).expect("solve").u;

        // The BORE only — where Kirsch puts the peak.
        let band: Vec<[f32; 9]> = mesh
            .tris
            .iter()
            .filter(|t| {
                let c = centroid(t);
                let r = (c[0] * c[0] + c[1] * c[1]).sqrt();
                r < A * 1.05 && tri_normal(t)[2].abs() < 0.2
            })
            .copied()
            .collect();
        assert!(band.len() > 200, "only {} bore elements at h={h}", band.len());
        let act = active_nodes(&pg);
        let shell = shell_stress(&pg, &u, &act, &band, &opts);
        assert!(
            shell.quality.tris_ok > band.len() / 2,
            "only {} of {} bore elements reported at h={h} ({} slivers, {} unsupported) — \
             the reading is being taken from a handful of survivors",
            shell.quality.tris_ok,
            band.len(),
            shell.quality.skipped_sliver,
            shell.quality.skipped_unsupported
        );
        let shell_peak = shell
            .values("s1", &opts)
            .iter()
            .filter(|v| v.is_finite())
            .fold(f64::MIN, |m, v| m.max(*v as f64));
        let voxel = VoxelRead::new(&pg, &u, &pg.scale);
        let cells_peak = band
            .iter()
            .filter_map(|t| voxel.sigma(centroid(t)))
            .map(|sg| filasim_core::stress::principals(sg)[0])
            .fold(f64::MIN, f64::max);
        println!(
            "  {:<10.0} {h:>7} {cells_peak:>10.2} {:>+9.1}% {shell_peak:>10.2} {:>+9.1}%",
            A / h,
            (cells_peak - reference) / reference * 100.0,
            (shell_peak - reference) / reference * 100.0
        );
    }
    println!("\n  Compare the fillet ladder: cells -60..-18%, shell -25% -> +19% (crosses).");
}

// ================== 5b. what actually drives the overshoot: element vs cell size

/// **Coarser surface elements lower the shell peak — measured, mechanism NOT
/// established.**
///
/// `real_step_tessellation_vs_ansys` reads +5.0 % at h=0.125 where the
/// `revolve()` mesh reads +18.6 % on the same geometry, solve and reference.
/// The obvious suspect was element size: a constant-strain triangle much smaller
/// than a cell differentiates the trilinear field over a baseline shorter than
/// the field's own resolution, the depth extrapolation amplifies that by 1.58×,
/// and a max is taken over thousands of them.
///
/// One solve, four tessellations of the same surface. The trend is real and
/// monotone — but **two things stop it being an explanation**:
///
/// * it is CONFOUNDED. A 0.9 mm element on a 1 mm fillet radius cannot resolve
///   the peak's location either, so the reading falls for a trivially geometric
///   reason as well as any noise-averaging one. This test cannot separate them.
/// * it does not account for the case it was written to explain. The synthetic
///   mesh at edge/h = 1.82 reads +17.8 %; meshStep's own at edge/h = 2.06 reads
///   +5.0 %. Same ratio, 13 points apart — so element size is NOT what makes the
///   real tessellation behave better, and what does remains unknown.
///
/// Kept because the trend is a real property of the reading and a user can hit
/// it, not because it settles anything.
#[test]
#[ignore]
fn coarser_elements_lower_the_shell_peak() {
    const LEN: f64 = 60.0;
    const ANSYS_S1: f64 = 108.23; // LC2 bending
    let h = 0.125;
    let s = settings();
    let opts = shell_opts();

    // The solve is done once, on the finest mesh; the coarser tessellations are
    // only used to READ it.
    let solve_mesh = stepped_round_bar_at(240, 64);
    let (pg, levels) = pad_for_levels(&VoxelGrid::voxelize(&solve_mesh, h), s.max_levels);
    let bcs = vec![
        BcSpec { kind: BcKind::Fixed, tris: tris_where(&solve_mesh, |c| c[0] <= 1e-6) },
        BcSpec {
            kind: BcKind::Force([0.0, 50.0, 0.0]),
            tris: tris_where(&solve_mesh, |c| c[0] >= LEN - 1e-6),
        },
    ];
    let asm = assemble(&solve_mesh, &pg, &bcs, None, &s).expect("assemble");
    let u = filasim_core::solve_nodes(&pg, levels, &asm.problem, &s).expect("solve").u;
    let act = active_nodes(&pg);

    println!("\n=== element size vs the shell overshoot (one solve, h={h}) ===");
    println!("  {:>10} {:>10} {:>10} {:>10}", "nt x arc", "edge/h", "shell S1", "vs ansys");
    let mut trend: Vec<(f64, f64)> = Vec::new();
    for &(nt, na) in &[(240usize, 64usize), (120, 32), (60, 16), (30, 8)] {
        let m = stepped_round_bar_at(nt, na);
        let band: Vec<[f32; 9]> = m
            .tris
            .iter()
            .filter(|t| {
                let c = centroid(t);
                c[0] >= 29.95 && c[0] <= 31.05
            })
            .copied()
            .collect();
        let f = shell_stress(&pg, &u, &act, &band, &opts);
        let peak = f
            .values("s1", &opts)
            .iter()
            .filter(|v| v.is_finite())
            .fold(f64::MIN, |m, v| m.max(*v as f64));
        let pct = (peak - ANSYS_S1) / ANSYS_S1 * 100.0;
        trend.push((f.quality.edge_h_mean, pct));
        println!(
            "  {:>10} {:>10.2} {peak:>10.2} {:>+9.1}%",
            format!("{nt}x{na}"),
            f.quality.edge_h_mean,
            pct
        );
    }
    println!("  meshStep's own tessellation reads edge/h = 2.06 here and gives +5.0 %,");
    println!("  where the synthetic mesh at edge/h = 1.82 gives +17.8 % — so element");
    println!("  size is NOT what makes the real import behave better. Cause unknown.");
    // Only the monotone trend is asserted. It is confounded with the coarse
    // elements' inability to resolve the peak's LOCATION, so it pins a
    // behaviour, not a mechanism.
    let (fine, coarse) = (trend[0].1, trend[trend.len() - 1].1);
    assert!(
        coarse < fine,
        "coarser elements did not lower the peak: {fine:+.1}% at edge/h={:.2} \
         vs {coarse:+.1}% at edge/h={:.2}",
        trend[0].0,
        trend[trend.len() - 1].0
    );
}

// ============================ 6. the REAL tessellation, through the app's path

/// **`roundbarwithstep.step`, tessellated by meshStep, against Ansys.**
///
/// Everything measured so far used a `revolve()` mesh built here — 240 even
/// divisions, uniform triangles, no CAD face boundaries. A real import is none
/// of those things: meshStep tessellates to a surface deviation, so element size
/// varies with curvature, faces meet at feature edges, and the fillet carries
/// whatever the mesher chose. That is the one variable a synthetic bench cannot
/// reproduce, and it is what this case exists for.
///
/// Prepare the mesh through the SAME path the browser uses:
/// ```bash
/// node web/scripts/tessellate-step.mjs roundbarwithstep.step roundbar.bin
/// ```
///
/// The two readings compared are the two a user can actually get: **map on STL**
/// (the shipping default — F1 cut decoupling, no F3, mean nodal recovery,
/// sampled at the STL vertices, which is literally the field the app paints) and
/// **shell** (§27.6). Both take their peak over the fillet's own CAD face.
#[test]
#[ignore]
fn real_step_tessellation_vs_ansys() {
    const LEN: f64 = 60.0;
    // docs/verification-manual.md §7.12, ν = 0.3 both codes.
    let cases: [(&str, f64, f64); 3] = [
        ("LC1 axial 1000N", 59.50, 65.83),
        ("LC2 bending 50N", 98.16, 108.23),
        ("LC3 torsion 1000Nmm", 51.82, 29.92),
    ];

    let Some((mesh, face_of_tri)) = load_krsh("roundbar.bin") else {
        println!(
            "\n  SKIPPED — roundbar.bin not found. Build it with:\n    \
             node web/scripts/tessellate-step.mjs roundbarwithstep.step roundbar.bin"
        );
        return;
    };

    // The fillet is the TORUS face. Identify it by geometry rather than by a
    // hard-coded dense id: dense ids are a meshStep output and would silently
    // point at the wrong face after a mesher upgrade.
    let fillet_face = (0..*face_of_tri.iter().max().unwrap() + 1)
        .max_by(|&a, &b| {
            let score = |f: u32| -> f64 {
                let t: Vec<usize> =
                    (0..mesh.tris.len()).filter(|&i| face_of_tri[i] == f).collect();
                if t.is_empty() {
                    return f64::MIN;
                }
                // The fillet is the face whose triangles all sit in x ∈ [30, 31].
                let inside = t
                    .iter()
                    .filter(|&&i| {
                        let c = centroid(&mesh.tris[i]);
                        (29.9..=31.1).contains(&c[0])
                    })
                    .count();
                inside as f64 / t.len() as f64 * t.len().min(4000) as f64
            };
            score(a).partial_cmp(&score(b)).unwrap()
        })
        .unwrap();
    let band: Vec<[f32; 9]> = (0..mesh.tris.len())
        .filter(|&i| face_of_tri[i] == fillet_face)
        .map(|i| mesh.tris[i])
        .collect();

    println!("\n=== REAL meshStep tessellation vs Ansys (7.12) ===");
    println!(
        "  {} triangles total; fillet = CAD face {fillet_face}, {} elements",
        mesh.tris.len(),
        band.len()
    );

    let s = settings();
    let opts = shell_opts();
    let fixed = tris_where(&mesh, |c| c[0] <= 1e-6);
    let tip = tris_where(&mesh, |c| c[0] >= LEN - 1e-6);
    assert!(!fixed.is_empty() && !tip.is_empty(), "end caps not found");

    println!(
        "\n  {:<22} {:>6} {:>8} {:>10} {:>10} {:>10} {:>10} {:>9}",
        "case", "h", "cells/rf", "map on STL", "vs ansys", "shell", "vs ansys", "edge/h"
    );
    for &h in &[1.0f64, 0.5, 0.25, 0.125] {
        let (pg, levels) = pad_for_levels(&VoxelGrid::voxelize(&mesh, h), s.max_levels);
        for (name, _seqv, a_s1) in &cases {
            let load = match *name {
                n if n.starts_with("LC1") => BcKind::Force([1000.0, 0.0, 0.0]),
                n if n.starts_with("LC2") => BcKind::Force([0.0, 50.0, 0.0]),
                _ => BcKind::Moment([1000.0, 0.0, 0.0]),
            };
            let bcs = vec![
                BcSpec { kind: BcKind::Fixed, tris: fixed.clone() },
                BcSpec { kind: load, tris: tip.clone() },
            ];
            let asm = assemble(&mesh, &pg, &bcs, None, &s).expect("assemble");
            let u = filasim_core::solve_nodes(&pg, levels, &asm.problem, &s).expect("solve").u;

            // MAP ON STL — the shipping read-back at the STL vertices, which is
            // where the painted colour and the hover probe both read.
            let voxel = VoxelRead::shipping(&pg, &u, &pg.scale);
            let mut stl_peak = f64::MIN;
            for t in &band {
                for v in 0..3 {
                    let p = [t[3 * v] as f64, t[3 * v + 1] as f64, t[3 * v + 2] as f64];
                    if let Some(sg) = voxel.sigma(p) {
                        stl_peak = stl_peak.max(filasim_core::stress::principals(sg)[0]);
                    }
                }
            }
            let act = active_nodes(&pg);
            let shell = shell_stress(&pg, &u, &act, &band, &opts);
            let shell_peak = shell
                .values("s1", &opts)
                .iter()
                .filter(|v| v.is_finite())
                .fold(f64::MIN, |m, v| m.max(*v as f64));
            println!(
                "  {:<22} {h:>6} {:>8.0} {stl_peak:>10.2} {:>+9.1}% {shell_peak:>10.2} {:>+9.1}% {:>9.2}",
                *name,
                1.0 / h,
                (stl_peak - a_s1) / a_s1 * 100.0,
                (shell_peak - a_s1) / a_s1 * 100.0,
                shell.quality.edge_h_mean
            );
        }
    }
    println!("\n  Synthetic revolve() mesh, same case (LC2): STL -60.3..-18.0%, shell -24.8..+18.6%.");
}

/// Reader for the `KRSH` dump `web/scripts/tessellate-step.mjs` writes: magic,
/// u32 ntri, u32 nface, ntri×9 f32 soup (mm), ntri u32 dense CAD-face ids,
/// nface f32 areas. Returns `None` when the file is absent, so the case skips
/// with instructions rather than failing a suite that has no geometry.
fn load_krsh(path: &str) -> Option<(TriMesh, Vec<u32>)> {
    // Cargo runs a test with the PACKAGE root as cwd, not the workspace root,
    // so a bare filename would miss a dump written beside the .step file.
    let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    let b = std::fs::read(root.join(path)).or_else(|_| std::fs::read(path)).ok()?;
    assert_eq!(&b[0..4], b"KRSH", "{path} is not a KRSH dump");
    let rd32 = |o: usize| u32::from_le_bytes([b[o], b[o + 1], b[o + 2], b[o + 3]]);
    let rdf = |o: usize| f32::from_le_bytes([b[o], b[o + 1], b[o + 2], b[o + 3]]);
    let (ntri, _nface) = (rd32(4) as usize, rd32(8) as usize);
    let mut o = 12;
    let mut tris = Vec::with_capacity(ntri);
    for _ in 0..ntri {
        let mut t = [0f32; 9];
        for (k, v) in t.iter_mut().enumerate() {
            *v = rdf(o + 4 * k);
        }
        o += 36;
        tris.push(t);
    }
    let faces: Vec<u32> = (0..ntri).map(|i| rd32(o + 4 * i)).collect();
    Some((TriMesh::from_triangles(tris), faces))
}

// ============================================= 7. do the two corrections stack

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

// ================================ 8. the blank elements at a convex edge

/// **Why some elements read nothing, and what recovering them would cost.**
///
/// The voxel hull is the set of cells whose CENTRE is inside the solid, so at a
/// convex edge the hull retreats from the CAD surface — by up to `√3/2·h` at a
/// corner. A CAD vertex there can sit OUTSIDE the active set entirely, and the
/// fixed `DEPTH = (0.5, 1.5)` probe never reaches full trilinear support: the
/// element is skipped and paints mask-grey. That is the blank fringe a user
/// sees along sharp edges.
///
/// The fix is obvious — probe deeper — so the only question worth measuring is
/// the PRICE. Extrapolating in-plane strain from `(d₁, d₂)` back to the surface
/// has a leading error `≈ ½·ε''·d₁·d₂`, so the pair `(1.5, 2.5)` carries 5× the
/// truncation of `(0.5, 1.5)` and `(2.5, 3.5)` carries 23×. This measures both
/// halves on the real STEP tessellation: how many elements each depth recovers,
/// and what the same depth does to a peak with an external reference.
///
/// The last row is the policy actually worth shipping: per element, the
/// SHALLOWEST pair that reads — full depth only where nothing else works.
#[test]
#[ignore]
fn unsupported_elements_and_what_a_deeper_probe_costs() {
    const LEN: f64 = 60.0;
    const ANSYS_S1: f64 = 108.23; // docs/verification-manual.md §7.12, LC2

    let Some((mesh, face_of_tri)) = load_krsh("roundbar.bin") else {
        println!("\n  SKIPPED — roundbar.bin not found.");
        return;
    };
    let fillet_face = (0..*face_of_tri.iter().max().unwrap() + 1)
        .max_by(|&a, &b| {
            let score = |f: u32| -> f64 {
                let t: Vec<usize> =
                    (0..mesh.tris.len()).filter(|&i| face_of_tri[i] == f).collect();
                if t.is_empty() {
                    return f64::MIN;
                }
                let inside = t
                    .iter()
                    .filter(|&&i| (29.9..=31.1).contains(&centroid(&mesh.tris[i])[0]))
                    .count();
                inside as f64 / t.len() as f64 * t.len().min(4000) as f64
            };
            score(a).partial_cmp(&score(b)).unwrap()
        })
        .unwrap();
    let band: Vec<usize> =
        (0..mesh.tris.len()).filter(|&i| face_of_tri[i] == fillet_face).collect();

    const PAIRS: [(f64, f64); 4] = [(0.5, 1.5), (1.0, 2.0), (1.5, 2.5), (2.5, 3.5)];

    let s = settings();
    let fixed = tris_where(&mesh, |c| c[0] <= 1e-6);
    let tip = tris_where(&mesh, |c| c[0] >= LEN - 1e-6);
    println!("\n=== blank elements vs probe depth (real STEP, {} tris) ===", mesh.tris.len());

    for &h in &[1.0f64, 0.5, 0.25] {
        let (pg, levels) = pad_for_levels(&VoxelGrid::voxelize(&mesh, h), s.max_levels);
        let bcs = vec![
            BcSpec { kind: BcKind::Fixed, tris: fixed.clone() },
            BcSpec { kind: BcKind::Force([0.0, 50.0, 0.0]), tris: tip.clone() },
        ];
        let asm = assemble(&mesh, &pg, &bcs, None, &s).expect("assemble");
        let u = filasim_core::solve_nodes(&pg, levels, &asm.problem, &s).expect("solve").u;
        let act = active_nodes(&pg);

        println!(
            "\n  h = {h}\n  {:<12} {:>10} {:>9} {:>12} {:>10}",
            "depth", "unread", "of total", "fillet peak", "vs ansys"
        );
        let mut fields = Vec::new();
        for &(da, db) in &PAIRS {
            let mut o = shell_opts();
            o.depth = (da, db);
            o.rim_shift = 0.0; // isolate depth — the shift is measured below
            let f = shell_stress(&pg, &u, &act, &mesh.tris, &o);
            let vals = f.values("s1", &o);
            let peak = band
                .iter()
                .map(|&i| vals[i] as f64)
                .filter(|v| v.is_finite())
                .fold(f64::MIN, f64::max);
            println!(
                "  ({da:>3.1},{db:>3.1}) {:>13} {:>8.2}% {peak:>12.2} {:>+9.1}%",
                f.quality.skipped_unsupported,
                f.quality.skipped_unsupported as f64 / f.quality.tris_total as f64 * 100.0,
                (peak - ANSYS_S1) / ANSYS_S1 * 100.0
            );
            fields.push((f, vals));
        }

        // Shallowest-that-reads, per element.
        let mut merged = vec![f32::NAN; mesh.tris.len()];
        let mut from = vec![usize::MAX; mesh.tris.len()];
        for (k, (f, vals)) in fields.iter().enumerate() {
            for i in 0..mesh.tris.len() {
                if from[i] == usize::MAX && f.tris[i].ok {
                    merged[i] = vals[i];
                    from[i] = k;
                }
            }
        }
        let still = merged.iter().filter(|v| !v.is_finite()).count();
        let peak = band
            .iter()
            .map(|&i| merged[i] as f64)
            .filter(|v| v.is_finite())
            .fold(f64::MIN, f64::max);
        let deep = from.iter().filter(|&&k| k != usize::MAX && k > 0).count();
        println!(
            "  {:<12} {still:>13} {:>8.2}% {peak:>12.2} {:>+9.1}%   ({deep} needed a deeper probe)",
            "shallowest",
            still as f64 / mesh.tris.len() as f64 * 100.0,
            (peak - ANSYS_S1) / ANSYS_S1 * 100.0
        );
    }
}

/// Diagnosis for the elements that read nothing at ANY depth (the fringe the
/// depth ladder above could not recover). Classifies each failure by what
/// actually refused it, so the fix targets the real cause.
#[test]
#[ignore]
fn what_exactly_refuses_the_blank_elements() {
    const LEN: f64 = 60.0;
    let Some((mesh, face_of_tri)) = load_krsh("roundbar.bin") else {
        println!("\n  SKIPPED — roundbar.bin not found.");
        return;
    };
    let s = settings();
    let fixed = tris_where(&mesh, |c| c[0] <= 1e-6);
    let tip = tris_where(&mesh, |c| c[0] >= LEN - 1e-6);
    let h = 0.5;
    let (pg, levels) = pad_for_levels(&VoxelGrid::voxelize(&mesh, h), s.max_levels);
    let bcs = vec![
        BcSpec { kind: BcKind::Fixed, tris: fixed.clone() },
        BcSpec { kind: BcKind::Force([0.0, 50.0, 0.0]), tris: tip.clone() },
    ];
    let asm = assemble(&mesh, &pg, &bcs, None, &s).expect("assemble");
    let u = filasim_core::solve_nodes(&pg, levels, &asm.problem, &s).expect("solve").u;
    let act = active_nodes(&pg);
    let mut o = shell_opts();
    o.rim_shift = 0.0; // classify the raw refusals, before any rescue
    let f = shell_stress(&pg, &u, &act, &mesh.tris, &o);

    // Re-run the stencil test in the open so the refusal can be attributed.
    let (mx, my, mz) = (pg.nx + 1, pg.ny + 1, pg.nz + 1);
    // Returns (outside_lattice, inactive_weighted_nodes).
    let probe = |p: [f64; 3]| -> (bool, usize) {
        let fr = [
            (p[0] - pg.origin[0]) / pg.h,
            (p[1] - pg.origin[1]) / pg.h,
            (p[2] - pg.origin[2]) / pg.h,
        ];
        let m = [mx, my, mz];
        if (0..3).any(|d| fr[d] < -1e-6 || fr[d] > (m[d] - 1) as f64 + 1e-6) {
            return (true, 0);
        }
        let base = [
            (fr[0].floor() as i64).clamp(0, mx as i64 - 2) as usize,
            (fr[1].floor() as i64).clamp(0, my as i64 - 2) as usize,
            (fr[2].floor() as i64).clamp(0, mz as i64 - 2) as usize,
        ];
        let t = [fr[0] - base[0] as f64, fr[1] - base[1] as f64, fr[2] - base[2] as f64];
        let mut bad = 0;
        for oz in 0..2 {
            for oy in 0..2 {
                for ox in 0..2 {
                    let w = (if ox == 1 { t[0] } else { 1.0 - t[0] })
                        * (if oy == 1 { t[1] } else { 1.0 - t[1] })
                        * (if oz == 1 { t[2] } else { 1.0 - t[2] });
                    if w <= 0.0 {
                        continue;
                    }
                    let n = ((base[2] + oz) * my + (base[1] + oy)) * mx + (base[0] + ox);
                    if !act[n] {
                        bad += 1;
                    }
                }
            }
        }
        (false, bad)
    };

    let mut outside = 0usize;
    let mut inactive = 0usize;
    let mut on_bc_face = 0usize;
    let mut faces: std::collections::BTreeMap<u32, usize> = Default::default();
    let bc_tris: std::collections::HashSet<u32> =
        fixed.iter().chain(tip.iter()).copied().collect();
    println!("\n=== who refuses the blank elements (h = {h}) ===");
    println!("  total {} · sliver {} · unsupported {}",
        f.quality.tris_total, f.quality.skipped_sliver, f.quality.skipped_unsupported);
    let mut shown = 0;
    for i in 0..mesh.tris.len() {
        if f.tris[i].ok {
            continue;
        }
        let t = &mesh.tris[i];
        let n = tri_normal(t);
        let (mut out, mut inact) = (false, 0usize);
        for d in [o.depth.0, o.depth.1] {
            let off = d * pg.h;
            for v in 0..3 {
                let p = [
                    t[3 * v] as f64 - off * n[0],
                    t[3 * v + 1] as f64 - off * n[1],
                    t[3 * v + 2] as f64 - off * n[2],
                ];
                let (o_, b) = probe(p);
                out |= o_;
                inact += b;
            }
        }
        if out {
            outside += 1;
        }
        if inact > 0 {
            inactive += 1;
        }
        if bc_tris.contains(&(i as u32)) {
            on_bc_face += 1;
        }
        *faces.entry(face_of_tri[i]).or_default() += 1;
        if shown < 6 {
            let c = centroid(t);
            println!(
                "  tri {i:>6} face {:>2}  centroid ({:>6.2},{:>6.2},{:>6.2})  n ({:>5.2},{:>5.2},{:>5.2})  outside={out} inactive_nodes={inact}",
                face_of_tri[i], c[0], c[1], c[2], n[0], n[1], n[2]
            );
            shown += 1;
        }
    }
    println!("  outside the lattice: {outside} · hit inactive nodes: {inactive} · on a BC face: {on_bc_face}");
    println!("  by CAD face: {faces:?}");
    // Where do they sit relative to the part?
    let mut r_hist = [0usize; 4];
    for i in 0..mesh.tris.len() {
        if f.tris[i].ok {
            continue;
        }
        let c = centroid(&mesh.tris[i]);
        let r = (c[1] * c[1] + c[2] * c[2]).sqrt();
        let k = if c[0] < 0.5 { 0 } else if c[0] > LEN - 0.5 { 1 } else if r > 5.0 { 2 } else { 3 };
        r_hist[k] += 1;
    }
    println!("  at x=0 cap: {} · at x=L cap: {} · big-r barrel: {} · elsewhere: {}",
        r_hist[0], r_hist[1], r_hist[2], r_hist[3]);
}

/// **The sideways nudge: does it recover the rim, and what does it cost?**
///
/// The two questions that decide whether [`RIM_SHIFT`](filasim_core::surfshell::RIM_SHIFT)
/// ships. Coverage is the easy one. The one that matters is whether a reading
/// taken a fraction of a cell along the surface moves a peak that has an
/// external reference — if the fillet number drifts, the nudge is not free and
/// the cap is wrong.
#[test]
#[ignore]
fn a_sideways_nudge_recovers_the_rim_without_moving_the_peak() {
    const LEN: f64 = 60.0;
    const ANSYS_S1: f64 = 108.23; // §7.12 LC2

    let Some((mesh, face_of_tri)) = load_krsh("roundbar.bin") else {
        println!("\n  SKIPPED — roundbar.bin not found.");
        return;
    };
    let fillet_face = (0..*face_of_tri.iter().max().unwrap() + 1)
        .max_by(|&a, &b| {
            let score = |f: u32| -> f64 {
                let t: Vec<usize> =
                    (0..mesh.tris.len()).filter(|&i| face_of_tri[i] == f).collect();
                if t.is_empty() {
                    return f64::MIN;
                }
                let inside = t
                    .iter()
                    .filter(|&&i| (29.9..=31.1).contains(&centroid(&mesh.tris[i])[0]))
                    .count();
                inside as f64 / t.len() as f64 * t.len().min(4000) as f64
            };
            score(a).partial_cmp(&score(b)).unwrap()
        })
        .unwrap();
    let band: Vec<usize> =
        (0..mesh.tris.len()).filter(|&i| face_of_tri[i] == fillet_face).collect();

    let s = settings();
    let fixed = tris_where(&mesh, |c| c[0] <= 1e-6);
    let tip = tris_where(&mesh, |c| c[0] >= LEN - 1e-6);
    println!("\n=== sideways nudge on the rim (real STEP, {} tris) ===", mesh.tris.len());
    println!(
        "  {:>5} {:>10} {:>8} {:>8} {:>9} {:>12} {:>10}",
        "h", "rim_shift", "unread", "shifted", "max used", "fillet peak", "vs ansys"
    );
    for &h in &[1.0f64, 0.5, 0.25] {
        let (pg, levels) = pad_for_levels(&VoxelGrid::voxelize(&mesh, h), s.max_levels);
        let bcs = vec![
            BcSpec { kind: BcKind::Fixed, tris: fixed.clone() },
            BcSpec { kind: BcKind::Force([0.0, 50.0, 0.0]), tris: tip.clone() },
        ];
        let asm = assemble(&mesh, &pg, &bcs, None, &s).expect("assemble");
        let u = filasim_core::solve_nodes(&pg, levels, &asm.problem, &s).expect("solve").u;
        let act = active_nodes(&pg);
        let mut base_peak = f64::NAN;
        for &rs in &[0.0f64, 0.5, 1.0, 2.0] {
            let mut o = shell_opts();
            o.rim_shift = rs;
            let f = shell_stress(&pg, &u, &act, &mesh.tris, &o);
            let vals = f.values("s1", &o);
            let peak = band
                .iter()
                .map(|&i| vals[i] as f64)
                .filter(|v| v.is_finite())
                .fold(f64::MIN, f64::max);
            println!(
                "  {h:>5} {rs:>10.1} {:>8} {:>8} {:>9.2} {peak:>12.2} {:>+9.1}%",
                f.quality.skipped_unsupported,
                f.quality.shifted,
                f.quality.shift_max,
                (peak - ANSYS_S1) / ANSYS_S1 * 100.0
            );
            if rs == 0.0 {
                base_peak = peak;
                assert!(f.quality.shifted == 0, "no shift asked for, none should be used");
                continue;
            }
            // The whole claim, asserted: the rim is recovered in full, nothing
            // wanders past the cap, and the VALIDATED peak elsewhere on the part
            // does not move. A nudge that shifted the fillet reading would mean
            // it is perturbing elements that could already be read.
            assert_eq!(
                f.quality.skipped_unsupported, 0,
                "h={h} rim_shift={rs}: {} elements still unread",
                f.quality.skipped_unsupported
            );
            assert!(f.quality.shift_max <= rs + 1e-9, "shift {} exceeded the cap {rs}", f.quality.shift_max);
            assert!(
                (peak - base_peak).abs() <= 1e-4 * base_peak.abs().max(1.0),
                "h={h} rim_shift={rs}: fillet peak moved {base_peak:.4} -> {peak:.4}"
            );
        }
    }
}

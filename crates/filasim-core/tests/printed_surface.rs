// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 Stefan Hermann (CNC Kitchen) <stefan@cnckitchen.com>

//! Surface read-back on an AS-PRINTED model — skin band around an infill core,
//! which the F3 surface-recovery work never covered: every `surfstress` case is
//! a homogeneous solid, and the one regime where the patch fit had never been
//! measured is the one where it broke.
//!
//! What broke: `recover_surface` replaces each boundary cell by a degree-1 fit
//! over the "clean" cells around it, and "clean" was a purely GEOMETRIC
//! predicate. A printed part has a real MATERIAL step at the skin/infill
//! interface — a wall cell reads ~1/rel(ρ) times its infill neighbour, 17× at
//! 15 % gyroid — so the patch straddled a discontinuity and extrapolated it
//! outward. The painted surface came out in plateaus with hard edges instead of
//! a gradient, with an inflated peak.
//!
//! The fix is `recover_surface_material`: same fit, patch restricted to cells of
//! the same material, and the slope dropped in any direction the patch does not
//! actually span (a printed skin on a flat face is one clean layer thick, which
//! is exactly the degenerate case). This test holds the line on the part that a
//! unit test cannot see — a real solve, read back the way the app reads it.

use filasim_core::eps::material_factor;
use filasim_core::simp::{build_eps, classify_cells, solve_with_eps};
use filasim_core::solve::{active_nodes, NodeProblem, SolveSettings};
use filasim_core::stress::{
    cell_field_cut, cut_normals, recover_surface_material, FieldKind,
};
use filasim_core::{pad_for_levels, VoxelGrid};

const E0: f64 = 2000.0;
const NU: f64 = 0.3;
const BOUNDARY_FLOOR: f64 = 0.15;

/// Production voxelization convention: occupancy from supersampling, solid iff
/// occupancy ≥ `BOUNDARY_FLOOR`, one ring of void padding.
fn voxelize(
    inside: &dyn Fn([f64; 3]) -> bool,
    lo: [f64; 3],
    hi: [f64; 3],
    h: f64,
    ss: usize,
) -> VoxelGrid {
    let pad = 1usize;
    let nx = ((hi[0] - lo[0]) / h).ceil() as usize + 2 * pad;
    let ny = ((hi[1] - lo[1]) / h).ceil() as usize + 2 * pad;
    let nz = ((hi[2] - lo[2]) / h).ceil() as usize + 2 * pad;
    let origin = [
        lo[0] - 0.5 * (((nx - 2 * pad) as f64) * h - (hi[0] - lo[0])) - pad as f64 * h,
        lo[1] - 0.5 * (((ny - 2 * pad) as f64) * h - (hi[1] - lo[1])) - pad as f64 * h,
        lo[2] - 0.5 * (((nz - 2 * pad) as f64) * h - (hi[2] - lo[2])) - pad as f64 * h,
    ];
    let mut scale = vec![0f32; nx * ny * nz];
    for cz in 0..nz {
        for cy in 0..ny {
            for cx in 0..nx {
                let mut n = 0u32;
                for a in 0..ss {
                    for b in 0..ss {
                        for c in 0..ss {
                            let q = [
                                origin[0] + (cx as f64 + (a as f64 + 0.5) / ss as f64) * h,
                                origin[1] + (cy as f64 + (b as f64 + 0.5) / ss as f64) * h,
                                origin[2] + (cz as f64 + (c as f64 + 0.5) / ss as f64) * h,
                            ];
                            if inside(q) {
                                n += 1;
                            }
                        }
                    }
                }
                let occ = n as f64 / (ss * ss * ss) as f64;
                if occ >= BOUNDARY_FLOOR {
                    scale[(cz * ny + cy) * nx + cx] = occ as f32;
                }
            }
        }
    }
    VoxelGrid { nx, ny, nz, h, origin, scale }
}

/// Roughness of the painted surface: the mean relative jump between a surface
/// cell and its four lateral neighbours ON THE SAME FACE, plus the peak of the
/// field. A resolved gradient jumps by O(h·∂σ/∂x / σ) per cell; a patchwork of
/// plateaus jumps by O(1) at every patch edge.
fn face_stats(grid: &VoxelGrid, v: &[f32]) -> (f64, f64) {
    let (nx, ny, nz) = (grid.nx, grid.ny, grid.nz);
    let mut top = vec![usize::MAX; nx * ny];
    for cy in 0..ny {
        for cx in 0..nx {
            for cz in (0..nz).rev() {
                if grid.scale[(cz * ny + cy) * nx + cx] > 0.0 {
                    top[cy * nx + cx] = cz;
                    break;
                }
            }
        }
    }
    let (mut sum, mut n, mut peak) = (0.0, 0usize, 0.0f64);
    for cy in 1..ny - 1 {
        for cx in 1..nx - 1 {
            let cz = top[cy * nx + cx];
            if cz == usize::MAX {
                continue;
            }
            let me = v[(cz * ny + cy) * nx + cx] as f64;
            if !(me.is_finite() && me > 0.0) {
                continue;
            }
            peak = peak.max(me);
            for (dx, dy) in [(1i64, 0i64), (-1, 0), (0, 1), (0, -1)] {
                let (x, y) = ((cx as i64 + dx) as usize, (cy as i64 + dy) as usize);
                // Same face only — a neighbour column topping out at another
                // height is a side wall, where a step is geometry, not noise.
                if top[y * nx + x] != cz {
                    continue;
                }
                let other = v[(cz * ny + y) * nx + x] as f64;
                if !(other.is_finite() && other > 0.0) {
                    continue;
                }
                sum += (me - other).abs() / (0.5 * (me + other));
                n += 1;
            }
        }
    }
    (if n > 0 { sum / n as f64 } else { 0.0 }, peak)
}

/// Plate with a hole in tension, solved SOLID and AS PRINTED, read back through
/// the shipping display chain (material factor → cut decoupling → surface
/// recovery). Recovery has to leave both fields smoother than the raw read-back
/// — the printed one is the case that regressed.
#[test]
fn printed_surface_recovery_is_not_rougher_than_the_raw_read_back() {
    let (hw, t, a) = (30.0f64, 8.0f64, 5.0f64);
    let h = 0.5;
    let inside = move |p: [f64; 3]| -> bool {
        p[0] >= -hw
            && p[0] <= hw
            && p[1] >= -hw
            && p[1] <= hw
            && p[2] >= 0.0
            && p[2] <= t
            && (p[0] * p[0] + p[1] * p[1]) >= a * a
    };
    let grid = voxelize(&inside, [-hw, -hw, 0.0], [hw, hw, t], h, 4);
    let settings =
        SolveSettings { e0: E0, nu: NU, tol: 1e-7, max_iter: 1500, ..Default::default() };
    let (pg, levels) = pad_for_levels(&grid, settings.max_levels);

    let (mx, my, mz) = (pg.nx + 1, pg.ny + 1, pg.nz + 1);
    let active = active_nodes(&pg);
    let mut np = NodeProblem::default();
    let mut load = Vec::new();
    for n in 0..mx * my * mz {
        if !active[n] {
            continue;
        }
        let x = pg.origin[0] + (n % mx) as f64 * pg.h;
        if x <= -hw + 0.5 * pg.h {
            np.fixed.push(n as u32);
        } else if x >= hw - 0.5 * pg.h {
            load.push(n);
        }
    }
    let inv = 1.0 * (2.0 * hw) * t / load.len() as f64;
    for n in load {
        np.forces.push((n as u32, [inv, 0.0, 0.0]));
    }

    let cut = cut_normals(&pg);
    // Same chain, material-blind — the pre-fix behaviour, kept as the control
    // so the test shows what it is guarding against instead of asserting into
    // the void.
    let blind = |eps: &[f32], sol: &filasim_core::solve::Solution| -> (f64, f64) {
        let factor = material_factor(&pg, eps);
        let raw = cell_field_cut(
            &pg, &sol.u, E0, NU, &factor, None, [0.0; 3], FieldKind::VonMises, Some(&cut),
        );
        face_stats(&pg, &recover_surface_material(&pg, &raw, None))
    };
    let report = |label: &str, eps: Vec<f32>| -> (f64, f64, f64, f64, f64, f64) {
        let (sol, _) = solve_with_eps(&pg, levels, &np, &settings, eps.clone()).unwrap();
        assert!(sol.converged, "{label} converged");
        let factor = material_factor(&pg, &eps);
        let raw = cell_field_cut(
            &pg, &sol.u, E0, NU, &factor, None, [0.0; 3], FieldKind::VonMises, Some(&cut),
        );
        let rec = recover_surface_material(&pg, &raw, Some(&factor));
        let (r0, p0) = face_stats(&pg, &raw);
        let (r1, p1) = face_stats(&pg, &rec);
        let (rb, pb) = blind(&eps, &sol);
        println!(
            "{label:<18} raw: rough {r0:.4} peak {p0:.3} | recovered: {r1:.4} peak {p1:.3} \
             | material-blind: {rb:.4} peak {pb:.3}"
        );
        (r0, r1, p0, p1, rb, pb)
    };

    // Solid — eps is the occupancy, which is what every surfstress case measures.
    let (solid_raw, solid_rec, solid_peak, solid_rec_peak, blind_rough, blind_peak) =
        report("solid", pg.scale.clone());
    assert!(solid_rec <= solid_raw, "recovery smooths the solid surface");
    assert!(solid_rec_peak <= solid_peak, "and does not inflate its peak");
    // A homogeneous field has one material, so the gate can change nothing:
    // every result that predates it must come back untouched.
    assert!(
        (solid_rec - blind_rough).abs() < 1e-12 && (solid_rec_peak - blind_peak).abs() < 1e-9,
        "the material gate is a no-op on a solid part ({solid_rec} vs {blind_rough})"
    );

    // As printed: 1 mm wall/top/bottom (2 cells at h = 0.5) around 15 % infill
    // through the calibrated power law — the case that came out patchy.
    let split = classify_cells(&pg, 1.0, 1.0, 1.0, false);
    let x = vec![0.15f64; split.design.len()];
    let printed = build_eps(&pg, &split.skin, &split.design, &split.skin_frac, &x, 1.5, 1.0);
    let (p_raw, p_rec, peak_raw, peak_rec, p_blind, peak_blind) =
        report("as printed (15 %)", printed);
    assert!(
        p_rec <= p_raw,
        "recovery must not roughen the as-printed surface ({p_rec:.4} vs raw {p_raw:.4})"
    );
    // The recovered peak is an ESTIMATE and the raw one the conservative bound
    // (`stress::SurfaceBand`); a recovery that lands ABOVE the bound is the
    // extrapolated-material-step failure, not a recovery.
    assert!(
        peak_rec <= peak_raw,
        "recovered peak {peak_rec:.3} must not exceed the raw bound {peak_raw:.3}"
    );
    // What the gate is worth here, so a future change that quietly removes it
    // fails loudly: material-blind, the same chain overshoots the bound.
    assert!(
        peak_blind > peak_raw && p_blind > p_rec,
        "the material-blind control must be the worse read-back          (peak {peak_blind:.3} vs bound {peak_raw:.3}, roughness {p_blind:.4} vs {p_rec:.4})"
    );
    // And the reason the recovered field does not PAINT by default (case 7.14
    // (b)): a degree-1 fit cannot see the curvature of a concentration, so it
    // reads the peak low. Pinned as a fact about the method, not a target —
    // if a future recovery closes this gap it should paint again, and this
    // assertion is where that decision gets revisited.
    assert!(
        peak_rec < 0.95 * peak_raw,
        "recovery is expected to read the printed peak LOW ({peak_rec:.3} vs raw {peak_raw:.3});          if it no longer does, re-open whether it should be the painted default"
    );
}

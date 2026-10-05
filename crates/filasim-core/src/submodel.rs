// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 Stefan Hermann (CNC Kitchen) <stefan@cnckitchen.com>

//! Local refinement — voxel submodeling around a picked point (DESIGN §27).
//!
//! The production cell size is set by the print, not by stress accuracy: at 1–2
//! cells per feature radius a fillet peak reads 25–47 % low. This module
//! re-voxelizes a BOX around one point at h/2, h/4 or h/8, drives it with the
//! global solution's displacements interpolated onto its ARTIFICIAL cut faces
//! only, solves, and reads the peak back through the same chain as the global.
//!
//! Two runs per refinement (§27 dec. 5), because a sub-cell can take its
//! material two ways and they answer different questions:
//!
//! * [`SubMaterial::Inherit`] — copy the parent global cell's material. Same
//!   physical model, finer mesh, and crucially the material at the cut faces is
//!   the material the driver was computed with, so the driving data is
//!   consistent. This run isolates pure resolution.
//! * [`SubMaterial::Rederive`] — rebuild the skin band on the sub grid, so a
//!   wall that was one smeared `skin_frac` cell becomes several resolved cells
//!   of real solid. The headline number, because that is the stress in the part
//!   as printed — at the price of differing from the driver at the cut faces,
//!   which is what [`Diagnostics::face_stress`] exists to catch.
//!
//! On a solid (unprinted) model the two are identical and the caller runs one.
//!
//! The pitfalls this module encodes, all of which already bit in
//! `tests/surfstress.rs`: only artificial faces may be driven (constraining the
//! part's own free surface silently changes the geometry); an applied load
//! inside the box must be RE-APPLIED and area-scaled, never replaced by
//! displacement data; and the peak may not be read from the cells the penalty
//! springs and re-applied supports pollute.

use crate::attach::{assemble, BcKind, BcSpec, BodyLoad};
use crate::eps::{material_factor, EpsField};
use crate::mesh::TriMesh;
use crate::solve::{active_nodes, pad_for_levels, SolveSettings, Solution};
use crate::stress::{cell_field_cut, FieldKind};
use crate::ti::TiRatios;
use crate::voxel::VoxelGrid;

/// Penalty stiffness of a driven cut-face DOF, mirroring `attach::SPRING_FACTOR`
/// so a driven face behaves exactly like every other penalty support here.
const SPRING_FACTOR: f64 = 300.0;

/// Sub-cells excluded from scoring around every driven face (§27 dec. 12). The
/// penalty springs make the first ring or two of cells report their own
/// boundary artifact; without this the refinement reliably "finds" it.
pub const DRIVEN_EXCL_CELLS: usize = 2;

/// Warn when the scored peak sits this close to a driven face — the
/// concentration may extend past the box (§27 dec. 3's guard, since the box is
/// centred exactly where the user clicked rather than snapped to the peak).
pub const PEAK_NEAR_FACE_CELLS: usize = 3;

/// Relative cut-face stress disagreement above which the reading is demoted to
/// provisional and the card leads with "enlarge the box" (§27 dec. 14).
pub const FACE_DISAGREE: f64 = 0.15;

/// The sub solve runs tighter than the display solve: the driving springs put
/// `k·u_d` forces on the RHS, which are orders of magnitude above the force the
/// boundary actually transmits and therefore set the residual scale. These are
/// the values case 7.13 was measured at.
const SUB_TOL: f64 = 1e-8;
const SUB_MAX_ITER: usize = 3000;

/// How a sub-cell gets its material (§27 dec. 5).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SubMaterial {
    /// Copy the parent global cell's material, occupancy-corrected.
    Inherit,
    /// Rebuild the skin band and infill weights on the sub grid.
    Rederive,
}

/// The print structure the [`SubMaterial::Rederive`] run rebuilds. `None` on a
/// solid (CAD-ideal) result, where the two runs coincide.
#[derive(Clone, Debug)]
pub struct PrintedSpec {
    /// Perimeters × line width (mm).
    pub wall_mm: f64,
    /// Top/bottom shell thickness (mm).
    pub tb_mm: f64,
    /// Interior infill fraction (0..1).
    pub infill: f64,
    pub exponent: f64,
    pub coeff: f64,
    pub composite_skin: bool,
    /// Transverse-isotropic infill tensor (DESIGN §22), when the solve ran
    /// anisotropic.
    pub ti: Option<TiRatios>,
}

/// What the caller asks for. `global` is the PADDED grid the solution lives on.
pub struct RefineRequest<'a> {
    pub mesh: &'a TriMesh,
    pub global: &'a VoxelGrid,
    /// Global nodal displacements on the padded node grid.
    pub u_global: &'a [f32],
    /// Per-cell TOTAL material share the global solve used; `None` = a plain
    /// solid solve (`grid.scale`).
    pub eps_global: Option<&'a [f32]>,
    pub bcs: &'a [BcSpec],
    pub settings: &'a SolveSettings,
    /// Body acceleration (mm/s²) and bulk density (tonne/mm³) — DESIGN §16.
    pub accel: [f64; 3],
    pub density: f64,
    pub printed: Option<PrintedSpec>,
    /// The clicked point, in world mm. The box centres on the cell holding it.
    pub center: [f64; 3],
    /// Box half-width in GLOBAL cells.
    pub half_cells: usize,
    /// Refinement factor: 2, 4 or 8 (h_sub = h_global / refine).
    pub refine: usize,
    /// Hard ceiling on sub cells per run; over it the request is refused with
    /// the count so the UI can name the two fixes.
    pub cell_cap: usize,
}

/// The box, decided before anything expensive happens so the UI can price it.
#[derive(Clone, Copy, Debug)]
pub struct BoxPlan {
    pub lo: [f64; 3],
    pub hi: [f64; 3],
    /// Sub cell size (mm).
    pub h: f64,
    /// Cells the sub grid will hold (before multigrid padding).
    pub cells: usize,
    pub nx: usize,
    pub ny: usize,
    pub nz: usize,
    /// Which of the six box faces are ARTIFICIAL cuts — `[-x, +x, -y, +y, -z,
    /// +z]`, the order [`crate::simp::OpenFaces`] uses. A face that ran into the
    /// analysis grid's own boundary is not a cut: the part ends there (in −z it
    /// is the build plate, where `voxelize` snaps the part's bottom face), so it
    /// keeps its walls and its bottom shells, and nothing is driven across it.
    pub open: [bool; 6],
}

#[derive(Debug)]
pub enum RefineError {
    /// The clicked point is not inside the analysis grid.
    OutsideGrid,
    /// The box holds no material.
    Empty,
    /// Over the cell cap: (estimated cells, cap).
    TooBig(usize, usize),
    /// The box is not held: no artificial cut face carries data AND no support
    /// was re-applied inside it, so the sub problem floats.
    Unheld,
    /// A rigid mount or remote point mass reaches into the box (§27 dec. 9) —
    /// both are global objects and cannot be condensed per box.
    GlobalBc(&'static str),
    /// A moment load is only partly inside the box: a couple cannot be
    /// area-scaled onto a fragment of its own patch.
    PartialMoment,
    Attach(String),
    Solve(String),
}

impl std::fmt::Display for RefineError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::OutsideGrid => write!(f, "that point is not inside the analysis grid"),
            Self::Empty => write!(f, "the refinement box holds no material"),
            Self::TooBig(n, cap) => write!(
                f,
                "estimated {n} cells — over the {cap} limit. Drop a refinement tier or shrink the box."
            ),
            Self::Unheld => write!(
                f,
                "the box has no artificial cut face and no support inside it — nothing holds it"
            ),
            Self::GlobalBc(k) => write!(
                f,
                "the box touches a {k}, which is modelled across the whole part and cannot be refined locally — move the box or refine elsewhere"
            ),
            Self::PartialMoment => write!(
                f,
                "a moment load is only partly inside the box — enlarge the box to contain its whole surface, or refine elsewhere"
            ),
            Self::Attach(e) => write!(f, "{e}"),
            Self::Solve(e) => write!(f, "{e}"),
        }
    }
}

impl std::error::Error for RefineError {}

/// One solved run (one [`SubMaterial`] mode).
pub struct RefineRun {
    pub mode: SubMaterial,
    /// Padded sub grid the solution lives on.
    pub grid: VoxelGrid,
    pub levels: usize,
    pub u: Vec<f32>,
    /// Per-cell TOTAL material share this run solved with.
    pub eps: Vec<f32>,
    /// Infill share + tensor, `Some` only for a TI re-derive run.
    pub ti: Option<(Vec<f32>, TiRatios)>,
    /// Cells allowed to BE the peak (§27 dec. 12).
    pub score: Vec<bool>,
    /// The driven-face shell alone (without the BC singularity zone) — so a
    /// caller can tell "the peak sits near a box face, the concentration may
    /// extend outside it" from "the peak sits near a support".
    pub face_shell: Vec<bool>,
    /// Cells inside the wall/skin band — the peak's provenance (§27 dec. 7).
    pub skin: Vec<bool>,
    pub iterations: usize,
    pub converged: bool,
    pub diag: Diagnostics,
}

/// The two checks that say whether the reading may be believed.
#[derive(Clone, Copy, Debug, Default)]
pub struct Diagnostics {
    /// Driven cut-face nodes that received data.
    pub driven_nodes: usize,
    /// Cut-face nodes skipped because the global field had no active support
    /// there (the box reaches outside the driver's material).
    pub undriven_nodes: usize,
    /// §27 dec. 13: `max|u_sub − u_driver|` over driven nodes, relative to the
    /// largest driving displacement. The driver landed when this is ~0.
    pub driver_slip: f64,
    /// §27 dec. 14: relative stress disagreement in the one-cell shell just
    /// inside the driven faces, submodel vs interpolated global.
    pub face_stress: f64,
    /// Sub cells the face shell + BC singularity exclusion removed.
    pub excluded_cells: usize,
    pub scored_cells: usize,
}

impl Diagnostics {
    /// Is the box too small / the driver inconsistent (§27 dec. 14)?
    pub fn face_ok(&self) -> bool {
        self.face_stress <= FACE_DISAGREE
    }
}

/// Plan the box WITHOUT touching the mesh, so the UI can show a live cell
/// estimate and refuse over the cap before anything is voxelized.
pub fn plan(
    global: &VoxelGrid,
    center: [f64; 3],
    half_cells: usize,
    refine: usize,
) -> Result<BoxPlan, RefineError> {
    let refine = refine.max(1);
    let h = global.h / refine as f64;
    // The cell holding the click. Snapping the box to GLOBAL cell boundaries is
    // what makes every sub-cell nest inside exactly one parent cell, which the
    // inherit mapping and the driver interpolation both rely on.
    // A point on a face lying EXACTLY on the grid's last node plane (a part
    // extent that is a whole multiple of h) indexes to cell n; one a float
    // hair below the origin to −1. Both are on the grid's own boundary, not
    // outside it, so they take the boundary cell (DESIGN §28 dec. 11 — the
    // probe used to refuse them with `OutsideGrid`).
    let idx = |d: usize, n: usize| -> Option<i64> {
        let x = (center[d] - global.origin[d]) / global.h;
        let i = if x >= n as f64 && x <= n as f64 + 1e-6 {
            n as i64 - 1
        } else if (-1e-6..0.0).contains(&x) {
            0
        } else {
            x.floor() as i64
        };
        (i >= 0 && i < n as i64).then_some(i)
    };
    let (cx, cy, cz) = (
        idx(0, global.nx).ok_or(RefineError::OutsideGrid)?,
        idx(1, global.ny).ok_or(RefineError::OutsideGrid)?,
        idx(2, global.nz).ok_or(RefineError::OutsideGrid)?,
    );
    let half = half_cells.max(1) as i64;
    let span = |c: i64, n: usize| -> (i64, i64) {
        ((c - half).max(0), (c + half + 1).min(n as i64))
    };
    let (x0, x1) = span(cx, global.nx);
    let (y0, y1) = span(cy, global.ny);
    let (z0, z1) = span(cz, global.nz);
    let w = |a: i64, b: i64| ((b - a) as usize) * refine;
    let (nx, ny, nz) = (w(x0, x1), w(y0, y1), w(z0, z1));
    let at = |i: i64, d: usize| global.origin[d] + i as f64 * global.h;
    Ok(BoxPlan {
        lo: [at(x0, 0), at(y0, 1), at(z0, 2)],
        hi: [at(x1, 0), at(y1, 1), at(z1, 2)],
        h,
        cells: nx * ny * nz,
        nx,
        ny,
        nz,
        // A face the `span` clamp pushed onto the analysis grid's boundary is
        // the end of the analysis domain, not a cut through the part.
        open: [
            x0 > 0,
            x1 < global.nx as i64,
            y0 > 0,
            y1 < global.ny as i64,
            z0 > 0,
            z1 < global.nz as i64,
        ],
    })
}

/// Node world position on a (padded) grid.
#[inline]
fn node_pos(g: &VoxelGrid, n: usize) -> [f64; 3] {
    let (mx, my) = (g.nx + 1, g.ny + 1);
    let (x, y, z) = (n % mx, (n / mx) % my, n / (mx * my));
    [
        g.origin[0] + x as f64 * g.h,
        g.origin[1] + y as f64 * g.h,
        g.origin[2] + z as f64 * g.h,
    ]
}

/// Cell index holding a world point, or `None` outside the grid.
#[inline]
fn cell_at(g: &VoxelGrid, p: [f64; 3]) -> Option<usize> {
    let i = |d: usize, n: usize| -> Option<usize> {
        let f = ((p[d] - g.origin[d]) / g.h).floor();
        (f >= 0.0 && (f as i64) < n as i64).then_some(f as usize)
    };
    let (cx, cy, cz) = (i(0, g.nx)?, i(1, g.ny)?, i(2, g.nz)?);
    Some(g.cell_index(cx, cy, cz))
}

/// Densest material factor among the parent cells around `p` — the fallback
/// when the sub-cell's own parent is void. Returns 1.0 (fully dense) when the
/// whole neighbourhood is void, which is the honest reading for a fine cell the
/// coarse mesh never saw.
fn nearest_material(g: &VoxelGrid, mat: &[f32], p: [f64; 3]) -> f64 {
    let base = |d: usize| ((p[d] - g.origin[d]) / g.h).floor() as i64;
    let (bx, by, bz) = (base(0), base(1), base(2));
    let mut best = 0f64;
    for dz in -1i64..=1 {
        for dy in -1i64..=1 {
            for dx in -1i64..=1 {
                let (x, y, z) = (bx + dx, by + dy, bz + dz);
                if x < 0 || y < 0 || z < 0 {
                    continue;
                }
                let (x, y, z) = (x as usize, y as usize, z as usize);
                if x >= g.nx || y >= g.ny || z >= g.nz {
                    continue;
                }
                let ci = g.cell_index(x, y, z);
                if g.scale[ci] > 0.0 {
                    best = best.max(mat[ci] as f64);
                }
            }
        }
    }
    if best > 0.0 {
        best
    } else {
        1.0
    }
}

/// Trilinear sample of a nodal vector field, SKIPPING inactive nodes and
/// renormalising by the accumulated weight — the weighting validated in
/// `SurfaceStress::sigma`. Returns `None` when no active node supports the
/// point (the box reaches past the driver's material there).
pub fn sample_u(
    g: &VoxelGrid,
    u: &[f32],
    active: &[bool],
    p: [f64; 3],
) -> Option<[f64; 3]> {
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
    let (mut acc, mut wsum) = ([0f64; 3], 0f64);
    for oz in 0..2 {
        for oy in 0..2 {
            for ox in 0..2 {
                let n = ((base[2] + oz) * my + (base[1] + oy)) * mx + (base[0] + ox);
                let w = (if ox == 1 { t[0] } else { 1.0 - t[0] })
                    * (if oy == 1 { t[1] } else { 1.0 - t[1] })
                    * (if oz == 1 { t[2] } else { 1.0 - t[2] });
                if w <= 0.0 || !active[n] {
                    continue;
                }
                for c in 0..3 {
                    acc[c] += w * u[3 * n + c] as f64;
                }
                wsum += w;
            }
        }
    }
    (wsum > 1e-12).then(|| [acc[0] / wsum, acc[1] / wsum, acc[2] / wsum])
}

/// Is the box face `(axis, upper)` an ARTIFICIAL cut at this node — i.e. does
/// the part continue past it — or is it the part's own free surface?
///
/// Constraining a free surface would silently change the geometry (the pitfall
/// that bit twice in Tier 7), so the test errs toward "free": material must be
/// found immediately outside for the node to be driven.
fn continues_outside(
    global: &VoxelGrid,
    p: [f64; 3],
    axis: usize,
    upper: bool,
) -> bool {
    let step = if upper { 0.5 } else { -0.5 } * global.h;
    // Four probes across the face cell, so a node sitting on a global cell
    // corner is not decided by which side `floor` happens to land on.
    let (a, b) = ((axis + 1) % 3, (axis + 2) % 3);
    for &da in &[-0.25, 0.25] {
        for &db in &[-0.25, 0.25] {
            let mut q = p;
            q[axis] += step;
            q[a] += da * global.h;
            q[b] += db * global.h;
            if let Some(ci) = cell_at(global, q) {
                if global.scale[ci] > 0.0 {
                    return true;
                }
            }
        }
    }
    false
}

/// Per-BC in-box triangle selection and load scaling (§27 dec. 9).
///
/// Pressure is per-area and needs no scaling; a total force (or bearing load)
/// spread over a partial patch must be scaled by the patch's in-box AREA share,
/// or the box silently carries the whole load on a fragment of its surface. A
/// moment cannot be split at all — the couple is defined about its own patch
/// centroid — so a partly-contained one is refused.
fn clip_bcs(
    mesh: &TriMesh,
    bcs: &[BcSpec],
    plan: &BoxPlan,
) -> Result<Vec<BcSpec>, RefineError> {
    let inside = |p: [f64; 3]| -> bool {
        (0..3).all(|d| p[d] >= plan.lo[d] - 1e-9 && p[d] <= plan.hi[d] + 1e-9)
    };
    let mut out = Vec::new();
    for bc in bcs {
        let (mut area_in, mut area_all) = (0f64, 0f64);
        let mut tris = Vec::new();
        for &t in &bc.tris {
            let (c, a) = tri_centroid_area(mesh, t);
            area_all += a;
            if inside(c) {
                area_in += a;
                tris.push(t);
            }
        }
        if tris.is_empty() {
            continue;
        }
        match &bc.kind {
            BcKind::Mass { rigid, .. } => {
                return Err(RefineError::GlobalBc(if *rigid {
                    "rigid mount"
                } else {
                    "remote point mass"
                }))
            }
            _ => {}
        }
        let share = if area_all > 0.0 { (area_in / area_all).clamp(0.0, 1.0) } else { 1.0 };
        let scale3 = |v: &[f64; 3]| [v[0] * share, v[1] * share, v[2] * share];
        let kind = match &bc.kind {
            BcKind::Force(f) => BcKind::Force(scale3(f)),
            BcKind::Bearing(f) => BcKind::Bearing(scale3(f)),
            BcKind::Moment(m) => {
                if share < 1.0 - 1e-6 {
                    return Err(RefineError::PartialMoment);
                }
                BcKind::Moment(*m)
            }
            // Pressure is per unit area; supports are per node. Both re-apply
            // to the contained fragment unchanged.
            k => k.clone(),
        };
        out.push(BcSpec { kind, tris });
    }
    Ok(out)
}

fn tri_centroid_area(mesh: &TriMesh, t: u32) -> ([f64; 3], f64) {
    let tri = &mesh.tris[t as usize];
    let v = |k: usize| -> [f64; 3] {
        [tri[3 * k] as f64, tri[3 * k + 1] as f64, tri[3 * k + 2] as f64]
    };
    let (p0, p1, p2) = (v(0), v(1), v(2));
    let e1 = [p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]];
    let e2 = [p2[0] - p0[0], p2[1] - p0[1], p2[2] - p0[2]];
    let n = [
        e1[1] * e2[2] - e1[2] * e2[1],
        e1[2] * e2[0] - e1[0] * e2[2],
        e1[0] * e2[1] - e1[1] * e2[0],
    ];
    (
        [
            (p0[0] + p1[0] + p2[0]) / 3.0,
            (p0[1] + p1[1] + p2[1]) / 3.0,
            (p0[2] + p1[2] + p2[2]) / 3.0,
        ],
        0.5 * (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt(),
    )
}

/// Build the sub grid once; both runs share it (only the material differs).
///
/// Returns `(box grid, padded grid, levels)`. The unpadded BOX grid is kept
/// because it is the only one whose extent is the box: multigrid padding
/// appends void cells on the high side, and the printed-structure classifier
/// reads those as the part ending there (see [`crate::simp::classify_cells_open`]).
/// Everything else — assembly, the driver, the solve, the read-back — runs on
/// the padded grid.
pub fn build_grid(
    mesh: &TriMesh,
    plan: &BoxPlan,
    max_levels: usize,
    cell_cap: usize,
) -> Result<(VoxelGrid, VoxelGrid, usize), RefineError> {
    if plan.cells > cell_cap {
        return Err(RefineError::TooBig(plan.cells, cell_cap));
    }
    let g = VoxelGrid::voxelize_in_box(mesh, plan.h, plan.lo, plan.hi);
    if g.solid_count() == 0 {
        return Err(RefineError::Empty);
    }
    let (padded, levels) = pad_for_levels(&g, max_levels);
    Ok((g, padded, levels))
}

/// Scatter a per-cell field from the box grid onto the padded grid (padding is
/// void, so it keeps `fill`). Row-wise, mirroring `pad_for_levels` itself.
fn expand<T: Copy>(vals: &[T], raw: &VoxelGrid, pad: &VoxelGrid, fill: T) -> Vec<T> {
    let mut out = vec![fill; pad.cell_count()];
    for cz in 0..raw.nz {
        for cy in 0..raw.ny {
            let src = (cz * raw.ny + cy) * raw.nx;
            let dst = (cz * pad.ny + cy) * pad.nx;
            out[dst..dst + raw.nx].copy_from_slice(&vals[src..src + raw.nx]);
        }
    }
    out
}

/// The printed structure of the box, classified on the box grid with its real
/// cut faces — the one thing that must not see the multigrid padding.
fn classify_box(raw: &VoxelGrid, plan: &BoxPlan, p: &PrintedSpec) -> crate::simp::SkinSplit {
    crate::simp::classify_cells_open(raw, p.wall_mm, p.tb_mm, p.tb_mm, p.composite_skin, plan.open)
}

/// Sub-cell material for one mode (§27 dec. 5). Returns the TOTAL material
/// share, the optional TI infill share, and the skin mask for peak provenance.
fn build_material(
    mode: SubMaterial,
    raw: &VoxelGrid,
    sub: &VoxelGrid,
    plan: &BoxPlan,
    req: &RefineRequest,
) -> (Vec<f32>, Option<(Vec<f32>, TiRatios)>, Vec<bool>) {
    let n = sub.cell_count();
    match (mode, &req.printed) {
        (SubMaterial::Rederive, Some(p)) => {
            // On the BOX grid, with only the genuinely artificial faces open —
            // the classifier must neither grow a skin across a cut face nor
            // delete the part's real walls and shells where the box ran into
            // the end of the analysis domain (see `simp::classify_cells_open`).
            let split = classify_box(raw, plan, p);
            let x = vec![p.infill; split.design.len()];
            let mut skin = vec![false; raw.cell_count()];
            for &c in &split.skin {
                skin[c as usize] = true;
            }
            for (k, &c) in split.design.iter().enumerate() {
                if split.skin_frac[k] >= 0.5 {
                    skin[c as usize] = true;
                }
            }
            let skin = expand(&skin, raw, sub, false);
            match p.ti {
                Some(r) => {
                    let (s, i) = crate::eps::build_eps_ti(
                        raw,
                        &split.skin,
                        &split.design,
                        &split.skin_frac,
                        &x,
                        p.exponent,
                        p.coeff,
                    );
                    let total: Vec<f32> = s.iter().zip(&i).map(|(a, b)| a + b).collect();
                    (expand(&total, raw, sub, 0.0), Some((expand(&i, raw, sub, 0.0), r)), skin)
                }
                None => (
                    expand(
                        &crate::eps::build_eps(
                            raw,
                            &split.skin,
                            &split.design,
                            &split.skin_frac,
                            &x,
                            p.exponent,
                            p.coeff,
                        ),
                        raw,
                        sub,
                        0.0,
                    ),
                    None,
                    skin,
                ),
            }
        }
        _ => {
            // Inherit: strip the PARENT's occupancy back out (that is exactly
            // `material_factor`) and re-apply the sub-cell's own. Copying eps
            // verbatim would double-count the coarse cell's cut fraction.
            let owned;
            let eps_g: &[f32] = match req.eps_global {
                Some(e) if e.len() == req.global.cell_count() => e,
                _ => {
                    owned = req.global.scale.clone();
                    &owned
                }
            };
            let mat = material_factor(req.global, eps_g);
            let mut out = vec![0f32; n];
            let mut skin = vec![false; n];
            for ci in 0..n {
                let occ = sub.scale[ci];
                if occ <= 0.0 {
                    continue;
                }
                let (cx, cy, cz) =
                    (ci % sub.nx, (ci / sub.nx) % sub.ny, ci / (sub.nx * sub.ny));
                let p = [
                    sub.origin[0] + (cx as f64 + 0.5) * sub.h,
                    sub.origin[1] + (cy as f64 + 0.5) * sub.h,
                    sub.origin[2] + (cz as f64 + 0.5) * sub.h,
                ];
                // The fine grid SEES MATERIAL THE COARSE GRID DROPPED — a
                // sub-cell at the surface can be solid while its parent fell
                // below `BOUNDARY_FLOOR` and was voided. That is a large part
                // of why refinement helps, so it must not be mapped to eps = 0:
                // the solver would read those nodes as inactive and pin them to
                // zero, and the driven face would silently stop moving
                // (measured: driver slip 0.99 on the Ansys bar). Fall back to
                // the densest parent in the 3×3×3 neighbourhood, then to fully
                // dense — a sub-cell the coarse mesh could not see is at the
                // surface, which is solid wall on any printed part.
                let m = cell_at(req.global, p)
                    .filter(|&pi| req.global.scale[pi] > 0.0)
                    .map(|pi| mat[pi] as f64)
                    .unwrap_or_else(|| nearest_material(req.global, &mat, p));
                out[ci] = (m as f32) * occ;
                // The parent is "skin" when it is (near) fully dense material.
                skin[ci] = m >= 0.95;
            }
            (out, None, skin)
        }
    }
}

/// Solve one run. `raw` is the box grid, `sub` the padded one both runs share.
#[allow(clippy::too_many_arguments)]
fn run_mode(
    mode: SubMaterial,
    req: &RefineRequest,
    plan: &BoxPlan,
    raw: &VoxelGrid,
    sub: &VoxelGrid,
    levels: usize,
    sub_bcs: &[BcSpec],
    act_g: &[bool],
    want_face_diag: bool,
) -> Result<RefineRun, RefineError> {
    let (eps, ti, skin) = build_material(mode, raw, sub, plan, req);
    let mut vfrac_owned = Vec::new();
    let body = if req.accel != [0.0; 3] {
        // Self-weight at the sub scale: the mass field is the material volume
        // fraction, which for both modes is the eps of a fully dense cell —
        // rebuilt here rather than reused from eps (stiffness ≠ mass under the
        // infill power law).
        vfrac_owned = match (mode, &req.printed) {
            (SubMaterial::Rederive, Some(p)) => {
                let split = classify_box(raw, plan, p);
                let x = vec![p.infill; split.design.len()];
                let v = crate::eps::build_vfrac(raw, &split.design, &split.skin_frac, &x);
                expand(&v, raw, sub, 0.0)
            }
            _ => sub.scale.clone(),
        };
        Some(BodyLoad { accel: req.accel, density: req.density, vfrac: &vfrac_owned })
    } else {
        None
    };
    let asm = assemble(req.mesh, sub, sub_bcs, body, req.settings)
        .map_err(|e| RefineError::Attach(e.to_string()))?;
    let mut np = asm.problem;

    // ---- the driver: artificial cut faces only (§27 dec. 8) ----
    let act_s = active_nodes(sub);
    let k = SPRING_FACTOR * req.settings.e0 * sub.h;
    let mut diag = Diagnostics::default();
    let mut driven: Vec<(usize, [f64; 3])> = Vec::new();
    let (mx, my, mz) = (sub.nx + 1, sub.ny + 1, sub.nz + 1);
    let eps_pos = 1e-9 * plan.h.max(1.0);
    for n in 0..mx * my * mz {
        if !act_s[n] {
            continue;
        }
        let p = node_pos(sub, n);
        let mut artificial = false;
        for d in 0..3 {
            if (p[d] - plan.lo[d]).abs() <= eps_pos {
                artificial |= continues_outside(req.global, p, d, false);
            }
            if (p[d] - plan.hi[d]).abs() <= eps_pos {
                artificial |= continues_outside(req.global, p, d, true);
            }
        }
        if !artificial {
            continue;
        }
        let Some(ud) = sample_u(req.global, req.u_global, act_g, p) else {
            diag.undriven_nodes += 1;
            continue;
        };
        for d in 0..3 {
            let mut dir = [0f64; 3];
            dir[d] = 1.0;
            np.springs.push((n as u32, dir, k));
            if ud[d] != 0.0 {
                let mut f = [0f64; 3];
                f[d] = k * ud[d]; // penalty force ⇒ the DOF settles at ud[d]
                np.forces.push((n as u32, f));
            }
        }
        // Deliberately NOT `NodeProblem::prescribed`. That field rescales the
        // convergence test by ‖b − K·u_lift‖, which is right for a support
        // making a small localized motion and catastrophically wrong here: the
        // lift is non-zero only on the box surface, so `K·u_lift` is the force
        // needed to hold the whole interior at zero while the boundary moves —
        // a huge reference norm, against which the solve "converges" in ~20
        // iterations with the interior barely displaced (measured: driver slip
        // 0.99 instead of 3e-3). The plain ‖b‖ scale plus the tight `SUB_TOL`
        // is what case 7.13 was validated with.
        driven.push((n, ud));
        diag.driven_nodes += 1;
    }
    if driven.is_empty() && np.fixed.is_empty() && np.springs.is_empty() {
        return Err(RefineError::Unheld);
    }

    // ---- solve ----
    let settings = SolveSettings {
        ti: req.printed.as_ref().and_then(|p| p.ti).filter(|_| ti.is_some()),
        tol: SUB_TOL,
        max_iter: SUB_MAX_ITER,
        ..*req.settings
    };
    let eps_field = match &ti {
        Some((i, _)) => EpsField::ti(
            eps.iter().zip(i).map(|(t, x)| (t - x).max(0.0)).collect(),
            i.clone(),
        ),
        None => eps.clone().into(),
    };
    let (sol, _c) = crate::simp::solve_with_eps_cached(
        &mut None,
        sub,
        levels,
        &np,
        &settings,
        eps_field,
    )
    .map_err(|e| RefineError::Solve(e.to_string()))?;

    // ---- diagnostics ----
    let mut slip = 0f64;
    let mut umax = 0f64;
    for &(n, ud) in &driven {
        for d in 0..3 {
            slip = slip.max((sol.u[3 * n + d] as f64 - ud[d]).abs());
            umax = umax.max(ud[d].abs());
        }
    }
    diag.driver_slip = if umax > 1e-12 { slip / umax } else { 0.0 };

    let (score, face_shell) = score_mask(sub, &driven, req, sub_bcs, &mut diag);
    if want_face_diag {
        diag.face_stress = face_agreement(sub, &sol, &eps, &ti, req, &driven);
    }

    Ok(RefineRun {
        mode,
        grid: sub.clone(),
        levels,
        u: sol.u,
        eps,
        ti,
        score,
        face_shell,
        skin,
        iterations: sol.iterations,
        converged: sol.converged,
        diag,
    })
}

/// Cells allowed to BE the peak (§27 dec. 12): solid, at least
/// [`DRIVEN_EXCL_CELLS`] cells away from every driven node, and outside the
/// singularity zone of every re-applied support — the same exclusion the §17/§20
/// criterion uses, on this grid.
fn score_mask(
    sub: &VoxelGrid,
    driven: &[(usize, [f64; 3])],
    req: &RefineRequest,
    sub_bcs: &[BcSpec],
    diag: &mut Diagnostics,
) -> (Vec<bool>, Vec<bool>) {
    let n = sub.cell_count();
    let (nx, ny, nz) = (sub.nx, sub.ny, sub.nz);
    let (mx, my) = (nx + 1, ny + 1);
    let mut bad = vec![false; n];
    // Seed: every solid cell incident to a driven node.
    let mut front: Vec<usize> = Vec::new();
    for &(node, _) in driven {
        let (i, j, kk) = (node % mx, (node / mx) % my, node / (mx * my));
        for a in 0..2 {
            for b in 0..2 {
                for c in 0..2 {
                    let (cx, cy, cz) = (i as i64 - 1 + a, j as i64 - 1 + b, kk as i64 - 1 + c);
                    if cx < 0 || cy < 0 || cz < 0 {
                        continue;
                    }
                    let (cx, cy, cz) = (cx as usize, cy as usize, cz as usize);
                    if cx >= nx || cy >= ny || cz >= nz {
                        continue;
                    }
                    let ci = sub.cell_index(cx, cy, cz);
                    if !bad[ci] {
                        bad[ci] = true;
                        front.push(ci);
                    }
                }
            }
        }
    }
    // Dilate by DRIVEN_EXCL_CELLS over face neighbours.
    for _ in 0..DRIVEN_EXCL_CELLS {
        let mut next = Vec::new();
        for &ci in &front {
            let (cx, cy, cz) = (ci % nx, (ci / nx) % ny, ci / (nx * ny));
            let mut push = |x: i64, y: i64, z: i64, next: &mut Vec<usize>| {
                if x < 0 || y < 0 || z < 0 || x >= nx as i64 || y >= ny as i64 || z >= nz as i64 {
                    return;
                }
                let cj = sub.cell_index(x as usize, y as usize, z as usize);
                if !bad[cj] {
                    bad[cj] = true;
                    next.push(cj);
                }
            };
            let (x, y, z) = (cx as i64, cy as i64, cz as i64);
            push(x - 1, y, z, &mut next);
            push(x + 1, y, z, &mut next);
            push(x, y - 1, z, &mut next);
            push(x, y + 1, z, &mut next);
            push(x, y, z - 1, &mut next);
            push(x, y, z + 1, &mut next);
        }
        front = next;
    }
    // The driven shell on its own, before the support exclusion joins it.
    let face_shell = bad.clone();
    // Re-applied supports: the §20 dec. 5 singularity exclusion, on this grid.
    if let Ok(asm) = assemble(req.mesh, sub, sub_bcs, None, req.settings) {
        let mut patches: Vec<Vec<u32>> = Vec::new();
        for (bc, nodes) in sub_bcs.iter().zip(&asm.bc_nodes) {
            let rigid_iface = match &bc.kind {
                BcKind::Fixed | BcKind::Displacement(_, _) => true,
                BcKind::Frictionless => false,
                BcKind::Cylindrical(dofs) => dofs.iter().any(|&d| d),
                _ => false,
            };
            if rigid_iface && !nodes.is_empty() {
                patches.push(nodes.clone());
            }
        }
        if !patches.is_empty() {
            let refs: Vec<&[u32]> = patches.iter().map(|p| p.as_slice()).collect();
            for (ci, e) in crate::strength::bc_exclusion(sub, &refs).into_iter().enumerate() {
                bad[ci] |= e;
            }
        }
    }
    let mut score = vec![false; n];
    let (mut kept, mut dropped) = (0usize, 0usize);
    for ci in 0..n {
        if sub.scale[ci] <= 0.0 {
            continue;
        }
        if bad[ci] {
            dropped += 1;
        } else {
            score[ci] = true;
            kept += 1;
        }
    }
    diag.excluded_cells = dropped;
    diag.scored_cells = kept;
    (score, face_shell)
}

/// §27 dec. 14 — how far the submodel's stress at the driven faces has drifted
/// from the global's. Compared in the one-cell shell JUST INSIDE the driven
/// nodes, where the two models are supposed to agree by construction.
///
/// The comparison is made PARENT CELL BY PARENT CELL: every sub-cell of the
/// shell is averaged (occupancy-weighted) onto the global cell that contains it,
/// and only those averages are compared. Comparing sub-cell to parent-cell
/// directly would measure the resolution difference — a fine cell resolving a
/// wall against one smeared coarse cell differs by tens of percent even when
/// nothing is wrong — and the diagnostic would fire on every box, which is the
/// same as not having one.
fn face_agreement(
    sub: &VoxelGrid,
    sol: &Solution,
    eps: &[f32],
    ti: &Option<(Vec<f32>, TiRatios)>,
    req: &RefineRequest,
    driven: &[(usize, [f64; 3])],
) -> f64 {
    if driven.is_empty() {
        return 0.0;
    }
    let (nx, ny, nz) = (sub.nx, sub.ny, sub.nz);
    let (mx, my) = (nx + 1, ny + 1);
    // ERSATZ stress on both sides — `eps` as the modulus factor, no occupancy
    // decoupling. That is the MACROSCOPIC (volume-averaged) stress, the only
    // quantity the two models are supposed to share: it homogenizes, so the
    // occupancy-weighted mean of the sub-cells of one parent reproduces the
    // parent. The displayed material stress does NOT — it divides each phase by
    // its own density, so a resolved wall plus resolved infill can never average
    // back to one smeared cell, and a diagnostic built on it fires everywhere.
    let solid_s: Vec<f32> = match ti {
        Some((i, _)) => eps.iter().zip(i).map(|(t, x)| (t - x).max(0.0)).collect(),
        None => eps.to_vec(),
    };
    let vm_s = cell_field_cut(
        sub,
        &sol.u,
        req.settings.e0,
        req.settings.nu,
        &solid_s,
        ti.as_ref().map(|(i, r)| (i.as_slice(), r)),
        [0.0; 3],
        FieldKind::VonMises,
        None,
    );
    let owned;
    let eps_g: &[f32] = match req.eps_global {
        Some(e) if e.len() == req.global.cell_count() => e,
        _ => {
            owned = req.global.scale.clone();
            &owned
        }
    };
    let vm_g = cell_field_cut(
        req.global,
        req.u_global,
        req.settings.e0,
        req.settings.nu,
        eps_g,
        None,
        [0.0; 3],
        FieldKind::VonMises,
        None,
    );
    let mut seen = vec![false; sub.cell_count()];
    // Parent-cell accumulators: (Σ occ·vm_sub, Σ occ) per touched global cell.
    let mut acc: std::collections::HashMap<usize, (f64, f64)> = Default::default();
    for &(node, _) in driven {
        let (i, j, k) = (node % mx, (node / mx) % my, node / (mx * my));
        for a in 0..2 {
            for b in 0..2 {
                for c in 0..2 {
                    let (cx, cy, cz) = (i as i64 - 1 + a, j as i64 - 1 + b, k as i64 - 1 + c);
                    if cx < 0 || cy < 0 || cz < 0 {
                        continue;
                    }
                    let (cx, cy, cz) = (cx as usize, cy as usize, cz as usize);
                    if cx >= nx || cy >= ny || cz >= nz {
                        continue;
                    }
                    let ci = sub.cell_index(cx, cy, cz);
                    if seen[ci] || sub.scale[ci] <= 0.0 {
                        continue;
                    }
                    seen[ci] = true;
                    let p = [
                        sub.origin[0] + (cx as f64 + 0.5) * sub.h,
                        sub.origin[1] + (cy as f64 + 0.5) * sub.h,
                        sub.origin[2] + (cz as f64 + 0.5) * sub.h,
                    ];
                    let Some(gi) = cell_at(req.global, p) else { continue };
                    if req.global.scale[gi] <= 0.0 {
                        continue;
                    }
                    let v = vm_s[ci] as f64;
                    if !v.is_finite() {
                        continue;
                    }
                    let w = sub.scale[ci] as f64;
                    let e = acc.entry(gi).or_insert((0.0, 0.0));
                    e.0 += w * v;
                    e.1 += w;
                }
            }
        }
    }
    let (mut num, mut den) = (0f64, 0f64);
    for (gi, (sum, w)) in acc {
        if w <= 1e-12 {
            continue;
        }
        let (a, b) = (sum / w, vm_g[gi] as f64);
        if !b.is_finite() {
            continue;
        }
        num += (a - b).abs();
        den += b.abs();
    }
    if den > 1e-12 {
        num / den
    } else {
        0.0
    }
}

/// The whole refinement: plan, voxelize, re-apply, drive, solve BOTH runs.
///
/// On a solid model the re-derive and inherit runs are identical by
/// construction, so only one solve happens and `inherit` comes back `None` —
/// the caller reports the correction without an attribution split.
pub fn refine(req: &RefineRequest) -> Result<(BoxPlan, RefineRun, Option<RefineRun>), RefineError> {
    let plan = plan(req.global, req.center, req.half_cells, req.refine)?;
    let (head, attribution) = refine_planned(req, &plan)?;
    Ok((plan, head, attribution))
}

/// [`refine`] for a box planned by the caller — the §28 nested box, whose
/// extent is fitted inside the first box's cuts rather than centred by
/// [`plan`]. `req.center`, `req.half_cells` and `req.refine` are not read.
pub fn refine_planned(req: &RefineRequest, plan: &BoxPlan) -> Result<(RefineRun, Option<RefineRun>), RefineError> {
    let plan = *plan;
    let (raw, sub, levels) = build_grid(req.mesh, &plan, req.settings.max_levels, req.cell_cap)?;
    let sub_bcs = clip_bcs(req.mesh, req.bcs, &plan)?;
    let act_g = active_nodes(req.global);
    let printed = req.printed.is_some();
    let mut head = run_mode(
        SubMaterial::Rederive,
        req,
        &plan,
        &raw,
        &sub,
        levels,
        &sub_bcs,
        &act_g,
        // On a solid model this run IS the inherit run, so it owns the face
        // diagnostic; on a printed one the diagnostic belongs to the run below.
        !printed,
    )?;
    // Only a printed model has anything to attribute — with no walls and no
    // infill the two modes build the same material and the second solve would
    // reproduce the first exactly.
    let attribution = if printed {
        let inherit = run_mode(
            SubMaterial::Inherit,
            req,
            &plan,
            &raw,
            &sub,
            levels,
            &sub_bcs,
            &act_g,
            true,
        )?;
        // The face diagnostic is a property of the BOX (is it big enough, is it
        // cut through a gradient), and only the inherit run can measure it: its
        // material at the cut faces is the material the driver was computed
        // with. The re-derive run differs there BY DESIGN — resolving a wall
        // that the driver had smeared moves the face stress by tens of percent
        // with nothing wrong — so measuring it there would demote every printed
        // refinement to provisional, which is the same as having no check.
        head.diag.face_stress = inherit.diag.face_stress;
        Some(inherit)
    } else {
        None
    };
    Ok((head, attribution))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Axis-aligned box from the origin, as a closed triangle soup.
    fn box_mesh(s: [f32; 3]) -> TriMesh {
        let v = |i: usize| -> [f32; 3] {
            [
                if i & 1 != 0 { s[0] } else { 0.0 },
                if i & 2 != 0 { s[1] } else { 0.0 },
                if i & 4 != 0 { s[2] } else { 0.0 },
            ]
        };
        // Outward-facing quads; the winding test tolerates flips anyway.
        const QUADS: [[usize; 4]; 6] = [
            [0, 2, 6, 4], // -x
            [1, 5, 7, 3], // +x
            [0, 4, 5, 1], // -y
            [2, 3, 7, 6], // +y
            [0, 1, 3, 2], // -z
            [4, 6, 7, 5], // +z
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

    /// A sub-box voxelized at h/k must nest EXACTLY inside the parent cells:
    /// same convention, same occupancy rule, only a finer extent. If this
    /// drifts, the inherit mapping reads the wrong parent and every delta the
    /// feature reports is meaningless.
    #[test]
    fn sub_box_nests_in_the_parent_grid() {
        let mesh = box_mesh([10.0, 6.0, 4.0]);
        let g = VoxelGrid::voxelize(&mesh, 0.5);
        let p = plan(&g, [5.0, 3.0, 2.0], 3, 4).unwrap();
        assert!((p.h - g.h / 4.0).abs() < 1e-12);
        // The box lands on global cell boundaries in every axis.
        for d in 0..3 {
            let a = (p.lo[d] - g.origin[d]) / g.h;
            let b = (p.hi[d] - g.origin[d]) / g.h;
            assert!((a - a.round()).abs() < 1e-9, "lo axis {d} off-grid");
            assert!((b - b.round()).abs() < 1e-9, "hi axis {d} off-grid");
        }
        let sub = VoxelGrid::voxelize_in_box(&mesh, p.h, p.lo, p.hi);
        assert_eq!(sub.nx, p.nx);
        assert_eq!(sub.ny, p.ny);
        assert_eq!(sub.nz, p.nz);
        // Deep inside the cube both grids are fully solid, and the sub grid's
        // solid volume must match the parent's over the same box.
        let vol: f64 = sub.solid_volume();
        let mut parent = 0f64;
        for cz in 0..g.nz {
            for cy in 0..g.ny {
                for cx in 0..g.nx {
                    let c = [
                        g.origin[0] + (cx as f64 + 0.5) * g.h,
                        g.origin[1] + (cy as f64 + 0.5) * g.h,
                        g.origin[2] + (cz as f64 + 0.5) * g.h,
                    ];
                    if (0..3).all(|d| c[d] > p.lo[d] && c[d] < p.hi[d]) {
                        parent += g.scale[g.cell_index(cx, cy, cz)] as f64 * g.h.powi(3);
                    }
                }
            }
        }
        let rel = (vol - parent).abs() / parent.max(1e-12);
        assert!(rel < 0.02, "sub volume {vol} vs parent {parent} ({rel})");
    }

    /// The box is clamped to the grid, never wrapped or silently shifted.
    #[test]
    fn box_clamps_at_the_grid_edge() {
        let mesh = box_mesh([10.0, 10.0, 10.0]);
        let g = VoxelGrid::voxelize(&mesh, 1.0);
        let p = plan(&g, [0.2, 0.2, 0.2], 8, 2).unwrap();
        for d in 0..3 {
            assert!(p.lo[d] >= g.origin[d] - 1e-9);
        }
        assert!(plan(&g, [-50.0, 0.0, 0.0], 4, 2).is_err());
    }

    /// A click on a face lying exactly on the grid's last node plane is on
    /// the grid, not outside it (§28 dec. 11).
    #[test]
    fn click_on_the_last_node_plane_is_inside() {
        let mesh = box_mesh([10.0, 10.0, 10.0]);
        let g = VoxelGrid::voxelize(&mesh, 1.0);
        let top = [g.origin[0] + g.nx as f64 * g.h, 5.0, 5.0];
        let p = plan(&g, top, 4, 2).expect("boundary click refused");
        assert!((p.hi[0] - top[0]).abs() < 1e-9);
        assert!(!p.open[1], "the +x face is the grid boundary, not a cut");
        assert!(plan(&g, [top[0] + 0.01, 5.0, 5.0], 4, 2).is_err());
    }
}

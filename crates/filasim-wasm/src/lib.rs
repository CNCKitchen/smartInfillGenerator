// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 Stefan Hermann (CNC Kitchen) <stefan@cnckitchen.com>

//! WASM API for the filaSim web app.
//!
//! One `Model` instance lives in a web worker and owns mesh, segmentation,
//! voxel grid, boundary conditions, and the last solution. Bulk data crosses
//! the boundary as typed arrays; small results as JSON strings.

use filasim_core::attach::{assemble, check_problem, BcKind, BcSpec, BodyLoad};
use filasim_core::bins::{extract_iso, extract_region_smooth, taubin_smooth, RegionMesh};
use filasim_core::mesh::TriMesh;
use filasim_core::pipeline::{smooth_regions, solid_keep_bins};
use filasim_core::segment::{body_count, segment, Segmentation};
use filasim_core::simp::OptimizeParams;
use filasim_core::solve::{
    active_nodes, pad_for_levels, solve_nodes_cached, SolveSettings, Solution, SolverCache,
};
use filasim_core::stress::{
    cell_field_cut, cell_field_eigen, cut_normals, material_factor, recover_nodal,
    recover_nodal_where, recover_surface_material, surface_band,
    FieldKind,
};
use filasim_core::threemf::{export_orca_3mf, export_stl_zip, import_3mf, weld};
use filasim_core::voxel::VoxelGrid;
use wasm_bindgen::prelude::*;

#[wasm_bindgen]
extern "C" {
    #[wasm_bindgen(js_namespace = console, js_name = warn)]
    fn console_warn(s: &str);
}

/// Threaded builds expose `initThreadPool(n)` on the JS side; the worker
/// must await it before constructing a Model. Plain builds don't have it.
#[cfg(feature = "parallel")]
pub use wasm_bindgen_rayon::init_thread_pool;

/// Display cap for the safety-factor fields (`sf`/`sfm`/`sfz`). Above ~10 the
/// exact number carries no engineering meaning, and a huge cap flattens the
/// color scale's useful 1–5 band into a sliver. Also the sentinel for "cannot
/// fail" cells (compressive σzz in `sfz`).
const SF_CAP: f32 = 10.0;

/// Printable-geometry clamp bands — the single engine-side authority the
/// optimize and solve-printed paths derive the analyzed solid wall from (and
/// the floor for the standalone clamp in `voxel_mesh_cut`). The TS UI mirrors
/// these for display and is allowed to be STRICTER — e.g. it requires at least
/// a 10-point floor↔cap band where the engine only needs 5 for a non-degenerate
/// band. The UI being the tighter side is deliberate: a user can never pick a
/// value the engine then silently widens. Keeping the engine bands here keeps
/// the three call sites from drifting from each other.
const PERIMETERS_RANGE: (u32, u32) = (1, 8);
const LINE_WIDTH_MM: (f64, f64) = (0.1, 1.5);
const WALL_MM: (f64, f64) = (0.2, 5.0);

/// Analyzed solid-wall thickness (mm) from the print settings, clamping once.
/// Returns the clamped perimeter count alongside it.
fn resolve_wall(perimeters: u32, line_width: f64) -> (u32, f64) {
    let p = perimeters.clamp(PERIMETERS_RANGE.0, PERIMETERS_RANGE.1);
    let lw = line_width.clamp(LINE_WIDTH_MM.0, LINE_WIDTH_MM.1);
    (p, (p as f64 * lw).clamp(WALL_MM.0, WALL_MM.1))
}

/// Install the cooperative cancellation flag: an Int32Array over a
/// SharedArrayBuffer whose element 0 the UI thread sets to nonzero while
/// this worker is blocked inside a solve (a postMessage could never arrive
/// mid-call). The MGCG/SIMP loops poll it and bail out with "cancelled".
/// Must be called on the thread that runs the solves (the worker's message
/// loop) — the checker is thread-local.
#[wasm_bindgen]
pub fn set_cancel_flag(flag: js_sys::Int32Array) {
    filasim_core::cancel::set_checker(Some(Box::new(move || flag.get_index(0) != 0)));
}

/// Install the live residual-progress buffer: views over a SharedArrayBuffer
/// the worker writes the MGCG residual trace into while a solve is running, so
/// the UI thread can poll it and redraw the convergence plot live (a
/// postMessage can't arrive while the worker is blocked inside the solve).
/// `count[0]` holds the number of valid residuals; `data[0..count]` are the
/// relative residuals (element 0 = initial). Same thread-local rule as
/// `set_cancel_flag` — call it on the worker's solve thread. Hosts without a
/// SharedArrayBuffer simply never install it; the core's `publish` is then a
/// no-op.
#[wasm_bindgen]
pub fn set_progress_buffer(count: js_sys::Int32Array, data: js_sys::Float32Array) {
    let cap = data.length();
    filasim_core::progress::set_sink(Some(Box::new(move |trace: &[f32]| {
        let n = (trace.len() as u32).min(cap);
        // Copy into a length-matched view: `Float32Array::copy_from` asserts
        // dest.len() == src.len(), so we slice the buffer to exactly `n` (the
        // trace grows each call) instead of handing it the full-capacity view.
        // Write the data first, then publish the count — the reader polls
        // `count` and slices `data[0..count]`, so it must never see a count
        // that runs ahead of the residuals it labels.
        data.subarray(0, n).copy_from(&trace[..n as usize]);
        count.set_index(0, n as i32);
    })));
}

/// Import the raw file bytes to a base triangle soup + object count, dispatching
/// on format: 3MF (zip magic `PK`), else STL. STEP never reaches this path —
/// it tessellates in the JS meshStep worker and enters via `Model::from_mesh`
/// (DESIGN §18; the truck-based in-wasm STEP path was deleted 2026-07-24).
/// Returns (base mesh, object count, per-base-triangle BREP-face id — always
/// None here; `from_mesh` supplies it for STEP).
fn import_any(bytes: &[u8]) -> Result<(TriMesh, usize, Option<Vec<u32>>), JsValue> {
    if bytes.len() >= 2 && &bytes[..2] == b"PK" {
        let (mesh, objects) = import_3mf(bytes).map_err(err)?;
        return Ok((mesh, objects, None));
    }
    Ok((TriMesh::from_stl(bytes).map_err(err)?, 1, None))
}

/// Build a [`Segmentation`] whose patches ARE the BREP faces (one patch per CAD
/// face). `face_of_orig` is indexed by ORIGINAL-mesh triangle, like the dihedral
/// segmentation, so it remaps onto the working mesh the same way. (Not gated on
/// `step`: it only touches `Segmentation`, and keeps `Model::new` compiling when
/// the feature is off, where `cad_face_of_orig` is always None.)
fn cad_segmentation(face_of_orig: &[u32]) -> Segmentation {
    let count = face_of_orig.iter().copied().max().map_or(0, |m| m as usize + 1);
    Segmentation { patch_of_tri: face_of_orig.to_vec(), patch_count: count }
}

struct OptOutput {
    /// Smoothed regions (display + export); regenerated by resmooth_regions.
    regions: Vec<RegionMesh>,
    /// Raw marching-tets regions before smoothing (re-smoothing source).
    regions_raw: Vec<RegionMesh>,
    base_density: f64,
    /// Final per-design-cell binned density.
    cell_density: std::collections::HashMap<u32, f64>,
    /// Continuous (pre-binning) field for the density-threshold isosurface.
    design_cells: Vec<u32>,
    x_cont: Vec<f64>,
    /// Perimeter count the analysis skin assumed — exported as the part-level
    /// wall_loops so the print matches the simulation.
    perimeters: u32,
    /// Top/bottom shell layer count the analysis assumed — exported as the
    /// part-level top/bottom shell layers.
    top_bottom_layers: u32,
    /// Per-modifier sparse_infill_pattern for the export (binary mode's
    /// rectilinear/concentric solid fill); None = profile default.
    solid_pattern: Option<String>,
    summary: String,
    /// SOLID topology result: the shape is one connected body, not modifiers.
    solid: bool,
    /// Frozen load/support cells (solid mode) — anchors for the connected-keep
    /// when the export isosurface threshold is re-tuned.
    anchor_cells: Vec<u32>,
    /// Current export isosurface density (0..1): the level the exported shape /
    /// dense modifier is extracted from the CONTINUOUS field at. User-tunable
    /// after the run (a higher value keeps less material). Default 0.5.
    iso_threshold: f64,
    // ---- project-save snapshot: the inputs needed to re-derive this design's
    // regions + stress eps on reload (and re-verify it), so a `.filasim` file
    // stores only a compact density field, not the heavy region meshes. ----
    /// Bin index per design cell (parallel to `design_cells`).
    bins: Vec<u8>,
    /// Density level per bin (centers[0] = base/floor).
    centers: Vec<f64>,
    /// Binned density per design cell (parallel to `design_cells`).
    x_binned: Vec<f32>,
    /// Skin band geometry the solve assumed (mm) — re-classifies the grid.
    wall_mm: f64,
    tb_mm: f64,
    /// Calibrated E(ρ) law the eps was built with.
    eval_exp: f64,
    eval_coeff: f64,
    /// Region smoothing passes (re-applied on restore).
    smooth_iters: u32,
    binary: bool,
}

/// Options for `Model::settings_sweep` (DESIGN §20), passed as one JSON object
/// from the worker. Line width / layer height / pattern law come from the
/// user's current print settings and are HELD (dec. 4); only walls and infill
/// are searched.
#[derive(serde::Deserialize)]
#[serde(rename_all = "camelCase", default)]
struct SettingsSweepOpts {
    /// Required minimum safety factor (dec. 2).
    sf_target: f64,
    /// "material" | "layer" | "both" (§17 dec. 2).
    sf_measure: String,
    /// Calibrated infill law E/E0 = coeff·ρ^exponent of the chosen pattern.
    exponent: f64,
    coeff: f64,
    line_width: f64,
    layer_height: f64,
    /// Wall counts to consider; None ⇒ the full 1–8 band.
    walls: Option<Vec<u32>>,
    /// Infill fractions to consider; None ⇒ the full 13-step 10–70 % grid.
    /// A single value turns the call into a one-candidate VERIFICATION of
    /// exactly those settings on the current (possibly re-snapped) grid.
    densities: Option<Vec<f64>>,
    /// "search" (default, the bisection + pruning driver) or "full" (backfill
    /// the whole landscape).
    mode: Option<String>,
    /// Full-map mode: [wallIndex, densityIndex] pairs already solved.
    skip: Option<Vec<[u32; 2]>>,
}

impl Default for SettingsSweepOpts {
    fn default() -> Self {
        Self {
            sf_target: 2.0,
            sf_measure: "both".into(),
            exponent: 1.5,
            coeff: 1.0,
            line_width: 0.45,
            layer_height: 0.2,
            walls: None,
            densities: None,
            mode: None,
            skip: None,
        }
    }
}

/// Options for `Model::optimize`, passed as one JSON object from the worker.
#[derive(serde::Deserialize)]
#[serde(rename_all = "camelCase", default)]
struct OptimizeOpts {
    /// Target mean interior infill density in percent.
    budget_pct: f64,
    /// Calibrated infill law E/E0 = coeff·ρ^exponent of the chosen pattern —
    /// used for ALL stiffness evaluation (verification, baselines, stress).
    exponent: f64,
    coeff: f64,
    perimeters: u32,
    line_width: f64,
    smooth_iters: u32,
    n_bins: u32,
    /// Printable density band in percent. Graded default 10–70.
    floor_pct: f64,
    cap_pct: f64,
    /// Manual level override in percent; None/empty = auto placement.
    levels_pct: Option<Vec<f64>>,
    /// Binary (hollow/solid) mode: the OPTIMIZER runs with SIMP penalization
    /// p = 3 so the field converges toward {floor, 1} before quantization;
    /// evaluation still uses the calibrated law (exact at both endpoints).
    binary: bool,
    /// SOLID topology mode (material removal, DESIGN.md #15): no skin, ersatz
    /// void lower bound, linear eval law, output is one optimized shape. The
    /// budget is the retained volume fraction. Takes precedence over `binary`.
    solid: bool,
    /// Solid mode: keep the cells under loads/supports solid (default true).
    /// Off ⇒ pure topology optimization that may carve those regions too.
    retain_bc: bool,
    /// Self-supporting (AM) overhang filter — only used in solid mode.
    self_support: bool,
    /// Overhang angle from horizontal for the self-supporting filter (degrees).
    overhang_deg: f64,
    /// Solid-fill pattern for the export in binary mode.
    solid_pattern: Option<String>,
    /// "budget" = stiffest design at the given mean infill (one pass);
    /// "match" = LIGHTEST design as stiff as a uniform print at budget_pct —
    /// a guarded secant on the budget, each pass warm-started, until the
    /// BINNED design's compliance meets the uniform reference within 2%;
    /// "strength" (DESIGN §17) = LIGHTEST design whose safety-factor criterion
    /// SF_crit meets `sf_target` on every included load step —
    /// an all-at-cap pre-flight decides feasibility, then the same secant
    /// machinery walks the budget against SF_crit (never accepting below).
    goal: String,
    /// Strength goal: required SF_crit (§17 dec. 1; advisory design aid, not
    /// a certified safety factor — strengths come from preset/measured values
    /// and Gibson–Ashby scaling).
    sf_target: f64,
    /// Strength goal SF measure (§17 dec. 2): "material" (von Mises vs
    /// in-plane strength) | "layer" (§15 adhesion interaction) | "both".
    sf_measure: String,
    /// Planar symmetry constraint: [nx, ny, nz, c] of the plane n·p = c
    /// (world mm). None = unconstrained.
    symmetry: Option<Vec<f64>>,
    /// Solid top/bottom shells: layers × layer height. 0 layers = none.
    top_bottom_layers: u32,
    layer_height: f64,
    /// Minimum member size in mm (printability length scale). Drives the
    /// density-filter radius; 0 = off (numerical floor only). Resolved on the
    /// JS side (defaults to 2× line width when the user leaves it on "auto").
    min_member_mm: f64,
}

impl Default for OptimizeOpts {
    fn default() -> Self {
        Self {
            budget_pct: 25.0,
            exponent: 1.5,
            coeff: 1.0,
            perimeters: 2,
            line_width: 0.45,
            smooth_iters: 15,
            n_bins: 3,
            floor_pct: 10.0,
            cap_pct: 70.0,
            levels_pct: None,
            binary: false,
            solid: false,
            retain_bc: true,
            self_support: false,
            overhang_deg: 45.0,
            solid_pattern: None,
            goal: "budget".into(),
            sf_target: 2.0,
            sf_measure: "both".into(),
            symmetry: None,
            top_bottom_layers: 5,
            layer_height: 0.2,
            min_member_mm: 0.0,
        }
    }
}

/// Options for `Model::solve_printed` — analyze the part AS PRINTED:
/// skin (perimeters × line width) solid, interior at a uniform infill
/// ratio through the calibrated pattern law.
#[derive(serde::Deserialize)]
#[serde(rename_all = "camelCase", default)]
struct PrintedOpts {
    infill_pct: f64,
    exponent: f64,
    coeff: f64,
    perimeters: u32,
    line_width: f64,
    /// Solid top/bottom shells: layers × layer height. 0 layers = none
    /// (open-top showpieces print sparse right to the surface).
    top_bottom_layers: u32,
    layer_height: f64,
    /// Model sparse infill as TRANSVERSELY ISOTROPIC (DESIGN §22) instead of
    /// isotropic: stiffer in the layer plane than along the build axis, from
    /// the measured cubic tensor. Defaults FALSE so a caller that predates
    /// §22 keeps the old physics; the web app sends it explicitly.
    anisotropic: bool,
    /// The five independent TI constants of the ACTIVE infill property set
    /// (DESIGN §24) — `Gxy` and `ν_zp` stay derived, same anti-inconsistency
    /// rule as [`filasim_core::ti::TiRatios`]. `None` (callers predating §24,
    /// incl. the smoke suite's plain `anisotropic: true`) = the frozen
    /// built-in cubic, bit-for-bit. Ignored when `anisotropic` is false.
    ti_ratios: Option<TiRatiosOpt>,
}

/// JSON mirror of [`filasim_core::ti::TiRatios`] for [`PrintedOpts`].
#[derive(serde::Deserialize, Clone, Copy)]
#[serde(rename_all = "camelCase")]
struct TiRatiosOpt {
    ez_ep: f64,
    gz_ep: f64,
    nu_p: f64,
    nu_pz: f64,
}

impl From<TiRatiosOpt> for filasim_core::ti::TiRatios {
    fn from(r: TiRatiosOpt) -> Self {
        Self { ez_ep: r.ez_ep, gz_ep: r.gz_ep, nu_p: r.nu_p, nu_pz: r.nu_pz }
    }
}

impl Default for PrintedOpts {
    fn default() -> Self {
        Self {
            infill_pct: 25.0,
            exponent: 1.5,
            coeff: 1.0,
            perimeters: 2,
            line_width: 0.45,
            top_bottom_layers: 5,
            layer_height: 0.2,
            anisotropic: false,
            ti_ratios: None,
        }
    }
}

/// Options for `Model::modal_analysis` — constrained undamped modal analysis.
/// `num_modes` natural frequencies + mode shapes, force-free, on the supports
/// already in `bcs` (the store binds these to the first load case). `solid`
/// picks the stiffness/mass model: solid reference (E₀, full density) vs the
/// as-printed skin+infill model (same printed params as `PrintedOpts`).
#[derive(serde::Deserialize)]
#[serde(rename_all = "camelCase", default)]
struct ModalOpts {
    num_modes: u32,
    /// true = solid reference (E₀ + full density); false = as-printed.
    solid: bool,
    /// Free-free: run WITHOUT supports (soft-anchored), discarding the 6
    /// rigid-body modes — for an unconstrained part. false = constrained.
    free: bool,
    infill_pct: f64,
    exponent: f64,
    coeff: f64,
    perimeters: u32,
    line_width: f64,
    top_bottom_layers: u32,
    layer_height: f64,
}

impl Default for ModalOpts {
    fn default() -> Self {
        Self {
            num_modes: 6,
            solid: false,
            free: false,
            infill_pct: 25.0,
            exponent: 1.5,
            coeff: 1.0,
            perimeters: 2,
            line_width: 0.45,
            top_bottom_layers: 5,
            layer_height: 0.2,
        }
    }
}

#[derive(serde::Deserialize)]
#[serde(rename_all = "camelCase", default)]
struct BuildSimOpts {
    /// In-plane (XY) shrink fraction applied per layer (negative = shrink).
    shrink: f64,
    /// Through-layer (Z) shrink fraction — transverse isotropy. Defaults to the
    /// in-plane value (isotropic) when omitted.
    shrink_z: Option<f64>,
    /// Which state to leave as the live solution for the deformed view:
    /// "released" (off-bed sprung shape) or "bonded" (held on the bed).
    state: String,
    /// Display exaggeration baked into the live preview hull positions.
    exaggeration: f64,
    /// Material yield stress (MPa). `> 0` enables the elastic–perfectly-plastic
    /// correction so the released warp depends on geometry/infill density;
    /// `0`/omitted falls back to the pure-elastic (density-blind) release.
    yield_strength: f64,
    /// Temperature ladder (all °C; lock+bed+chamber+final required to enable):
    /// splits the shrink between the bonded build (lock → local in-build
    /// steady temperature) and the post-release cooldown (steady → ambient).
    /// Omitted = legacy behavior (full strain while bonded).
    t_lock: Option<f64>,
    t_bed: Option<f64>,
    t_chamber: Option<f64>,
    t_final: Option<f64>,
    /// Bed heat-penetration depth (mm) of the ladder. Default 3.0 mm.
    decay_mm: Option<f64>,
}

impl BuildSimOpts {
    fn ladder(&self) -> Option<filasim_core::buildsim::ThermalLadder> {
        match (self.t_lock, self.t_bed, self.t_chamber, self.t_final) {
            (Some(t_lock), Some(t_bed), Some(t_env), Some(t_final)) => {
                Some(filasim_core::buildsim::ThermalLadder {
                    t_lock,
                    t_bed,
                    t_env,
                    t_final,
                    decay_mm: self.decay_mm.unwrap_or(3.0),
                })
            }
            _ => None,
        }
    }
}

impl Default for BuildSimOpts {
    fn default() -> Self {
        Self {
            shrink: -0.003,
            shrink_z: None,
            state: "released".into(),
            exaggeration: 10.0,
            yield_strength: 0.0,
            t_lock: None,
            t_bed: None,
            t_chamber: None,
            t_final: None,
            decay_mm: None,
        }
    }
}

/// True when all 8 nodes of cell `ci` are active (the cell has been printed).
fn cell_activated(grid: &VoxelGrid, ci: usize, active: &[bool]) -> bool {
    let (nx, ny) = (grid.nx, grid.ny);
    let (cz, cy, cx) = (ci / (nx * ny), (ci / nx) % ny, ci % nx);
    let (mx, my) = (nx + 1, ny + 1);
    for oz in 0..2 {
        for oy in 0..2 {
            for ox in 0..2 {
                if !active[((cz + oz) * my + cy + oy) * mx + cx + ox] {
                    return false;
                }
            }
        }
    }
    true
}

/// Resample a per-cell stiffness field (`fine_eps`, on the finer analysis grid)
/// onto a coarser `coarse` grid, by nearest-cell sampling at each coarse cell's
/// centre. Both grids share the part's world frame (same `origin`), so the
/// centre maps directly to a fine-grid index. A coarse solid cell whose centre
/// falls over fine void (a thin boundary feature) keeps its occupancy stiffness
/// (`grid_eps`) rather than collapsing to zero. Void coarse cells stay 0. Used
/// to carry the optimized infill density into the coarser build-sim grid.
fn resample_eps(fine: &VoxelGrid, fine_eps: &[f32], coarse: &VoxelGrid) -> Vec<f32> {
    let occ = filasim_core::solve::grid_eps(coarse);
    let mut out = vec![0f32; coarse.cell_count()];
    for cz in 0..coarse.nz {
        for cy in 0..coarse.ny {
            for cx in 0..coarse.nx {
                let ci = (cz * coarse.ny + cy) * coarse.nx + cx;
                if occ[ci] <= 0.0 {
                    continue;
                }
                let p = [
                    coarse.origin[0] + (cx as f64 + 0.5) * coarse.h,
                    coarse.origin[1] + (cy as f64 + 0.5) * coarse.h,
                    coarse.origin[2] + (cz as f64 + 0.5) * coarse.h,
                ];
                let fx = ((p[0] - fine.origin[0]) / fine.h).floor();
                let fy = ((p[1] - fine.origin[1]) / fine.h).floor();
                let fz = ((p[2] - fine.origin[2]) / fine.h).floor();
                let sampled = if fx >= 0.0 && fy >= 0.0 && fz >= 0.0 {
                    let (ix, iy, iz) = (fx as usize, fy as usize, fz as usize);
                    if ix < fine.nx && iy < fine.ny && iz < fine.nz {
                        fine_eps[(iz * fine.ny + iy) * fine.nx + ix]
                    } else {
                        0.0
                    }
                } else {
                    0.0
                };
                out[ci] = if sampled > 0.0 { sampled } else { occ[ci] };
            }
        }
    }
    out
}

/// Voxel hull of the ALREADY-ACTIVATED cells (the live build-preview geometry,
/// grows + warps as layers activate). Returns the deformed positions (flat xyz,
/// `exag·u` applied), the per-vertex displacement magnitude NORMALISED to
/// `[0,1]` (for jet coloring), and the raw max |u| in mm (for the legend).
fn deformed_activated_hull(grid: &VoxelGrid, sol: &Solution, exag: f64) -> (Vec<f32>, Vec<f32>, f64) {
    let (tris, _e, _c) = grid.surface_mesh_where(&|ci| cell_activated(grid, ci, &sol.active));
    let mut pos = Vec::with_capacity(tris.len());
    let mut mags = Vec::with_capacity(tris.len() / 3);
    let mut maxu = 0f64;
    for c in tris.chunks_exact(3) {
        let p = [c[0] as f64, c[1] as f64, c[2] as f64];
        let u = sol.sample_displacement(p);
        pos.push((p[0] + exag * u[0]) as f32);
        pos.push((p[1] + exag * u[1]) as f32);
        pos.push((p[2] + exag * u[2]) as f32);
        let mag = (u[0] * u[0] + u[1] * u[1] + u[2] * u[2]).sqrt();
        mags.push(mag as f32);
        maxu = maxu.max(mag);
    }
    let inv = if maxu > 0.0 { 1.0 / maxu } else { 0.0 };
    for m in &mut mags {
        *m = (*m as f64 * inv) as f32;
    }
    (pos, mags, maxu)
}

/// Sample a solution's displacement onto each soup vertex (9 floats/triangle) —
/// the warp mapped onto the REAL mesh. Shared by `vertex_displacements` and the
/// build-sim live preview.
fn map_displacements(mesh: &TriMesh, sol: &Solution) -> Vec<f32> {
    let mut out = Vec::with_capacity(mesh.tris.len() * 9);
    for t in &mesh.tris {
        for v in 0..3 {
            let p = [t[3 * v] as f64, t[3 * v + 1] as f64, t[3 * v + 2] as f64];
            let u = sol.sample_displacement(p);
            out.extend_from_slice(&[u[0] as f32, u[1] as f32, u[2] as f32]);
        }
    }
    out
}

#[wasm_bindgen]
pub struct Model {
    /// Working mesh: display + segmentation + BC attachment + voxelization.
    /// Subdivided at load so deformed shapes can actually bend (a coarse STL
    /// face has no vertices to carry the curve).
    mesh: TriMesh,
    /// Original tessellation as imported — exported 3MFs carry this one.
    mesh_orig: TriMesh,
    /// Original-triangle index per working-mesh triangle. Segmentation runs
    /// on the original mesh and is mapped through this: subdivision creates
    /// T-junctions along shared edges (neighbors get different n), so
    /// segmenting the subdivided soup would fragment flat surfaces.
    parents: Vec<u32>,
    name: String,
    mesh_objects: usize,
    /// Disconnected solid bodies in the imported mesh (internal cavity shells
    /// and debris excluded — see [`body_count`]). UI warns when > 1: the
    /// solver never joins separate bodies, they only fuse where voxelization
    /// bridges sub-cell gaps.
    bodies: usize,
    seg: Segmentation,
    /// STEP only: BREP-face id per ORIGINAL-mesh triangle. Lets the user switch
    /// surface patches to exact CAD faces (`use_cad_faces`). None for STL/3MF.
    cad_face_of_orig: Option<Vec<u32>>,
    bcs: Vec<BcSpec>,
    /// Registered MULTI-LOAD optimization cases (DESIGN §13): each a snapshot of
    /// `bcs` + its weight + the step's summed acceleration (DESIGN §16 dec. 4 —
    /// the self-weight the optimizer recomputes per iteration). Empty ⇒
    /// single-load optimize (the byte-identical path). The first case is the
    /// primary; the rest are weighted extras. The front end rebuilds this
    /// (clear + add per included step) before optimizing.
    load_cases: Vec<(Vec<BcSpec>, f64, [f64; 3])>,
    settings: SolveSettings,
    /// tonne/mm³
    density: f64,
    /// Tensile strength (MPa) of the solid material — safety-factor plot.
    strength: f64,
    /// Layer-adhesion strength (MPa): tension PERPENDICULAR to the layers
    /// (σzz, build direction Z-up). Drives the conservative SF variants.
    strength_z: f64,
    /// Interlayer SHEAR strength (MPa): sliding ALONG the layer plane
    /// (τ = √(σyz²+σzx²), build direction Z-up). None = no measured value,
    /// fall back to 0.6·strength_z (DESIGN §15). Second axis of the layer
    /// failure criterion next to `strength_z`.
    shear_strength_z: Option<f64>,
    /// Include the shear term in the layer criterion (DESIGN §15 dec. 1).
    /// Off ⇒ the effective shear allowable is infinite, so `sfz`, the
    /// orientation sweep and the preview field all reduce to the pure
    /// tension-across-layers criterion in one place. Display-side derived —
    /// toggling never invalidates the solution.
    layer_shear_on: bool,
    /// Active world acceleration for self-weight + remote masses (mm/s²; DESIGN
    /// §16). The worker sums each load step's active accel entities into this
    /// before a solve; `[0,0,0]` = no inertial load (accel-free byte-identical
    /// path). Replaces the old hard-coded `gravity_on` 1g-down toggle.
    accel: [f64; 3],
    target_cells: u32,
    /// Custom mode: pin the cell size to this exact value (mm) instead of
    /// sizing it from the part volume + target cell count. None = auto (preset).
    fixed_h: Option<f64>,
    /// Snap the voxel size to wall/k (0 = off) so the printed skin is
    /// resolved by an integer number of cell layers.
    snap_wall: f64,
    /// Composite skin: cells the wall band only partially covers carry a
    /// blended (skin-fraction) stiffness instead of rounding the band to
    /// whole cell layers — thin walls stay representable on coarse grids.
    composite_skin: bool,
    /// Smoothed stress display: result fields are recovered to the nodes
    /// (volume-averaged) and sampled at the true surface, instead of painting
    /// each cell's center value flat. Removes the staircase checkerboard.
    /// Display-side only — the solution is untouched.
    smooth_stress: bool,
    /// Surface recovery on/off (default **OFF** — see below). The peak of a
    /// voxel stress field sits on the cells the staircase runs through, and that
    /// maximum does not converge — it scatters with where the steps happen to
    /// land. With this on, every boundary cell's displayed value is a linear
    /// patch fit of the clean interior around it
    /// (`stress::recover_surface_material`) instead of its own polluted reading.
    /// Interior cells are untouched either way.
    ///
    /// **Why it does not paint by default.** A degree-1 fit cannot see the
    /// curvature of a stress concentration, so it extrapolates from cells two
    /// deep and reads the peak LOW — the documented downward bias (Verification
    /// Manual §6b: −13.6 % on Kirsch at 10 cells per radius, where the raw
    /// reading is −7.6 %). On an as-printed part it is worse: the clean
    /// same-material interior is a 3-cell skin, and measured on the hook sample
    /// the bore peak came back 38.4 MPa against the raw reading's 52.6 — turning
    /// the hottest place on the part into a local minimum, with the residual
    /// patch-to-patch scatter left visible on top of it. So the picture shows
    /// the CONSERVATIVE field, and the recovered value stays where it is
    /// reported as a number with its band beside it (`field_uncertainty`,
    /// `sfStable`, the refinement card). Turn this on to paint the mesh-stable
    /// estimate instead.
    surface_recovery: bool,
    /// Material (occupancy-decoupled) stress display. The reported stress and
    /// the SF allowable are evaluated with the cell's MATERIAL density factor
    /// (`eps ÷ occupancy`) instead of the occupancy-scaled `eps`. A finite-cell
    /// cut cell is fully dense material partially covering its cube; scaling its
    /// stress by the geometric occupancy under-reads the true stress and paints
    /// the staircase stripes seen on curved skins. Display-side only; the safety
    /// factor is unchanged (the same factor cancels in allowable / stress).
    material_stress: bool,
    grid: Option<(VoxelGrid, usize)>, // padded grid + level count
    /// Reused solver hierarchy + warm start across solves (self-validating:
    /// falls back to a cold rebuild when grid/material/BCs/topology change).
    solver_cache: Option<SolverCache>,
    solution: Option<Solution>,
    /// Per-cell stiffness factors the CURRENT solution was computed with:
    /// None = plain solid solve (grid.scale), Some = binned-infill field.
    /// Stress evaluation must use the same eps as the solve.
    solution_eps: Option<Vec<f32>>,
    /// TI infill weights of the stored solution (DESIGN §22), `Some` only when
    /// the solve ran anisotropic. Travels WITH `solution_eps`: the stress and
    /// safety-factor readout must use the same material the solve used, so any
    /// path that clears one must clear the other.
    solution_ti: Option<(Vec<f32>, filasim_core::ti::TiRatios)>,
    /// The optimized design's stiffness field (`solution_eps` at optimize time),
    /// kept ACROSS load-step changes so `solve_optimized` can re-evaluate the one
    /// design under every load step (DESIGN §13). `solution_eps` is reset by BC
    /// edits (the live solution no longer matches); this isn't — it depends only
    /// on the geometry, so it stays valid until the GRID rebuilds (cleared in
    /// `ensure_grid`) or the skin classification changes (`set_composite_skin`).
    opt_eps: Option<Vec<f32>>,
    /// Finished solutions kept for the Results view's instant result switcher,
    /// keyed by a stable id (e.g. "optimized", "uniform", "solid", "asprinted").
    /// `activate_result` swaps one back into `solution`/`solution_eps`; all
    /// share the current grid, so each entry is just its displacement field +
    /// stress eps. Dropped when the geometry/grid changes (`clear_results`).
    results: std::collections::HashMap<String, StashedResult>,
    opt: Option<OptOutput>,
    /// Both build-sim states from the last `solve_build_sim`, kept so the UI can
    /// flip between "on bed" and "released" without re-running the (expensive)
    /// sequential build. `set_build_state` swaps the chosen one into `solution`.
    /// Cleared whenever the grid/geometry changes (`clear_results`).
    build_bonded: Option<Solution>,
    build_released: Option<Solution>,
    /// Bed-peel reaction field from the last build sim (on-bed state): the
    /// per-bed-node lift / shear, as a 2D grid over the coarse build footprint
    /// so it can be sampled onto the mesh for the "peel risk" result field.
    build_peel: Option<PeelField>,
    /// The coarse build grid + the per-cell eps it was solved with, kept so
    /// build-sim stress fields (residual print stress) can be evaluated on the
    /// SAME grid the build solution lives on. `build_eigen` is the eigenstrain
    /// that was applied — subtracted from the total strain to get residual
    /// stress. Cleared with the other build state.
    build_grid: Option<VoxelGrid>,
    build_eps: Option<Vec<f32>>,
    build_eigen: [f64; 3],
    /// Cumulative orientation transform applied since import (3×3 row-major +
    /// translation). Saved in a project so re-importing the original file +
    /// replaying this one matrix reproduces the exact oriented working mesh
    /// (and thus the load/support triangle indices). Identity at import.
    transform_accum: [f64; 12],
    /// Live orientation sweep (DESIGN §15): compact stress tensors + the
    /// pitch/roll grid, built by `orientation_sweep_begin` and consumed
    /// row-chunk by row-chunk by `orientation_sweep_rows` (so the worker can
    /// post progress between calls). Owns copies — never dangles — but goes
    /// stale with the results it was built from; the frontend runs
    /// begin→rows→end as one operation. Dropped on `transform`.
    sweep: Option<SweepCtx>,
    /// Live LOCAL REFINEMENT (DESIGN §27), one at a time. Transient by design:
    /// never stashed, never saved, dropped whenever the grid or the results are.
    refine: Option<RefineState>,
    /// A re-tessellation of the part for the NEXT deep probe (DESIGN §28 dec.
    /// 8–9), handed over by the front end after meshStep refined the faces the
    /// box touches. Consumed by `local_refine`; dropped with the geometry.
    refine_pending_surface: Option<BoxSurfaceMesh>,
    /// DESIGN §28.6 thin-gap scan of the working mesh against the analysis
    /// grid: where the grid has fewer than three cells across a gap. Built on
    /// first use (the result notice, a refine card) and dropped with the grid.
    /// Display-only: nothing that solves reads it.
    gap_scan: Option<filasim_core::thingap::GapScan>,
}

/// The §28.6 card / notice block for one summary.
fn gap_summary_json(s: &filasim_core::thingap::GapSummary, h: f64) -> serde_json::Value {
    serde_json::json!({
        "flagged": s.flagged(h),
        "h": h,
        "widthMm": s.narrowest.map(|n| n.0),
        "at": s.narrowest.map(|n| serde_json::json!({ "x": n.1[0], "y": n.1[1], "z": n.1[2] })),
        "cellsAcross": s.cells_across(h),
        "resolvingH": s.resolving_h(),
        "bridged": s.mostly_bridged(),
        "inBodyArea": s.in_body_area,
        "inBodyBridgedArea": s.in_body_bridged_area,
        "betweenArea": s.between_area,
        "betweenBridgedArea": s.between_bridged_area,
    })
}

/// A whole, watertight tessellation of the part with a dense CAD face id per
/// triangle — the surface a §28 deep-probe box voxelizes and reads.
struct BoxSurfaceMesh {
    mesh: TriMesh,
    face: Vec<u32>,
}

/// The §28 deep-probe reading kept for the overlay: the A1eq tensors at the
/// corners of the deepest box's scored triangles.
struct DeepState {
    /// The re-tessellated surface the box was read on; `None` = the working
    /// mesh.
    surface: Option<BoxSurfaceMesh>,
    /// Scored triangles of the deepest level (indices into that surface).
    tris: Vec<u32>,
    corners: Vec<[Option<filasim_core::surfrecover::Corner>; 3]>,
    spec: filasim_core::strength::StrengthSpec,
}

/// A finished LOCAL REFINEMENT (DESIGN §27) — one at a time, session-only,
/// dropped on any input change. Only the walls-resolved (headline) run is kept:
/// it is what the viewport draws. The attribution run's contribution is already
/// reduced into the report, so holding its grid would be megabytes for nothing.
struct RefineState {
    /// The box, kept so the part surface can be clipped to it (`refine_surface`).
    plan: filasim_core::submodel::BoxPlan,
    /// The voxel re-solve. `None` in [`RefineMode::Surface`], which does not
    /// solve anything.
    head: Option<filasim_core::submodel::RefineRun>,
    /// The surface-shell reading (§27.6). `None` in [`RefineMode::Voxel`].
    shell: Option<ShellState>,
    /// The §28 deep-probe reading (Solid results, Voxel method). `plan` and
    /// `head` are then the DEEPEST box's.
    deep: Option<DeepState>,
}

/// A finished SURFACE-SHELL reading: the stress computed on the part's own
/// triangles, in the box.
struct ShellState {
    /// Indices into `self.mesh.tris` the shell was computed on — whole
    /// triangles, never clipped fragments.
    sel: Vec<u32>,
    field: filasim_core::surfshell::ShellField,
    /// Per-element: may the reading come from here (`surfshell::scored_tris`)?
    scored: Vec<bool>,
    opts: filasim_core::surfshell::ShellOpts,
    /// Was it read off the refined sub grid, or off the global one?
    on_submodel: bool,
}

/// Which reading a local refinement produces (§27.6 dec. A).
#[derive(Clone, Copy, PartialEq, Eq)]
enum RefineMode {
    /// The shipping path: re-voxelize the box at h/N and re-solve it.
    Voxel,
    /// No solve at all — read the EXISTING global displacement field on the
    /// part's own CAD triangles, traction-free. Instant.
    Surface,
    /// Both, composed: re-solve the box, then read ITS field on the triangles.
    Both,
}

impl RefineMode {
    fn parse(s: &str) -> Self {
        match s {
            "surface" => Self::Surface,
            "both" => Self::Both,
            _ => Self::Voxel,
        }
    }
    fn solves(self) -> bool {
        !matches!(self, Self::Surface)
    }
    fn shells(self) -> bool {
        !matches!(self, Self::Voxel)
    }
    fn as_str(self) -> &'static str {
        match self {
            Self::Voxel => "voxel",
            Self::Surface => "surface",
            Self::Both => "both",
        }
    }
}

/// `local_refine` request. `printed` absent = a solid (CAD-ideal) result.
#[derive(serde::Deserialize)]
#[serde(rename_all = "camelCase")]
struct RefineOpts {
    x: f64,
    y: f64,
    z: f64,
    /// Box half-width in GLOBAL cells.
    half_cells: u32,
    /// 2 | 4 | 8.
    refine: u32,
    cell_cap: u32,
    /// The field the viewport is showing — decides which quantity is the
    /// headline and which one the attribution split is computed on.
    #[serde(default)]
    kind: String,
    /// "voxel" (default) | "surface" | "both" — see [`RefineMode`].
    #[serde(default)]
    mode: String,
    printed: Option<PrintedOpts>,
    /// §28: read a Solid voxel box with A1eq and gate a nested box (default
    /// on). `false` keeps the plain §27 reading.
    #[serde(default)]
    deep: Option<bool>,
}

/// Map a display field kind onto the three quantities a refinement reports.
/// Anything that is not a safety factor or a von Mises reads as σ₁ — the
/// quantity a textbook Kt and a max-normal-stress check are defined on.
fn normalize_refine_kind(kind: &str) -> &'static str {
    match kind {
        "sf" | "sfm" | "sfz" | "sfx" | "sfmx" | "sfzx" => "sf",
        "vm" | "svm" => "vm",
        _ => "s1",
    }
}

/// Which quantity the whole-model SURFACE reading (§27.6) plots for a given
/// display field. Only the stress family has a surface analogue: a displacement
/// or a density is not a traction-free surface state, and the criterion fields
/// (`sfx`/`sfmx`/`sfzx`) are a cell-scored quantity by definition. The front end
/// gates the chip on the same list — this is the backstop.
fn normalize_surface_kind(kind: &str) -> &'static str {
    match kind {
        "sf" | "sfm" | "sfz" => "sf",
        "vm" => "vm",
        "svm" => "svm",
        "sxx" => "sxx",
        "syy" => "syy",
        "szz" => "szz",
        "sxy" => "sxy",
        "syz" => "syz",
        "szx" => "szx",
        "s2" => "s2",
        "s3" => "s3",
        _ => "s1",
    }
}

/// See [`Model::sweep`]. Pixel layout (n per axis, roll fastest) is reported
/// by `orientation_sweep_begin`'s meta JSON; here only the flat dir list.
struct SweepCtx {
    field: filasim_core::orient::SweepField,
    dirs: Vec<[f32; 3]>,
}

/// One stashed solution for the result switcher: the displacement field and the
/// stress eps it was solved with (None = plain solid solve → grid.scale).
struct StashedResult {
    sol: Solution,
    eps: Option<Vec<f32>>,
}

/// Bed-peel reaction sampled as a 2D field over the build footprint (the coarse
/// build grid's z=0 node plane). `lift`/`shear` are `mx·my` flat arrays of
/// TRACTION in MPa (reaction force ÷ nodal tributary bed area — mesh-independent,
/// unlike the raw nodal force). lift = +Z, the part pulling up = peel; shear =
/// in-plane magnitude. `peel_field`/`peel_map` sample these, ramped to zero over
/// `falloff` mm of height. Uncalibrated — a relative indicator.
struct PeelField {
    mx: usize,
    my: usize,
    origin: [f64; 3],
    h: f64,
    lift: Vec<f32>,
    shear: Vec<f32>,
    falloff: f64,
}

fn err(e: impl std::fmt::Display) -> JsValue {
    JsValue::from_str(&e.to_string())
}

/// Patch ids computed on the original mesh, carried onto the subdivided
/// working mesh (each child inherits its parent triangle's patch).
fn remap_segmentation(orig: &Segmentation, parents: &[u32]) -> Segmentation {
    Segmentation {
        patch_of_tri: parents.iter().map(|&p| orig.patch_of_tri[p as usize]).collect(),
        patch_count: orig.patch_count,
    }
}

// ---- project (.filasim) binary serialization ----

const DESIGN_MAGIC: &[u8; 4] = b"SIGD";

fn put_u32(v: &mut Vec<u8>, x: u32) {
    v.extend_from_slice(&x.to_le_bytes());
}
fn put_f64(v: &mut Vec<u8>, x: f64) {
    v.extend_from_slice(&x.to_le_bytes());
}
fn put_f32s(v: &mut Vec<u8>, xs: &[f32]) {
    put_u32(v, xs.len() as u32);
    for &x in xs {
        v.extend_from_slice(&x.to_le_bytes());
    }
}
fn put_f64s(v: &mut Vec<u8>, xs: &[f64]) {
    put_u32(v, xs.len() as u32);
    for &x in xs {
        v.extend_from_slice(&x.to_le_bytes());
    }
}
fn put_bytes(v: &mut Vec<u8>, xs: &[u8]) {
    put_u32(v, xs.len() as u32);
    v.extend_from_slice(xs);
}

/// Cursor over a little-endian project blob with bounds-checked reads.
struct Reader<'a> {
    b: &'a [u8],
    p: usize,
}
impl<'a> Reader<'a> {
    fn new(b: &'a [u8]) -> Self {
        Self { b, p: 0 }
    }
    fn need(&self, n: usize) -> Result<(), JsValue> {
        if self.p + n > self.b.len() {
            return Err(err("project file is truncated or corrupt"));
        }
        Ok(())
    }
    fn u32(&mut self) -> Result<u32, JsValue> {
        self.need(4)?;
        let x = u32::from_le_bytes(self.b[self.p..self.p + 4].try_into().unwrap());
        self.p += 4;
        Ok(x)
    }
    fn byte(&mut self) -> Result<u8, JsValue> {
        self.need(1)?;
        let x = self.b[self.p];
        self.p += 1;
        Ok(x)
    }
    fn f64(&mut self) -> Result<f64, JsValue> {
        self.need(8)?;
        let x = f64::from_le_bytes(self.b[self.p..self.p + 8].try_into().unwrap());
        self.p += 8;
        Ok(x)
    }
    fn f32s(&mut self) -> Result<Vec<f32>, JsValue> {
        let n = self.u32()? as usize;
        self.need(n * 4)?;
        let mut out = Vec::with_capacity(n);
        for _ in 0..n {
            out.push(f32::from_le_bytes(self.b[self.p..self.p + 4].try_into().unwrap()));
            self.p += 4;
        }
        Ok(out)
    }
    fn f64s(&mut self) -> Result<Vec<f64>, JsValue> {
        let n = self.u32()? as usize;
        self.need(n * 8)?;
        let mut out = Vec::with_capacity(n);
        for _ in 0..n {
            out.push(f64::from_le_bytes(self.b[self.p..self.p + 8].try_into().unwrap()));
            self.p += 8;
        }
        Ok(out)
    }
    fn bytes(&mut self) -> Result<Vec<u8>, JsValue> {
        let n = self.u32()? as usize;
        self.need(n)?;
        let out = self.b[self.p..self.p + n].to_vec();
        self.p += n;
        Ok(out)
    }
    fn tag(&mut self, expect: &[u8; 4]) -> Result<(), JsValue> {
        self.need(4)?;
        if &self.b[self.p..self.p + 4] != expect {
            return Err(err("not a valid filaSim project (bad design magic)"));
        }
        self.p += 4;
        Ok(())
    }
}

/// Serialize the compact optimized design (density field + the inputs to
/// re-derive its regions and stress eps). No region meshes — they rebuild.
fn design_blob(opt: &OptOutput) -> Vec<u8> {
    let mut v = Vec::new();
    v.extend_from_slice(DESIGN_MAGIC);
    put_u32(&mut v, 1); // format version
    put_f64(&mut v, opt.base_density);
    put_f64(&mut v, opt.iso_threshold);
    put_f64(&mut v, opt.eval_exp);
    put_f64(&mut v, opt.eval_coeff);
    put_f64(&mut v, opt.wall_mm);
    put_f64(&mut v, opt.tb_mm);
    put_u32(&mut v, opt.perimeters);
    put_u32(&mut v, opt.top_bottom_layers);
    put_u32(&mut v, opt.smooth_iters);
    v.push(opt.solid as u8);
    v.push(opt.binary as u8);
    put_bytes(&mut v, opt.solid_pattern.as_deref().unwrap_or("").as_bytes());
    put_f64s(&mut v, &opt.centers);
    put_f32s(&mut v, &opt.x_binned);
    let xcont: Vec<f32> = opt.x_cont.iter().map(|&x| x as f32).collect();
    put_f32s(&mut v, &xcont);
    put_bytes(&mut v, &opt.bins);
    v
}

/// Read the manifest (project.json) out of a `.filasim` project file.
#[wasm_bindgen]
pub fn project_manifest(bytes: &[u8]) -> Result<String, JsValue> {
    let entries = filasim_core::zip::read_zip(bytes).map_err(|e| err(format!("{e:?}")))?;
    for (name, data) in entries {
        if name == "project.json" {
            return String::from_utf8(data).map_err(err);
        }
    }
    Err(err("not a filaSim project (no project.json)"))
}

/// Extract the embedded original model bytes from a project file.
#[wasm_bindgen]
pub fn project_model(bytes: &[u8]) -> Result<Vec<u8>, JsValue> {
    let entries = filasim_core::zip::read_zip(bytes).map_err(|e| err(format!("{e:?}")))?;
    for (name, data) in entries {
        if name.starts_with("model.") {
            return Ok(data);
        }
    }
    Err(err("project file has no embedded model"))
}

impl Model {
    /// Shared tail of every import path: refine the tessellation, build the
    /// default segmentation, and assemble the Model with its defaults. Called
    /// by `new` (bytes → `import_any`) and `from_mesh` (pre-tessellated STEP
    /// from meshStep, DESIGN §18) — keep it the ONLY place a Model is built so
    /// both paths stay behaviorally identical.
    fn from_import(
        mesh_orig: TriMesh,
        mesh_objects: usize,
        cad_face_of_orig: Option<Vec<u32>>,
        name: &str,
    ) -> Model {
        // Refine the display/analysis tessellation: edges capped at ~1/60 of
        // the diagonal so deflection curves are visible on coarse meshes.
        // Dense meshes pass through unchanged (160k-triangle budget).
        let (mesh, parents) = match mesh_orig.bounds() {
            Some((lo, hi)) => {
                let diag = ((hi[0] - lo[0]).powi(2)
                    + (hi[1] - lo[1]).powi(2)
                    + (hi[2] - lo[2]).powi(2))
                .sqrt();
                let target = diag / 60.0;
                if cad_face_of_orig.is_some() {
                    // STEP (via meshStep + from_mesh): longest-edge bisection
                    // as a safety cap — CAD tessellations can carry long thin
                    // triangles on developable faces; a barycentric split
                    // would shatter those into needles, so split only the
                    // long edge. meshStep meshes usually pass through.
                    mesh_orig.capped_edges(target, 160_000)
                } else {
                    mesh_orig.subdivided_with_parents(target, 160_000)
                }
            }
            None => (mesh_orig.clone(), (0..mesh_orig.len() as u32).collect()),
        };
        // Default surface patches: exact BREP faces for STEP (one-click CAD-face
        // picking), dihedral region-growing (10°) for STL/3MF.
        let seg = match &cad_face_of_orig {
            Some(fot) => remap_segmentation(&cad_segmentation(fot), &parents),
            None => remap_segmentation(&segment(&mesh_orig, 10.0), &parents),
        };
        let bodies = body_count(&mesh_orig);
        Model {
            mesh,
            mesh_orig,
            parents,
            name: name.to_string(),
            mesh_objects,
            bodies,
            seg,
            cad_face_of_orig,
            bcs: Vec::new(),
            load_cases: Vec::new(),
            settings: SolveSettings::default(),
            density: 1.24e-9,  // PLA
            strength: 50.0,    // PLA tensile, MPa
            strength_z: 35.0,  // PLA layer adhesion, MPa
            shear_strength_z: None, // derived 0.6·strength_z until measured
            layer_shear_on: true,
            accel: [0.0; 3],
            target_cells: 300_000,
            fixed_h: None,
            snap_wall: 0.0,
            composite_skin: false,
            smooth_stress: false,
            material_stress: true,
            surface_recovery: false,
            grid: None,
            solver_cache: None,
            solution: None,
            solution_eps: None,
            solution_ti: None,
            opt_eps: None,
            results: std::collections::HashMap::new(),
            opt: None,
            build_bonded: None,
            build_released: None,
            build_peel: None,
            sweep: None,
            refine: None,
            refine_pending_surface: None,
            gap_scan: None,
            build_grid: None,
            build_eps: None,
            build_eigen: [0.0; 3],
            transform_accum: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0],
        }
    }
}

#[wasm_bindgen]
impl Model {
    /// Parse STL (binary/ASCII) or 3MF (zip magic); segment at 10° (fine
    /// patches pick better; the slider re-segments live). STEP loads through
    /// `from_mesh` — tessellated JS-side by meshStep (DESIGN §18).
    #[wasm_bindgen(constructor)]
    pub fn new(bytes: &[u8], name: &str) -> Result<Model, JsValue> {
        let (mesh_orig, mesh_objects, cad_face_of_orig) = import_any(bytes)?;
        Ok(Self::from_import(mesh_orig, mesh_objects, cad_face_of_orig, name))
    }

    /// Pre-tessellated import (DESIGN §18): meshStep runs in a JS import
    /// worker and hands over an indexed mesh (mm, welded) with per-triangle
    /// CAD-face and solid ids. Both id arrays must be DENSE indices — the JS
    /// side densifies the STEP entity record numbers and keeps the dense→
    /// entity-id tables for persistence, so `cad_segmentation`'s max+1 patch
    /// sizing stays bounded by the real face count. Refinement + segmentation
    /// are identical to the bytes path with CAD faces present.
    pub fn from_mesh(
        positions: &[f32],
        indices: &[u32],
        face_of_tri: &[u32],
        solid_of_tri: &[u32],
        name: &str,
    ) -> Result<Model, JsValue> {
        if positions.len() % 3 != 0 {
            return Err(err("positions length must be a multiple of 3"));
        }
        if indices.len() % 3 != 0 {
            return Err(err("indices length must be a multiple of 3"));
        }
        let ntri = indices.len() / 3;
        if ntri == 0 {
            return Err(err("mesh has no triangles"));
        }
        if face_of_tri.len() != ntri {
            return Err(err("face_of_tri length must equal the triangle count"));
        }
        if !solid_of_tri.is_empty() && solid_of_tri.len() != ntri {
            return Err(err("solid_of_tri length must equal the triangle count"));
        }
        let nvert = positions.len() / 3;
        let mut tris: Vec<[f32; 9]> = Vec::with_capacity(ntri);
        for t in 0..ntri {
            let mut tri = [0f32; 9];
            for v in 0..3 {
                let i = indices[3 * t + v] as usize;
                if i >= nvert {
                    return Err(err("triangle index out of range"));
                }
                tri[3 * v..3 * v + 3].copy_from_slice(&positions[3 * i..3 * i + 3]);
            }
            tris.push(tri);
        }
        let mesh_orig = TriMesh { tris };
        // Distinct-solid count plays the mesh-object role (UI warns > 1 only
        // for 3MF; the geometric `body_count` drives the multi-body warning).
        let objects = solid_of_tri.iter().copied().max().map_or(1, |m| m as usize + 1);
        Ok(Self::from_import(mesh_orig, objects, Some(face_of_tri.to_vec()), name))
    }

    /// Number of mesh objects found in the imported file (UI warns when >1).
    pub fn mesh_object_count(&self) -> u32 {
        self.mesh_objects as u32
    }

    /// Disconnected solid bodies in the working mesh (cavity shells and debris
    /// don't count). UI warns when > 1 — the solver can't join separate bodies.
    pub fn body_count(&self) -> u32 {
        self.bodies as u32
    }

    pub fn triangle_count(&self) -> u32 {
        self.mesh.len() as u32
    }

    /// Triangle soup positions, 9 floats per triangle (three.js non-indexed).
    pub fn positions(&self) -> Vec<f32> {
        let mut out = Vec::with_capacity(self.mesh.tris.len() * 9);
        for t in &self.mesh.tris {
            out.extend_from_slice(t);
        }
        out
    }

    /// ORIGINAL (as-imported) tessellation as a triangle soup, 9 floats per
    /// triangle. It follows every `transform` like the working mesh, but is
    /// NOT display-refined — the refinement is non-conforming (T-junctions),
    /// so viewport edge detection must run on THIS mesh (a T-junction edge
    /// has no exact partner and either paints noise or hides real creases).
    pub fn original_positions(&self) -> Vec<f32> {
        let mut out = Vec::with_capacity(self.mesh_orig.tris.len() * 9);
        for t in &self.mesh_orig.tris {
            out.extend_from_slice(t);
        }
        out
    }

    /// ORIGINAL (as-imported) triangle index per working-mesh triangle — the
    /// display-refinement parent map (identity when no refinement ran). The
    /// exact display→source identity assembly bookkeeping needs; JS must not
    /// reconstruct it geometrically (the refinement's triangle order is an
    /// implementation detail no walk should depend on).
    pub fn refinement_parents(&self) -> Vec<u32> {
        self.parents.clone()
    }

    /// Patch id per triangle.
    pub fn patch_ids(&self) -> Vec<u32> {
        self.seg.patch_of_tri.clone()
    }

    pub fn patch_count(&self) -> u32 {
        self.seg.patch_count as u32
    }

    /// Rigid-transform the part in place: p' = R·p + t with `m` =
    /// [r00,r01,r02, r10,r11,r12, r20,r21,r22, tx,ty,tz] (row-major R, mm t).
    /// Both the working and the original tessellation move, so exports carry
    /// the print orientation. Segmentation patches and BC triangle lists are
    /// index-based and survive; the grid and every result drop. Z stays the
    /// build direction — this is how the user orients the print.
    pub fn transform(&mut self, m: &[f64]) -> Result<(), JsValue> {
        if m.len() != 12 {
            return Err(err("transform expects 12 values (3x3 row-major + translation)"));
        }
        let apply = |mesh: &mut TriMesh| {
            for t in mesh.tris.iter_mut() {
                for v in 0..3 {
                    let p = [t[3 * v] as f64, t[3 * v + 1] as f64, t[3 * v + 2] as f64];
                    for r in 0..3 {
                        t[3 * v + r] =
                            (m[3 * r] * p[0] + m[3 * r + 1] * p[1] + m[3 * r + 2] * p[2] + m[9 + r])
                                as f32;
                    }
                }
            }
        };
        apply(&mut self.mesh);
        apply(&mut self.mesh_orig);
        // Compose into the cumulative orientation (this transform applied AFTER
        // the accumulated one): R' = Rm·Ra, t' = Rm·ta + tm.
        let a = self.transform_accum;
        let mut na = [0f64; 12];
        for r in 0..3 {
            for c in 0..3 {
                na[3 * r + c] = m[3 * r] * a[c] + m[3 * r + 1] * a[3 + c] + m[3 * r + 2] * a[6 + c];
            }
            na[9 + r] = m[3 * r] * a[9] + m[3 * r + 1] * a[10] + m[3 * r + 2] * a[11] + m[9 + r];
        }
        self.transform_accum = na;
        self.grid = None;
        self.solver_cache = None;
        self.solution = None;
        self.solution_eps = None;
        self.solution_ti = None;
        self.opt = None;
        self.results.clear(); // geometry moved — stashed results no longer align
        self.sweep = None;
        self.refine = None;
        self.refine_pending_surface = None;
        Ok(())
    }

    /// Cumulative orientation transform since import (for project save).
    pub fn transform_matrix(&self) -> Vec<f64> {
        self.transform_accum.to_vec()
    }

    /// Re-run segmentation with a different crease angle (degrees). Switches the
    /// surface patches back to dihedral region-growing (away from CAD faces).
    pub fn resegment(&mut self, angle_deg: f64) {
        self.seg =
            remap_segmentation(&segment(&self.mesh_orig, angle_deg.clamp(1.0, 89.0)), &self.parents);
    }

    /// True when this model was imported from STEP and exact BREP faces are
    /// available as a surface-patch source.
    pub fn has_cad_faces(&self) -> bool {
        self.cad_face_of_orig.is_some()
    }

    /// Switch surface patches to the STEP file's exact BREP faces (one patch per
    /// CAD face). No-op for STL/3MF models.
    pub fn use_cad_faces(&mut self) {
        if let Some(fot) = self.cad_face_of_orig.clone() {
            self.seg = remap_segmentation(&cad_segmentation(&fot), &self.parents);
        }
    }

    /// [lox, loy, loz, hix, hiy, hiz] in mm.
    pub fn bbox(&self) -> Vec<f64> {
        match self.mesh.bounds() {
            Some((lo, hi)) => vec![lo[0], lo[1], lo[2], hi[0], hi[1], hi[2]],
            None => vec![0.0; 6],
        }
    }

    /// e0 in MPa, density in g/cm³, strengths in MPa (in-layer tensile and
    /// layer-adhesion / cross-layer). `shear_strength_z_mpa` is the interlayer
    /// SHEAR strength; pass undefined/None to derive it as 0.6·strength_z.
    pub fn set_material(
        &mut self,
        e0: f64,
        nu: f64,
        density_g_cm3: f64,
        strength_mpa: f64,
        strength_z_mpa: f64,
        shear_strength_z_mpa: Option<f64>,
    ) {
        self.settings.e0 = e0;
        self.settings.nu = nu;
        self.density = density_g_cm3 * 1e-9;
        self.strength = strength_mpa.max(0.1);
        self.strength_z = strength_z_mpa.max(0.1);
        self.shear_strength_z = shear_strength_z_mpa.map(|v| v.max(0.1));
        self.solution = None;
        self.opt = None;
    }

    /// Effective interlayer shear strength (MPa): the measured value if set,
    /// else the DESIGN §15 default 0.6·strength_z. INFINITE when the shear
    /// term is toggled off — every consumer's τ term vanishes identically.
    fn shear_strength_z_eff(&self) -> f64 {
        if !self.layer_shear_on {
            return f64::INFINITY;
        }
        self.shear_strength_z.unwrap_or(0.6 * self.strength_z)
    }

    /// Toggle the shear term of the layer criterion (display-side derived —
    /// affects `sfz`/`sf` fields, the orientation sweep and its preview; the
    /// solution stays valid).
    pub fn set_layer_shear(&mut self, on: bool) {
        self.layer_shear_on = on;
    }

    /// Set the active world acceleration (mm/s²) for self-weight + remote masses
    /// (DESIGN §16). The worker resolves each load step's active acceleration
    /// entities to ONE summed vector and sets it here before solving; `[0,0,0]`
    /// clears the inertial load. Invalidates the cached solution/design.
    pub fn set_accel(&mut self, ax: f64, ay: f64, az: f64) {
        self.accel = [ax, ay, az];
        self.solution = None;
        self.opt = None;
    }

    pub fn set_resolution(&mut self, target_cells: u32) {
        let clamped = target_cells.clamp(10_000, 4_000_000);
        if clamped != self.target_cells || self.fixed_h.is_some() {
            self.target_cells = clamped;
            self.fixed_h = None; // back to auto (part-volume) sizing
            self.grid = None;
            self.solution = None;
            self.opt = None;
        }
    }

    /// Custom resolution: pin the analysis cell size to exactly `h` mm (still
    /// snapped to the wall when snapping is on), bypassing the automatic
    /// part-volume sizing. Clamped to a sane range; capped by the cell budget.
    pub fn set_voxel_size(&mut self, h: f64) {
        let h = h.clamp(0.02, 50.0);
        if self.fixed_h != Some(h) {
            self.fixed_h = Some(h);
            self.grid = None;
            self.solution = None;
            self.opt = None;
        }
    }

    /// Snap the voxel size to an integer fraction of the wall thickness
    /// (h = wall/k) so the printed skin is exactly k cell layers on flat
    /// faces. 0 disables. Changing the value invalidates grid and results.
    pub fn set_snap_wall(&mut self, wall_mm: f64) {
        let w = if wall_mm > 0.0 { wall_mm.clamp(WALL_MM.0, WALL_MM.1) } else { 0.0 };
        if (w - self.snap_wall).abs() > 1e-9 {
            self.snap_wall = w;
            self.grid = None;
            self.solution = None;
            self.solution_eps = None;
        self.solution_ti = None;
            self.opt = None;
        }
    }

    /// Composite skin on/off (see the `composite_skin` field). The grid
    /// itself is unaffected — only results depend on the classification.
    pub fn set_composite_skin(&mut self, on: bool) {
        if on != self.composite_skin {
            self.composite_skin = on;
            self.solution = None;
            self.solution_eps = None;
        self.solution_ti = None;
            self.opt = None;
            // Skin/design split changes → the optimized stiffness field (same
            // cell count, different values) is stale; the length guard in
            // solve_optimized can't see this, so drop it here.
            self.opt_eps = None;
        }
    }

    /// Smoothed stress display on/off (see the `smooth_stress` field).
    /// Pure post-processing: the solution stays valid, fields are simply
    /// recomputed on the next fetch.
    pub fn set_smooth_stress(&mut self, on: bool) {
        self.smooth_stress = on;
    }

    /// Material (occupancy-decoupled) stress display on/off (see the
    /// `material_stress` field). Pure post-processing: the solution stays valid,
    /// fields are recomputed on the next fetch; the safety factor is unaffected.
    pub fn set_material_stress(&mut self, on: bool) {
        self.material_stress = on;
    }

    /// Surface recovery on/off (see the `surface_recovery` field). Pure
    /// post-processing: the solution stays valid, fields are recomputed on the
    /// next fetch. Off reproduces the pre-2026-08 read-back exactly.
    pub fn set_surface_recovery(&mut self, on: bool) {
        self.surface_recovery = on;
    }

    pub fn clear_bcs(&mut self) {
        self.bcs.clear();
        self.solution = None;
        self.opt = None;
    }

    /// Drop all registered multi-load optimization cases (DESIGN §13). The front
    /// end calls this before EACH optimize, then `add_load_case` per included
    /// step (none ⇒ single-load).
    pub fn clear_load_cases(&mut self) {
        self.load_cases.clear();
    }

    /// Snapshot the CURRENT `bcs` (+ the active acceleration `set_bcs` resolved
    /// for this step) as a weighted load case for the multi-load optimizer. Call
    /// after `set_bcs`/`add_*` have populated this step's BCs. The accel snapshot
    /// lets the optimizer recompute each case's design-dependent self-weight
    /// (DESIGN §16 dec. 4).
    pub fn add_load_case(&mut self, weight: f64) {
        self.load_cases.push((self.bcs.clone(), weight.max(0.0), self.accel));
    }

    pub fn add_fixed(&mut self, tris: &[u32]) {
        self.bcs.push(BcSpec { kind: BcKind::Fixed, tris: tris.to_vec() });
        self.solution = None;
        self.opt = None;
    }

    pub fn add_frictionless(&mut self, tris: &[u32]) {
        self.bcs.push(BcSpec { kind: BcKind::Frictionless, tris: tris.to_vec() });
        self.solution = None;
        self.opt = None;
    }

    /// Displacement support: prescribe the selected global axes (x/y/z) to a
    /// value in mm (0 = pin to zero), leaving the unselected ones free.
    #[allow(clippy::too_many_arguments)]
    pub fn add_displacement(
        &mut self,
        tris: &[u32],
        fx: bool,
        fy: bool,
        fz: bool,
        vx: f64,
        vy: f64,
        vz: f64,
    ) {
        self.bcs.push(BcSpec {
            kind: BcKind::Displacement([fx, fy, fz], [vx, vy, vz]),
            tris: tris.to_vec(),
        });
        self.solution = None;
        self.opt = None;
    }

    /// Cylindrical support: lock any subset of the LOCAL cylinder directions of
    /// a cylindrical selection — radial / tangential / axial (Ansys-style). The
    /// selection is fitted to a cylinder; each locked direction gets stiff
    /// penalty springs per node. Radial+axial with tangential free = a journal
    /// bearing (the part can still turn about the axis).
    pub fn add_cylindrical(&mut self, tris: &[u32], radial: bool, tangential: bool, axial: bool) {
        self.bcs.push(BcSpec {
            kind: BcKind::Cylindrical([radial, tangential, axial]),
            tris: tris.to_vec(),
        });
        self.solution = None;
        self.opt = None;
    }

    /// Elastic ("soft") support: Winkler foundation, bedding modulus k in
    /// N/mm³ (surface pressure per unit displacement, σ = k·u).
    pub fn add_elastic(&mut self, tris: &[u32], k: f64) {
        self.bcs.push(BcSpec { kind: BcKind::Elastic(k.clamp(1e-4, 1e7)), tris: tris.to_vec() });
        self.solution = None;
        self.opt = None;
    }

    pub fn add_force(&mut self, tris: &[u32], fx: f64, fy: f64, fz: f64) {
        self.bcs.push(BcSpec { kind: BcKind::Force([fx, fy, fz]), tris: tris.to_vec() });
        self.solution = None;
        self.opt = None;
    }

    pub fn add_pressure(&mut self, tris: &[u32], mpa: f64) {
        self.bcs.push(BcSpec { kind: BcKind::Pressure(mpa), tris: tris.to_vec() });
        self.solution = None;
        self.opt = None;
    }

    /// Bearing load (N): radial force on a cylindrical bore, cosine-distributed
    /// over the loaded half (Ansys-style). Axial component is rejected.
    pub fn add_bearing(&mut self, tris: &[u32], fx: f64, fy: f64, fz: f64) {
        self.bcs.push(BcSpec { kind: BcKind::Bearing([fx, fy, fz]), tris: tris.to_vec() });
        self.solution = None;
        self.opt = None;
    }

    /// Moment (N·mm): deformable distributed couple over the selection.
    pub fn add_moment(&mut self, tris: &[u32], mx: f64, my: f64, mz: f64) {
        self.bcs.push(BcSpec { kind: BcKind::Moment([mx, my, mz]), tris: tris.to_vec() });
        self.solution = None;
        self.opt = None;
    }

    /// Remote point mass (DESIGN §16): a component of `mass` TONNE with its CG at
    /// world `(px,py,pz)` mm, bolted to the selected patch. `rigid` picks the
    /// mount: DEFORMABLE (false) loads the patch with F = m·a + the transported
    /// couple (p − c) × F, adding no stiffness; RIGID (true, milestone 4) also
    /// stiffens the patch by tying it to a 6-DOF master at the CG (the load then
    /// distributes by the rigidity kinematics). Inert (load-wise) with no accel;
    /// the rigid stiffness is present regardless.
    pub fn add_mass(&mut self, tris: &[u32], px: f64, py: f64, pz: f64, mass: f64, rigid: bool) {
        self.bcs.push(BcSpec {
            kind: BcKind::Mass { point: [px, py, pz], mass, rigid },
            tris: tris.to_vec(),
        });
        self.solution = None;
        self.opt = None;
    }

    /// Fit a triangle selection to a cylinder and return the result as JSON:
    /// `{ok, axis:[3], point:[3], radius, residual}`. `ok` is true only when the
    /// cylindricity residual is within tolerance — the front end uses it to
    /// accept/reject a bearing-load selection and to draw the axis glyph.
    pub fn fit_cylinder(&self, tris: &[u32]) -> String {
        match filasim_core::attach::fit_selection_cylinder(&self.mesh, tris) {
            Some(c) => {
                let ok = c.residual.is_finite() && c.residual <= filasim_core::cylinder::DEFAULT_TOL;
                format!(
                    "{{\"ok\":{},\"axis\":[{},{},{}],\"point\":[{},{},{}],\"radius\":{},\"residual\":{}}}",
                    ok,
                    c.axis[0], c.axis[1], c.axis[2],
                    c.point[0], c.point[1], c.point[2],
                    c.radius, c.residual
                )
            }
            None => "{\"ok\":false,\"axis\":[0,0,1],\"point\":[0,0,0],\"radius\":0,\"residual\":null}"
                .to_string(),
        }
    }

    fn ensure_grid(&mut self) -> Result<(), JsValue> {
        if self.grid.is_some() {
            return Ok(());
        }
        // A grid rebuild means any cached optimized stiffness field no longer
        // matches the cell layout — drop it (re-optimizing sets a fresh one).
        self.opt_eps = None;
        // Build-sim states are tied to the old cell layout too.
        self.build_bonded = None;
        self.build_released = None;
        self.build_peel = None;
        self.build_grid = None;
        self.build_eps = None;
        // Any live refinement was driven by a solution on the OLD grid.
        self.refine = None;
        // Voxelize the ORIGINAL import, not `self.mesh`. `self.mesh` is the
        // display-refined tessellation (each face split into coplanar
        // sub-triangles so deflection curves render smoothly) — that subdivision
        // leaves the surface geometry, and hence the winding number, unchanged,
        // so it only inflates the per-cell near-field triangle count the
        // occupancy pass has to integrate. The coarse original gives the
        // identical classification far faster.
        let grid = VoxelGrid::voxelize(&self.mesh_orig, self.analysis_h()?);
        if grid.solid_count() == 0 {
            return Err(err("voxelization produced no solid cells — model too thin for this resolution"));
        }
        let (padded, levels) = pad_for_levels(&grid, self.settings.max_levels);
        self.grid = Some((padded, levels));
        self.gap_scan = None; // §28.6: scanned against the grid it was made for
        Ok(())
    }

    /// DESIGN §28.6: build the thin-gap scan for the current grid if needed.
    fn ensure_gap_scan(&mut self) -> Result<(), JsValue> {
        if self.gap_scan.is_some() {
            return Ok(());
        }
        let (grid, _) = self.grid.as_ref().ok_or_else(|| err("no grid"))?;
        let bvh = filasim_core::bvh::WindingBvh::build(&self.mesh);
        self.gap_scan = Some(filasim_core::thingap::scan(&self.mesh, &bvh, grid));
        Ok(())
    }

    /// The §28.6 block of a refine card: the scan summed over the FIRST box.
    fn gap_box_json(&self, lo: [f64; 3], hi: [f64; 3]) -> serde_json::Value {
        match &self.gap_scan {
            Some(scan) => gap_summary_json(&scan.summary_in(lo, hi), scan.h),
            None => serde_json::Value::Null,
        }
    }

    /// DESIGN §28.6, shown on request: the centres of the analysis cells that
    /// leave the in-body gaps unresolved (`thingap::critical_cells`), xyz per
    /// cell, for the Mesh view to paint red. At most 200 000 cells.
    pub fn gap_cells(&mut self) -> Result<Vec<f32>, JsValue> {
        self.ensure_gap_scan()?;
        let (grid, _) = self.grid.as_ref().ok_or_else(|| err("no grid"))?;
        let scan = self.gap_scan.as_ref().ok_or_else(|| err("no gap scan"))?;
        let cells = filasim_core::thingap::critical_cells(scan, grid, 200_000);
        let mut out = Vec::with_capacity(3 * cells.len());
        for ci in cells {
            let (x, y, z) = (ci % grid.nx, (ci / grid.nx) % grid.ny, ci / (grid.nx * grid.ny));
            for (d, i) in [x, y, z].into_iter().enumerate() {
                out.push((grid.origin[d] + (i as f64 + 0.5) * grid.h) as f32);
            }
        }
        Ok(out)
    }

    /// DESIGN §28.6 dec. 19: the thin-gap summary over the whole part for the
    /// result notice — in-body gaps the analysis grid has fewer than three
    /// cells across (flagged), and gaps between bodies (information: what the
    /// grid bonds, what it leaves open). Needs a grid (any solve builds one).
    /// `ms` is the scan's own time (0 when it was cached).
    pub fn gap_report(&mut self) -> Result<String, JsValue> {
        let t0 = js_sys::Date::now();
        self.ensure_gap_scan()?;
        let ms = js_sys::Date::now() - t0;
        let scan = self.gap_scan.as_ref().ok_or_else(|| err("no gap scan"))?;
        let mut j = gap_summary_json(&scan.summary(), scan.h);
        j["ms"] = serde_json::json!(ms);
        j["sites"] = serde_json::json!(scan.sites.len());
        Ok(j.to_string())
    }

    /// The analysis cell size `h` (mm) for the current resolution setting.
    /// Sizes the grid from the part's ACTUAL volume so a part that fills only
    /// part of its bounding box still gets ~target solid cells. A floor at 2% of
    /// the bbox guards degenerate/open meshes whose signed volume is near zero
    /// from exploding the cell count. Shared by `ensure_grid` and the build sim
    /// (which scales it up for a coarser grid).
    fn analysis_h(&self) -> Result<f64, JsValue> {
        let (lo, hi) = self.mesh.bounds().ok_or_else(|| err("empty mesh"))?;
        let bbox_vol =
            (hi[0] - lo[0]).max(1e-6) * (hi[1] - lo[1]).max(1e-6) * (hi[2] - lo[2]).max(1e-6);
        let h = if let Some(fh) = self.fixed_h {
            // Custom mode: the user's exact cell size, snapped to the wall when
            // snapping is on, floored so it can't blow the cell budget.
            let h = if self.snap_wall > 0.0 {
                let k = (self.snap_wall / fh).round().max(1.0);
                (self.snap_wall / k).max(1e-3)
            } else {
                fh
            };
            h.max((bbox_vol / 4_000_000.0).cbrt())
        } else {
            let part_vol = self.mesh.volume().abs();
            let fill_vol = if part_vol.is_finite() && part_vol > 1e-9 {
                part_vol.clamp(bbox_vol * 0.02, bbox_vol)
            } else {
                bbox_vol
            };
            filasim_core::voxel::pick_voxel_size(
                fill_vol,
                bbox_vol,
                self.target_cells as f64,
                self.snap_wall,
            )
        };
        Ok(h)
    }

    /// JSON: { nx, ny, nz, h, cells, solid }
    pub fn voxel_info(&mut self) -> Result<String, JsValue> {
        self.ensure_grid()?;
        let (g, _) = self.grid.as_ref().unwrap();
        Ok(serde_json::json!({
            "nx": g.nx, "ny": g.ny, "nz": g.nz, "h": g.h,
            "cells": g.cell_count(), "solid": g.solid_count(),
        })
        .to_string())
    }

    /// Assemble the inertial body load for a solve whose per-cell material
    /// volume fraction is `vfrac` (DESIGN §16 dec. 3). `None` when no
    /// acceleration is active, so the accel-free path stays byte-identical.
    fn body_arg<'a>(&self, vfrac: &'a [f32]) -> Option<BodyLoad<'a>> {
        if self.accel != [0.0; 3] {
            Some(BodyLoad { accel: self.accel, density: self.density, vfrac })
        } else {
            None
        }
    }

    /// MASS-ONLY body load for the OPTIMIZER (DESIGN §16 dec. 4): an empty vfrac
    /// realizes remote point masses (F = m·a, design-independent) and marks solid
    /// cells for the RBM check, but skips the distributed self-weight FORCE — the
    /// optimizer recomputes that from the live density each SIMP iteration.
    /// `None` when no acceleration is active (byte-identical no-body path).
    fn mass_only_body(accel: [f64; 3], density: f64) -> Option<BodyLoad<'static>> {
        if accel != [0.0; 3] {
            Some(BodyLoad { accel, density, vfrac: &[] })
        } else {
            None
        }
    }

    /// The optimizer's per-case design-dependent self-weight descriptor
    /// (recomputed every SIMP iteration). `None` when no acceleration is active.
    fn opt_body_accel(accel: [f64; 3], density: f64) -> Option<filasim_core::simp::BodyAccel> {
        if accel != [0.0; 3] {
            Some(filasim_core::simp::BodyAccel { accel, density })
        } else {
            None
        }
    }

    /// Island + rigid-body-mode check. JSON CheckReport.
    pub fn check(&mut self) -> Result<String, JsValue> {
        self.ensure_grid()?;
        let (grid, _) = self.grid.as_ref().unwrap();
        // Occupancy is enough for the RBM has-loads flag — any solid cell under
        // an active accel carries self-weight (dec. 11); the magnitude is moot.
        let asm = assemble(&self.mesh, grid, &self.bcs, self.body_arg(&grid.scale), &self.settings)
            .map_err(err)?;
        let report = check_problem(grid, &asm);
        let comps: Vec<serde_json::Value> = report
            .components
            .iter()
            .map(|c| {
                serde_json::json!({
                    "cells": c.cells,
                    "constrained": c.constrained,
                    "lambdaRatio": c.lambda_ratio,
                    "hasLoads": c.has_loads,
                    "mode": c.mode.as_ref().map(|m| serde_json::json!({
                        "t": m.t, "r": m.r, "center": m.center,
                    })),
                })
            })
            .collect();
        Ok(serde_json::json!({
            "ok": report.ok,
            "islandCount": report.island_count,
            "components": comps,
        })
        .to_string())
    }

    /// Run the static solve. JSON: { iterations, relResidual, maxDisplacement }.
    pub fn solve(&mut self) -> Result<String, JsValue> {
        self.ensure_grid()?;
        let (grid, levels) = self.grid.as_ref().unwrap();
        // Plain solid solve: eps = grid occupancy, so self-weight uses the same
        // occupancy field for its per-cell material volume fraction.
        let asm = assemble(&self.mesh, grid, &self.bcs, self.body_arg(&grid.scale), &self.settings)
            .map_err(err)?;
        let report = check_problem(grid, &asm);
        if !report.ok {
            return Err(err("model is under-constrained — run check() for details"));
        }
        let sol = solve_nodes_cached(&mut self.solver_cache, grid, *levels, &asm.problem, &self.settings)
            .map_err(err)?;
        let out = serde_json::json!({
            "iterations": sol.iterations,
            "relResidual": sol.rel_residual,
            "converged": sol.converged,
            "maxDisplacement": sol.max_displacement(),
            // MGCG relative-residual convergence target — the live plot's limit.
            "tol": self.settings.tol,
            // Per-MGCG-iteration relative residual (element 0 = initial) —
            // the nerd-log convergence plot.
            "residuals": sol.residuals.clone(),
        })
        .to_string();
        self.solution = Some(sol);
        self.solution_eps = None;
        self.solution_ti = None; // plain solid solve: eps = grid.scale
        Ok(out)
    }

    /// FDM build simulation (inherent strain, see `filasim_core::buildsim`): predict
    /// warping + bed peel from the current voxelization. Ignores structural BCs —
    /// the only "loads" are the per-layer eigenstrain and the build plate. Leaves
    /// the chosen state (released = off-bed sprung shape, or bonded) as the live
    /// solution, so `vertex_displacements()` maps the warp onto the REAL mesh and
    /// the existing deformed view renders it. JSON: max displacements + peel peaks.
    /// `on_layer(layersDone, totalLayers, displacements)` is called per activated
    /// layer for the live progress bar + warp preview. `displacements` is the
    /// accumulating bonded warp mapped onto the mesh, but only on throttled frames
    /// (~30 over the build); it is an empty array on the other layers (progress-
    /// only). A stopped run (cancel flag) propagates as an error.
    pub fn solve_build_sim(
        &mut self,
        opts_json: &str,
        on_layer: &js_sys::Function,
    ) -> Result<String, JsValue> {
        let opts: BuildSimOpts = serde_json::from_str(opts_json).map_err(err)?;
        let eigen = [opts.shrink, opts.shrink, opts.shrink_z.unwrap_or(opts.shrink)];
        let exag = opts.exaggeration;
        // The sequential build does one multigrid solve PER layer, so cell count
        // drives the cost. Run on a deliberately COARSER grid than analysis:
        // cbrt(2) ≈ 1.26× the cell size → ~half the cells. The warp shape is
        // resolution-robust, so this buys a much faster preview cheaply. (Kept
        // local — never touches self.grid / opt_eps, which stay at analysis res.)
        let h_build = self.analysis_h()? * 2f64.cbrt();
        // Coarse original, not `self.mesh` — see the note in `ensure_grid`:
        // display subdivision doesn't change the winding number, only the cost.
        let braw = VoxelGrid::voxelize(&self.mesh_orig, h_build);
        if braw.solid_count() == 0 {
            return Err(err("voxelization produced no solid cells — model too thin for this resolution"));
        }
        let (grid, _levels) = pad_for_levels(&braw, self.settings.max_levels);
        // Drive the build sim with the as-printed infill density when an
        // optimized design exists (sparse infill is softer AND lays down less
        // contracting material — both scale by the same per-cell eps). The
        // optimized field lives on the FINER analysis grid, so resample it onto
        // the coarse build grid. Falls back to the solid hull when nothing has
        // been optimized.
        let eps_override: Option<Vec<f32>> = match (&self.opt_eps, &self.grid) {
            (Some(fine_eps), Some((fine, _))) => Some(resample_eps(fine, fine_eps, &grid)),
            _ => None,
        };
        let density_aware = eps_override.is_some();
        // Yield stress (>0) turns on the plastic correction so the released warp
        // responds to geometry/infill density (otherwise a uniform eigenstrain
        // releases to the same density-blind compatible shrink).
        let yield_strength = (opts.yield_strength > 0.0).then_some(opts.yield_strength);
        let ladder = opts.ladder();
        let r = filasim_core::buildsim::solve_build_progress(
            &grid,
            eigen,
            &self.settings,
            eps_override.as_deref(),
            yield_strength,
            ladder.as_ref(),
            |done, total, sol| {
                // Throttle the (expensive) hull build to ~30 preview frames. On
                // sent frames the payload is the deformed ACTIVATED voxel hull
                // (positions + normalised |u| + max |u|); empty otherwise.
                let stride = (total / 30).max(1);
                let (pos, mags, maxu) = if done == total || done % stride == 0 {
                    deformed_activated_hull(&grid, sol, exag)
                } else {
                    (Vec::new(), Vec::new(), 0.0)
                };
                let args = js_sys::Array::new();
                args.push(&JsValue::from(done as u32));
                args.push(&JsValue::from(total as u32));
                args.push(&JsValue::from(js_sys::Float32Array::from(pos.as_slice())));
                args.push(&JsValue::from(js_sys::Float32Array::from(mags.as_slice())));
                args.push(&JsValue::from(maxu));
                let _ = on_layer.apply(&JsValue::NULL, &args);
            },
        )
        .map_err(err)?;

        // Lay the bed reactions out as a 2D lift/shear field over the footprint
        // (the z=0 node plane of the coarse build grid) for the peel-risk view.
        // Convert each NODAL reaction force to a TRACTION (stress) by dividing by
        // the node's tributary bed area — the mesh-INDEPENDENT quantity: a finer
        // grid splits the same total reaction over more nodes (force per node
        // shrinks ∝ area) but the traction converges. Tributary area = (number of
        // adjacent bottom-layer solid cells) × h²/4. Units: N/mm² = MPa.
        let (nx, ny) = (grid.nx, grid.ny);
        let (mx, my) = (nx + 1, ny + 1);
        let cell_area = (grid.h * grid.h) as f32;
        let mut lift = vec![0f32; mx * my];
        let mut shear = vec![0f32; mx * my];
        for (n, rv) in &r.bed_reaction {
            let i = *n as usize; // z=0 plane: i = iy*mx + ix
            if i >= mx * my {
                continue;
            }
            let (ix, iy) = (i % mx, i / mx);
            let mut cells = 0u32;
            for (ox, oy) in [(-1i64, -1i64), (0, -1), (-1, 0), (0, 0)] {
                let (cx, cy) = (ix as i64 + ox, iy as i64 + oy);
                if cx >= 0
                    && cy >= 0
                    && cx < nx as i64
                    && cy < ny as i64
                    && grid.scale[cy as usize * nx + cx as usize] > 0.0
                {
                    cells += 1;
                }
            }
            let area = cells as f32 * cell_area * 0.25;
            if area <= 0.0 {
                continue;
            }
            lift[i] = rv[2] as f32 / area;
            shear[i] = (rv[0] * rv[0] + rv[1] * rv[1]).sqrt() as f32 / area;
        }
        let mut peak_lift = 0f64;
        let mut peak_shear = 0f64;
        for i in 0..mx * my {
            peak_lift = peak_lift.max(lift[i] as f64);
            peak_shear = peak_shear.max(shear[i] as f64);
        }
        self.build_peel = Some(PeelField {
            mx,
            my,
            origin: grid.origin,
            h: grid.h,
            lift,
            shear,
            // Ramp the risk to zero over the first ~5 coarse layers, capped so a
            // short part still fades within itself.
            falloff: (grid.h * 5.0).min(0.3 * grid.nz as f64 * grid.h).max(grid.h),
        });
        let (bonded_max, released_max) = (r.bonded.max_displacement(), r.released.max_displacement());
        let iters_max = r.iters.iter().copied().max().unwrap_or(0);
        let iters_mean = if r.iters.is_empty() {
            0.0
        } else {
            r.iters.iter().sum::<usize>() as f64 / r.iters.len() as f64
        };
        let cells = grid.solid_count();
        let (gnx, gny, gnz, gh) = (grid.nx, grid.ny, grid.nz, grid.h);
        // Keep the coarse grid + the eps/eigen it was solved with so residual
        // print-stress fields can be evaluated on the SAME grid + state later.
        self.build_eps = Some(eps_override.unwrap_or_else(|| filasim_core::solve::grid_eps(&grid)));
        self.build_eigen = eigen;
        self.build_grid = Some(grid);
        // Keep BOTH states so the UI can flip on bed ⇄ released with no re-solve.
        self.build_bonded = Some(r.bonded);
        self.build_released = Some(r.released);
        let sol = self.build_state_solution(&opts.state).clone();
        let out = serde_json::json!({
            "maxDisplacement": sol.max_displacement(),
            "bondedMax": bonded_max,
            "releasedMax": released_max,
            "peakLift": peak_lift,
            "peakShear": peak_shear,
            "layers": r.iters.len(),
            "itersMax": iters_max,
            "itersMean": iters_mean,
            "cells": cells,
            "densityAware": density_aware,
            // Coarse build-grid dims (≠ analysis grid) for the log.
            "nx": gnx, "ny": gny, "nz": gnz, "h": gh,
        })
        .to_string();
        self.solution = Some(sol);
        self.solution_eps = None;
        self.solution_ti = None;
        Ok(out)
    }

    /// The (grid, eps, eigenstrain) the CURRENT solution lives on. For a
    /// build-sim result — detected because the solution's node dims match the
    /// coarse build grid — that's the coarse grid, its build eps, and the
    /// applied eigenstrain (so stress evaluates as the RESIDUAL print stress,
    /// `σ = C:(ε(u) − ε₀)`). Otherwise the analysis grid + its solve eps + no
    /// eigenstrain (ordinary structural stress).
    fn solution_grid(&self) -> Result<(&VoxelGrid, Option<&[f32]>, [f64; 3]), JsValue> {
        let sol = self
            .solution
            .as_ref()
            .ok_or_else(|| err("no solution — run Solve or Optimize"))?;
        if let Some(bg) = &self.build_grid {
            if bg.nx + 1 == sol.mx && bg.ny + 1 == sol.my && bg.nz + 1 == sol.mz {
                return Ok((bg, self.build_eps.as_deref(), self.build_eigen));
            }
        }
        let (g, _) = self.grid.as_ref().ok_or_else(|| err("no grid"))?;
        Ok((g, self.solution_eps.as_deref(), [0.0; 3]))
    }

    /// Pick the stored build-sim solution for a state string ("bonded" → on
    /// bed, anything else → released). Build-sim only; assumes a build ran.
    fn build_state_solution(&self, state: &str) -> &Solution {
        let s = if state == "bonded" { &self.build_bonded } else { &self.build_released };
        s.as_ref().unwrap()
    }

    /// Flip the active build-sim result between "bonded" (on bed) and "released"
    /// (off bed) WITHOUT re-running the build — both were saved by the last
    /// `solve_build_sim`. The chosen field becomes `self.solution`, so the
    /// deformed Results view (and `vertex_displacements`) re-renders it.
    /// JSON: `{ maxDisplacement }`. Errors if no build has been run.
    pub fn set_build_state(&mut self, state: &str) -> Result<String, JsValue> {
        if self.build_released.is_none() {
            return Err(err("no build simulation result to switch — run the build sim first"));
        }
        let sol = self.build_state_solution(state).clone();
        let max = sol.max_displacement();
        self.solution = Some(sol);
        self.solution_eps = None;
        self.solution_ti = None;
        Ok(serde_json::json!({ "maxDisplacement": max }).to_string())
    }

    /// Bed-peel as a flat heatmap sitting ON the build plate: a triangle soup
    /// covering the part's FOOTPRINT (bottom-layer solid cells of the coarse
    /// build grid) at z = bed, plus a per-vertex value (lift or shear). Lets the
    /// risk be read from a normal top/iso view instead of from under the part.
    /// Returns `[positions Float32Array (9/tri), values Float32Array (3/tri)]`.
    pub fn peel_map(&self, kind: &str) -> Result<js_sys::Array, JsValue> {
        let pf = self
            .build_peel
            .as_ref()
            .ok_or_else(|| err("no peel data — run the build sim first"))?;
        let bg = self.build_grid.as_ref().ok_or_else(|| err("no build grid"))?;
        let src = if kind == "peelshear" { &pf.shear } else { &pf.lift };
        let (nx, ny) = (bg.nx, bg.ny);
        let mx = pf.mx;
        // Float the map a hair above the plate so it doesn't z-fight the grid.
        let z = (pf.origin[2] + 0.02 * pf.h) as f32;
        let node = |ix: usize, iy: usize| -> ([f32; 3], f32) {
            (
                [
                    (pf.origin[0] + ix as f64 * pf.h) as f32,
                    (pf.origin[1] + iy as f64 * pf.h) as f32,
                    z,
                ],
                src[iy * mx + ix].max(0.0), // only upward lift = risk
            )
        };
        let mut pos: Vec<f32> = Vec::new();
        let mut val: Vec<f32> = Vec::new();
        for cy in 0..ny {
            for cx in 0..nx {
                if bg.scale[cy * nx + cx] <= 0.0 {
                    continue; // bottom layer (cz = 0): index is cy*nx + cx
                }
                let corners = [(cx, cy), (cx + 1, cy), (cx + 1, cy + 1), (cx, cy + 1)];
                let n: Vec<([f32; 3], f32)> = corners.iter().map(|&(a, b)| node(a, b)).collect();
                for &i in &[0usize, 1, 2, 0, 2, 3] {
                    pos.extend_from_slice(&n[i].0);
                    val.push(n[i].1);
                }
            }
        }
        let arr = js_sys::Array::new();
        arr.push(&js_sys::Float32Array::from(pos.as_slice()));
        arr.push(&js_sys::Float32Array::from(val.as_slice()));
        Ok(arr)
    }

    /// Bed-peel risk as a per-mesh-vertex scalar (3 per display triangle, same
    /// layout as `result_field`), sampled from the last build sim's bed
    /// reactions. `kind`: "peel" = upward lift (+Z, the peel driver), "peelshear"
    /// = in-plane bed shear magnitude. Each vertex takes the reaction at its
    /// nearest footprint node, ramped to zero over the first layers so the risk
    /// reads at the base. Traction in MPa, uncalibrated (a RELATIVE indicator).
    /// Errors if no build sim has been run.
    pub fn peel_field(&self, kind: &str) -> Result<Vec<f32>, JsValue> {
        let pf = self
            .build_peel
            .as_ref()
            .ok_or_else(|| err("no peel data — run the build sim first"))?;
        let src = if kind == "peelshear" { &pf.shear } else { &pf.lift };
        let mut out = Vec::with_capacity(self.mesh.tris.len() * 3);
        for t in &self.mesh.tris {
            for v in 0..3 {
                let (px, py, pz) = (t[3 * v] as f64, t[3 * v + 1] as f64, t[3 * v + 2] as f64);
                let ix = (((px - pf.origin[0]) / pf.h).round() as i64)
                    .clamp(0, pf.mx as i64 - 1) as usize;
                let iy = (((py - pf.origin[1]) / pf.h).round() as i64)
                    .clamp(0, pf.my as i64 - 1) as usize;
                let base = src[iy * pf.mx + ix].max(0.0); // only positive lift = risk
                let d = (pz - pf.origin[2]).max(0.0);
                let att = (1.0 - d / pf.falloff).clamp(0.0, 1.0) as f32;
                out.push(base * att);
            }
        }
        Ok(out)
    }

    /// Analyze the part AS PRINTED: skin (perimeters × line width) at 100%,
    /// interior at a uniform infill ratio through the calibrated pattern law.
    /// Same machinery as the optimizer's verification solves — the accuracy
    /// is the accuracy of the calibrated E(ρ) curve. Stress/SF fields use
    /// the stored eps, so the safety factor of the printed part falls out.
    /// JSON: solve() fields + massGrams/massSolidGrams/skinCells/
    /// interiorCells/skinLayers for the results dock.
    pub fn solve_printed(&mut self, opts_json: &str) -> Result<String, JsValue> {
        let opts: PrintedOpts = serde_json::from_str(opts_json).map_err(err)?;
        self.ensure_grid()?;
        let (grid, levels) = self.grid.as_ref().unwrap();
        let eval_exp = opts.exponent.clamp(1.0, 3.5);
        let eval_coeff = opts.coeff.clamp(0.05, 2.0);
        let (_, wall_mm) = resolve_wall(opts.perimeters, opts.line_width);
        let tb_mm =
            (opts.top_bottom_layers.min(20) as f64 * opts.layer_height.clamp(0.04, 0.6)).min(5.0);
        let infill = (opts.infill_pct / 100.0).clamp(0.01, 1.0);
        // A part thinner than the wall everywhere simply prints solid —
        // design is empty and the solve degenerates to the solid case.
        let split =
            filasim_core::simp::classify_cells(grid, wall_mm, tb_mm, tb_mm, self.composite_skin);
        let (skin, design, skin_frac) = (split.skin, split.design, split.skin_frac);
        let x = vec![infill; design.len()];
        // Self-weight (DESIGN §16 dec. 3) needs the MATERIAL volume fraction of
        // each cell — built here, BEFORE assembly, so the body force rides the
        // RHS. Distinct from the E(ρ) stiffness `eps` built just below.
        let vfrac = filasim_core::simp::build_vfrac(grid, &design, &skin_frac, &x);
        let asm = assemble(&self.mesh, grid, &self.bcs, self.body_arg(&vfrac), &self.settings)
            .map_err(err)?;
        let report = check_problem(grid, &asm);
        if !report.ok {
            return Err(err("model is under-constrained — run check() for details"));
        }
        // DESIGN §22: sparse infill is transversely isotropic. `eps` splits
        // into a solid (skin) share and an infill share carrying the measured
        // tensor; summed, the two reproduce the isotropic field exactly, so
        // `anisotropic: false` is the old kernel bit-for-bit. §24: the active
        // property set's constants ride in when the web app sends them; a
        // non-SPD user set is refused HERE — an indefinite K makes CG diverge
        // on the first real part, which no unit test would ever see.
        let ti_ratios = opts
            .anisotropic
            .then(|| opts.ti_ratios.map_or(filasim_core::ti::CUBIC, Into::into));
        if let Some(r) = &ti_ratios {
            if !r.is_physical() {
                return Err(err(
                    "the active infill property set is not a physically valid material \
                     (its stiffness tensor is not positive definite) — fix its ratios in \
                     the Property Manager",
                ));
            }
        }
        let settings = filasim_core::SolveSettings { ti: ti_ratios, ..self.settings };
        let (eps, eps_infill) = match ti_ratios {
            Some(_) => {
                let (a, b) = filasim_core::eps::build_eps_ti(
                    grid, &skin, &design, &skin_frac, &x, eval_exp, eval_coeff,
                );
                (a, Some(b))
            }
            None => (
                filasim_core::simp::build_eps(
                    grid, &skin, &design, &skin_frac, &x, eval_exp, eval_coeff,
                ),
                None,
            ),
        };
        let eps_field = match &eps_infill {
            Some(i) => filasim_core::eps::EpsField::ti(eps.clone(), i.clone()),
            None => eps.clone().into(),
        };
        let (sol, _compliance) = filasim_core::simp::solve_with_eps_cached(
            &mut self.solver_cache,
            grid,
            *levels,
            &asm.problem,
            &settings,
            eps_field,
        )
        .map_err(err)?;
        // Mass at these print settings: solid skin + interior at the ratio;
        // composite cells contribute their wall-band fraction as solid, the
        // rest at the infill ratio, everything weighted by the cell's
        // occupancy (cut boundary cells count their actual inside share).
        let cell_vol = grid.h * grid.h * grid.h;
        let vol_skin: f64 = skin.iter().map(|&c| grid.scale[c as usize] as f64).sum();
        let mut vol_wall = 0f64; // wall band inside design cells
        let mut vol_inf = 0f64; // infill share of design cells
        for (k, &c) in design.iter().enumerate() {
            let occ = grid.scale[c as usize] as f64;
            let f = skin_frac[k] as f64;
            vol_wall += occ * f;
            vol_inf += occ * (1.0 - f);
        }
        let mass = (vol_skin + vol_wall + infill * vol_inf) * cell_vol * self.density * 1e6;
        let mass_solid = (vol_skin + vol_wall + vol_inf) * cell_vol * self.density * 1e6;
        let out = serde_json::json!({
            "iterations": sol.iterations,
            "relResidual": sol.rel_residual,
            "converged": sol.converged,
            "maxDisplacement": sol.max_displacement(),
            "tol": self.settings.tol,
            "residuals": sol.residuals.clone(),
            "massGrams": mass,
            "massSolidGrams": mass_solid,
            "skinCells": skin.len(),
            "interiorCells": design.len(),
            // Cell layers the skin is modeled with: the legacy model rounds
            // (minimum one full layer), composite skin is exact — fractional
            // values (< 1 included) are real and handled by blending.
            "skinLayers": if self.composite_skin {
                wall_mm / grid.h
            } else {
                (wall_mm / grid.h).round().max(1.0)
            },
            "compositeSkin": self.composite_skin,
        })
        .to_string();
        self.solution = Some(sol);
        // `solution_eps` stores the TOTAL material share (solid + infill), not
        // the solid share, so every readout that predates §22 — the stashed
        // result roster, the orientation sweep, the SF floor — keeps seeing a
        // well-posed isotropic-equivalent field instead of half of one. The
        // TI-aware stress path subtracts `solution_ti` back out to recover the
        // solid share. Storing the split here instead would silently delete
        // the infill from every legacy consumer.
        self.solution_eps = Some(match &eps_infill {
            Some(i) => eps.iter().zip(i).map(|(a, b)| a + b).collect(),
            None => eps,
        });
        // The ratios that actually ran (not always CUBIC since §24) — the
        // stress/SF readback must use the same tensor as the element kernel.
        self.solution_ti = match (eps_infill, ti_ratios) {
            (Some(i), Some(r)) => Some((i, r)),
            _ => None,
        };
        Ok(out)
    }

    /// Constrained undamped modal analysis (`filasim_core::modal`): the lowest
    /// `num_modes` natural frequencies + mode shapes of the part as supported by
    /// the CURRENT `bcs` (the store sets these to the first load case before the
    /// call). Force-free — applied forces/pressures are ignored; only supports
    /// constrain the eigenproblem. Remote point masses (DESIGN §16) DO count:
    /// each adds its translational inertia to the mass matrix on its attachment
    /// patch, so a heavy payload lowers the frequencies (the offset's rotatory
    /// inertia is not representable on a translational-DOF mesh — see
    /// `point_mass_lumping`). Each mode shape is stashed as a result keyed `modal::mode-i`
    /// (mass-normalized, then rescaled to unit peak for display), and mode 0 is
    /// left live. JSON: `{ converged, outerIters, modes: [{id, freqHz}] }`. The
    /// store builds one `ResultEntry` per mode from this and switches modes via
    /// `activate_result`, reusing the deformed-view + animation path.
    pub fn modal_analysis(
        &mut self,
        opts_json: &str,
        on_progress: &js_sys::Function,
    ) -> Result<String, JsValue> {
        let opts: ModalOpts = serde_json::from_str(opts_json).map_err(err)?;
        let free = opts.free;
        let num_modes = (opts.num_modes.clamp(1, 20)) as usize;
        // Free-free: also compute the 6 rigid-body modes so they can be dropped.
        let n_compute = if free { num_modes + 6 } else { num_modes };
        self.ensure_grid()?;
        // Build the modal stiffness (eps) + lumped-mass material fraction (vfrac)
        // and the transient solver hierarchy inside the grid borrow; everything
        // else needed to assemble the mode Solutions is captured owned so the
        // borrow ends before we mutate the result roster.
        let (mut cache, eps, vfrac, extra_mass, mx, my, mz, h, origin, active) = {
            let (grid, levels) = self.grid.as_ref().unwrap();
            let mut asm = assemble(&self.mesh, grid, &self.bcs, None, &self.settings).map_err(err)?;
            // Remote point masses add inertia to the eigenproblem M (DESIGN §16):
            // the static force path only realises F = m·a, so without this a
            // payload would leave the natural frequencies untouched. Resolved to
            // per-node lumped masses on the SAME patch the static force loads.
            let extra_mass = filasim_core::attach::point_mass_lumping(&self.mesh, grid, &self.bcs);
            let report = check_problem(grid, &asm);
            // Constrained modal needs supports; free-free deliberately runs
            // WITHOUT them (the rigid-body modes are lifted + dropped below).
            if !free && !report.ok {
                return Err(err(
                    "model is under-constrained for modal analysis — add supports, or enable free-free (run check() for details)",
                ));
            }
            let (eps, vfrac) = if opts.solid {
                (filasim_core::solve::grid_eps(grid), grid.scale.clone())
            } else {
                let eval_exp = opts.exponent.clamp(1.0, 3.5);
                let eval_coeff = opts.coeff.clamp(0.05, 2.0);
                let (_, wall_mm) = resolve_wall(opts.perimeters, opts.line_width);
                let tb_mm = (opts.top_bottom_layers.min(20) as f64
                    * opts.layer_height.clamp(0.04, 0.6))
                .min(5.0);
                let infill = (opts.infill_pct / 100.0).clamp(0.01, 1.0);
                let split =
                    filasim_core::simp::classify_cells(grid, wall_mm, tb_mm, tb_mm, self.composite_skin);
                let (skin, design, skin_frac) = (split.skin, split.design, split.skin_frac);
                let x = vec![infill; design.len()];
                let eps = filasim_core::simp::build_eps(
                    grid, &skin, &design, &skin_frac, &x, eval_exp, eval_coeff,
                );
                // Material volume fraction per cell for the lumped mass: solid
                // skin (occupancy), design cells = occ·(wall band solid + infill
                // ratio over the rest). Distinct from the E(ρ) stiffness eps.
                let mut vfrac = grid.scale.clone();
                for (k, &c) in design.iter().enumerate() {
                    let occ = grid.scale[c as usize] as f64;
                    let f = skin_frac[k] as f64;
                    vfrac[c as usize] = (occ * (f + infill * (1.0 - f))) as f32;
                }
                (eps, vfrac)
            };
            let active = active_nodes(grid);
            if free {
                // Soft anchor springs lift the 6 rigid-body modes so K becomes
                // invertible (the unsupported part has a singular stiffness).
                // Weak (≈1e-4·E·h) so the flexible frequencies are ~unperturbed.
                let k = 1e-4 * self.settings.e0 * grid.h;
                let anchors = filasim_core::modal::rigid_body_anchor_springs(
                    grid.nx + 1,
                    grid.ny + 1,
                    grid.nz + 1,
                    &active,
                    k,
                );
                asm.problem.springs.extend(anchors);
            }
            let cache = SolverCache::build(grid, *levels, &asm.problem, &self.settings, eps.clone());
            (
                cache,
                eps,
                vfrac,
                extra_mass,
                grid.nx + 1,
                grid.ny + 1,
                grid.nz + 1,
                grid.h,
                grid.origin,
                active,
            )
        };

        let cfg = filasim_core::modal::ModalConfig::new(n_compute);
        // Stream the current Ritz frequency estimates to JS once per outer step
        // (live progress / convergence readout).
        let progress = |outer: usize, max_outer: usize, freqs: &[f64]| {
            let arr = js_sys::Float64Array::from(freqs);
            let _ = on_progress.call3(
                &JsValue::NULL,
                &JsValue::from(outer as u32),
                &JsValue::from(max_outer as u32),
                &arr,
            );
        };
        let res = filasim_core::modal::analyze(
            &mut cache.solver,
            &vfrac,
            self.density,
            &extra_mass,
            &cfg,
            progress,
        )
        .map_err(err)?;

        // Free-free: drop the lowest modes (the lifted rigid-body modes), keeping
        // the flexible ones the user asked for.
        let drop = if free { res.shapes.len().saturating_sub(num_modes) } else { 0 };

        // Replace any prior modal modes; keep other (static/optimized) results.
        self.results.retain(|k, _| !k.starts_with("modal::"));
        let nnode = mx * my * mz;
        let mut modes_json = Vec::with_capacity(res.freqs_hz.len().saturating_sub(drop));
        for (i, shape) in res.shapes.iter().enumerate().skip(drop) {
            let mi = i - drop; // 0-based index among the KEPT modes
            // Rescale the (arbitrary-magnitude) mode shape to unit peak over
            // active nodes — the viewer re-normalizes anyway, but this keeps the
            // stashed field tidy and gives each mode the same nominal amplitude.
            let mut maxmag = 0f64;
            for n in 0..nnode {
                if active[n] {
                    let (ux, uy, uz) =
                        (shape[3 * n] as f64, shape[3 * n + 1] as f64, shape[3 * n + 2] as f64);
                    maxmag = maxmag.max((ux * ux + uy * uy + uz * uz).sqrt());
                }
            }
            let inv = if maxmag > 0.0 { 1.0 / maxmag } else { 0.0 };
            let u: Vec<f32> = shape.iter().map(|&v| (v as f64 * inv) as f32).collect();
            let sol = Solution {
                u,
                mx,
                my,
                mz,
                h,
                origin,
                active: active.clone(),
                iterations: res.outer_iters,
                rel_residual: 0.0,
                converged: res.converged,
                residuals: Vec::new(),
            };
            let id = format!("modal::mode-{mi}");
            if mi == 0 {
                self.solution = Some(sol.clone());
                self.solution_eps = Some(eps.clone());
            }
            self.results
                .insert(id.clone(), StashedResult { sol, eps: Some(eps.clone()) });
            modes_json.push(serde_json::json!({ "id": id, "freqHz": res.freqs_hz[i] }));
        }
        Ok(serde_json::json!({
            "converged": res.converged,
            "outerIters": res.outer_iters,
            "totalInnerIters": res.total_inner_iters,
            "modes": modes_json,
        })
        .to_string())
    }

    /// Re-solve the CURRENT optimized design under the CURRENT BCs — the per-step
    /// pass that fills the Results roster after a multi-load optimization
    /// (DESIGN §13). The optimized design's stress eps (density → element
    /// stiffness) is BC-independent, so every load step reuses it and only the
    /// loads/supports change; steps that share fixtures hit the cached multigrid
    /// hierarchy (cheap RHS swap). Requires a prior optimize()/restore — the live
    /// solution + eps are left on this step so stash_result snapshots it. JSON
    /// matches solve().
    pub fn solve_optimized(&mut self) -> Result<String, JsValue> {
        // ensure_grid first: a stale grid rebuilds here and clears opt_eps, so a
        // design that predates a resolution change falls through to a clean error.
        self.ensure_grid()?;
        // opt_eps is the optimized stiffness field, kept across load-step edits
        // (unlike solution_eps, which BC changes reset). Set by optimize/restore.
        let eps = self
            .opt_eps
            .clone()
            .ok_or_else(|| err("no optimized design to evaluate — run Optimize first"))?;
        let (grid, levels) = self.grid.as_ref().unwrap();
        if eps.len() != grid.cell_count() {
            return Err(err("the optimized design predates the current grid — re-run Optimize"));
        }
        // Self-weight for the optimized design uses ITS OWN per-cell mass field
        // (dec. 3), composed from the binned density — not the stiffness eps.
        // Built only when an acceleration is active; falls back to occupancy if
        // the stored design and current grid ever disagree.
        let vfrac: Vec<f32> = if self.accel != [0.0; 3] {
            match &self.opt {
                Some(opt) => {
                    let split = filasim_core::simp::classify_cells(
                        grid, opt.wall_mm, opt.tb_mm, opt.tb_mm, self.composite_skin,
                    );
                    let x: Vec<f64> = opt.x_binned.iter().map(|&v| v as f64).collect();
                    if split.design.len() == x.len() {
                        filasim_core::simp::build_vfrac(grid, &split.design, &split.skin_frac, &x)
                    } else {
                        grid.scale.clone()
                    }
                }
                None => grid.scale.clone(),
            }
        } else {
            Vec::new()
        };
        let asm = assemble(&self.mesh, grid, &self.bcs, self.body_arg(&vfrac), &self.settings)
            .map_err(err)?;
        let report = check_problem(grid, &asm);
        if !report.ok {
            return Err(err("model is under-constrained — run check() for details"));
        }
        let (sol, _compliance) = filasim_core::simp::solve_with_eps_cached(
            &mut self.solver_cache,
            grid,
            *levels,
            &asm.problem,
            &self.settings,
            eps.clone(),
        )
        .map_err(err)?;
        let out = serde_json::json!({
            "iterations": sol.iterations,
            "relResidual": sol.rel_residual,
            "converged": sol.converged,
            "maxDisplacement": sol.max_displacement(),
            "tol": self.settings.tol,
            "residuals": sol.residuals.clone(),
        })
        .to_string();
        self.solution = Some(sol);
        self.solution_eps = Some(eps);
        self.solution_ti = None;
        Ok(out)
    }

    /// Displacement vector (mm) per soup vertex: 9 floats per triangle.
    pub fn vertex_displacements(&self) -> Result<Vec<f32>, JsValue> {
        let sol = self.solution.as_ref().ok_or_else(|| err("no solution — call solve() first"))?;
        Ok(map_displacements(&self.mesh, sol))
    }

    /// Snapshot the CURRENT live solution under `id` so the Results view can
    /// recall it instantly later. Re-stashing the same id replaces it.
    pub fn stash_result(&mut self, id: &str) -> Result<(), JsValue> {
        let sol = self
            .solution
            .as_ref()
            .ok_or_else(|| err("no live solution to stash — run Solve or Optimize first"))?;
        self.results.insert(
            id.to_string(),
            StashedResult { sol: sol.clone(), eps: self.solution_eps.clone() },
        );
        Ok(())
    }

    /// Make a previously stashed result the live solution (for displacement +
    /// stress/strain queries) and return its per-soup-vertex displacements so
    /// the viewport can re-deform without a second round-trip.
    pub fn activate_result(&mut self, id: &str) -> Result<Vec<f32>, JsValue> {
        let (sol, eps) = {
            let r = self
                .results
                .get(id)
                .ok_or_else(|| err("no such result — it was never stashed or has been cleared"))?;
            (r.sol.clone(), r.eps.clone())
        };
        self.solution = Some(sol);
        self.solution_eps = eps;
        self.vertex_displacements()
    }

    /// Drop every stashed result (geometry/grid change — all are stale and the
    /// node grid they sample no longer matches the part).
    pub fn clear_results(&mut self) {
        self.results.clear();
        // A local refinement belongs to the result it was read off (§27 dec. 16).
        self.refine = None;
        self.build_bonded = None;
        self.build_released = None;
        self.build_peel = None;
        self.build_grid = None;
        self.build_eps = None;
    }

    /// Assemble a `.filasim` project zip: the original model bytes, the JS-built
    /// manifest (settings + BCs + result roster), the compact optimized design,
    /// and — when `include_results` — every stashed result's displacement + eps.
    pub fn export_project(
        &self,
        model_bytes: &[u8],
        model_entry: &str,
        manifest: &str,
        include_results: bool,
    ) -> Vec<u8> {
        let mut zip = filasim_core::zip::ZipWriter::new();
        zip.add(model_entry, model_bytes);
        zip.add("project.json", manifest.as_bytes());
        if let Some(opt) = &self.opt {
            zip.add("design.bin", &design_blob(opt));
        }
        if include_results {
            for (id, r) in &self.results {
                let mut blob = Vec::new();
                put_f32s(&mut blob, &r.sol.u);
                put_f32s(&mut blob, r.eps.as_deref().unwrap_or(&[]));
                zip.add(&format!("results/{id}.f32"), &blob);
            }
        }
        zip.finish()
    }

    /// Rebuild `self.opt` (+ the optimized stress eps) from a saved design blob.
    /// Settings (material/resolution/snap/composite) and the orientation must be
    /// applied first so the grid + cell classification match the saved run.
    pub fn restore_optimization(&mut self, blob: &[u8]) -> Result<(), JsValue> {
        self.ensure_grid()?;
        let mut rd = Reader::new(blob);
        rd.tag(DESIGN_MAGIC)?;
        let _version = rd.u32()?;
        let base_density = rd.f64()?;
        let iso_threshold = rd.f64()?;
        let eval_exp = rd.f64()?;
        let eval_coeff = rd.f64()?;
        let wall_mm = rd.f64()?;
        let tb_mm = rd.f64()?;
        let perimeters = rd.u32()?;
        let top_bottom_layers = rd.u32()?;
        let smooth_iters = rd.u32()?;
        let solid = rd.byte()? != 0;
        let binary = rd.byte()? != 0;
        let pat = String::from_utf8(rd.bytes()?).map_err(err)?;
        let solid_pattern = if pat.is_empty() { None } else { Some(pat) };
        let centers = rd.f64s()?;
        let x_binned = rd.f32s()?;
        let x_cont32 = rd.f32s()?;
        let bins = rd.bytes()?;

        let split = {
            let (grid, _) = self.grid.as_ref().unwrap();
            filasim_core::simp::classify_cells(grid, wall_mm, tb_mm, tb_mm, self.composite_skin)
        };
        let (skin, design, skin_frac) = (split.skin, split.design, split.skin_frac);
        if design.len() != x_binned.len()
            || design.len() != bins.len()
            || design.len() != x_cont32.len()
        {
            return Err(err(
                "the saved design no longer matches the model + settings — re-run the optimization",
            ));
        }
        let x_binned_f64: Vec<f64> = x_binned.iter().map(|&x| x as f64).collect();
        let x_cont: Vec<f64> = x_cont32.iter().map(|&x| x as f64).collect();
        let mut cell_density: std::collections::HashMap<u32, f64> = Default::default();
        let mut bin_of_cell: std::collections::HashMap<u32, u8> = Default::default();
        for (k, &c) in design.iter().enumerate() {
            cell_density.insert(c, x_binned_f64[k]);
            bin_of_cell.insert(c, bins[k]);
        }
        if solid {
            for &c in &skin {
                bin_of_cell.insert(c, 1);
            }
        }
        let (regions_raw, eps) = {
            let (grid, _) = self.grid.as_ref().unwrap();
            let mut regions_raw = Vec::new();
            for level in 1..centers.len() {
                let inside = |ci: usize| -> bool {
                    bin_of_cell.get(&(ci as u32)).is_some_and(|&b| b as usize >= level)
                };
                let mut r = filasim_core::bins::extract_region_smooth(grid, &inside, 0.4);
                if r.indices.is_empty() {
                    continue;
                }
                r.density = centers[level];
                regions_raw.push(r);
            }
            let eps = filasim_core::simp::build_eps(
                grid, &skin, &design, &skin_frac, &x_binned_f64, eval_exp, eval_coeff,
            );
            (regions_raw, eps)
        };
        let regions = filasim_core::pipeline::smooth_regions(
            &regions_raw,
            smooth_iters as usize,
            self.grid.as_ref().unwrap().0.h,
        );
        self.solution = None;
        self.solution_eps = Some(eps);
        self.solution_ti = None;
        // A restored design is evaluable under every load step too (DESIGN §13).
        self.opt_eps = self.solution_eps.clone();
        self.opt = Some(OptOutput {
            regions,
            regions_raw,
            base_density,
            cell_density,
            design_cells: design,
            x_cont,
            perimeters,
            top_bottom_layers,
            solid_pattern,
            summary: String::new(),
            solid,
            anchor_cells: skin,
            iso_threshold,
            bins,
            centers,
            x_binned,
            wall_mm,
            tb_mm,
            eval_exp,
            eval_coeff,
            smooth_iters,
            binary,
        });
        Ok(())
    }

    /// Inject a saved result's displacement (+eps) into the stash so the Results
    /// view can show/switch to it without re-solving. The grid must already be
    /// built (restore the design, or ensure the grid, first).
    pub fn restore_result(&mut self, id: &str, blob: &[u8]) -> Result<(), JsValue> {
        let (mx, my, mz, h, origin, active) = {
            let (grid, _) = self.grid.as_ref().ok_or_else(|| err("no grid for result restore"))?;
            (grid.nx + 1, grid.ny + 1, grid.nz + 1, grid.h, grid.origin, active_nodes(grid))
        };
        let mut rd = Reader::new(blob);
        let u = rd.f32s()?;
        let eps_v = rd.f32s()?;
        if u.len() != mx * my * mz * 3 {
            return Err(err("saved result doesn't fit the grid — re-run the analysis"));
        }
        let eps = if eps_v.is_empty() { None } else { Some(eps_v) };
        let sol = Solution {
            u,
            mx,
            my,
            mz,
            h,
            origin,
            active,
            iterations: 0,
            rel_residual: 0.0,
            converged: true,
            residuals: Vec::new(),
        };
        self.results.insert(id.to_string(), StashedResult { sol, eps });
        Ok(())
    }

    /// Read design.bin + results/*.f32 out of a project zip and restore them.
    /// The model + its settings/orientation must already be set up. Returns JSON
    /// { restoredResults: [...ids], hasDesign }.
    pub fn restore_project(&mut self, project_bytes: &[u8]) -> Result<String, JsValue> {
        self.ensure_grid()?;
        let entries = filasim_core::zip::read_zip(project_bytes).map_err(|e| err(format!("{e:?}")))?;
        for (name, data) in &entries {
            if name == "design.bin" {
                self.restore_optimization(data)?;
            }
        }
        let mut restored: Vec<String> = Vec::new();
        for (name, data) in &entries {
            if let Some(rest) = name.strip_prefix("results/") {
                if let Some(id) = rest.strip_suffix(".f32") {
                    self.restore_result(id, data)?;
                    restored.push(id.to_string());
                }
            }
        }
        Ok(serde_json::json!({
            "restoredResults": restored,
            "hasDesign": self.opt.is_some(),
        })
        .to_string())
    }

    /// Sample a density field (cell -> density map) at every soup vertex,
    /// probing slightly inward and falling back to nearby solid cells.
    fn sample_cell_field(&self, grid: &VoxelGrid, field: &std::collections::HashMap<u32, f64>) -> Vec<f32> {
        let (nx, ny, nz) = (grid.nx, grid.ny, grid.nz);
        let h = grid.h;
        let cell_at = |p: [f64; 3]| -> Option<usize> {
            let cx = ((p[0] - grid.origin[0]) / h).floor() as i64;
            let cy = ((p[1] - grid.origin[1]) / h).floor() as i64;
            let cz = ((p[2] - grid.origin[2]) / h).floor() as i64;
            if cx < 0 || cy < 0 || cz < 0 || cx >= nx as i64 || cy >= ny as i64 || cz >= nz as i64 {
                return None;
            }
            Some(((cz as usize) * ny + cy as usize) * nx + cx as usize)
        };
        let mut out = Vec::with_capacity(self.mesh.tris.len() * 3);
        for t in &self.mesh.tris {
            for v in 0..3 {
                let p = [t[3 * v] as f64, t[3 * v + 1] as f64, t[3 * v + 2] as f64];
                // Search a small neighborhood: prefer a design cell, else skin.
                let mut val = 1.0f64;
                let mut found = false;
                'search: for r in 0..3i64 {
                    for dz in -r..=r {
                        for dy in -r..=r {
                            for dx in -r..=r {
                                let q = [
                                    p[0] + dx as f64 * h,
                                    p[1] + dy as f64 * h,
                                    p[2] + dz as f64 * h,
                                ];
                                if let Some(ci) = cell_at(q) {
                                    if let Some(&x) = field.get(&(ci as u32)) {
                                        val = x;
                                        found = true;
                                        break 'search;
                                    }
                                    if !found && grid.scale[ci] > 0.0 {
                                        found = true;
                                        val = 1.0; // skin
                                    }
                                }
                            }
                        }
                    }
                    if found {
                        break;
                    }
                }
                out.push(val as f32);
            }
        }
        out
    }

    /// Run the density optimization + binning + verification. `opts_json`
    /// is an OptimizeOpts object; budgetPct is the target mean INFILL
    /// density of the interior in percent — the number a user compares to a
    /// slicer's uniform infill setting (the solid skin is on top of it).
    /// Progress gets
    /// called per iteration with (jsonString, Float32Array vertexDensity,
    /// Float32Array skeletonPositions, Uint32Array skeletonIndices) — the
    /// skeleton is the evolving isosurface of cells denser than 40%.
    /// The perimeter count is also written into the
    /// exported 3MF as the PART's wall_loops (modifiers never pin walls), so
    /// the print matches the analysis assumption.
    pub fn optimize(
        &mut self,
        opts_json: &str,
        progress: &js_sys::Function,
    ) -> Result<String, JsValue> {
        self.ensure_grid()?;
        let opts: OptimizeOpts = serde_json::from_str(opts_json).map_err(err)?;
        // Phase pushes ride the SAME JS progress callback, as a single
        // `{"phase": ...}` JSON argument with no buffers — the worker forwards
        // them so the busy chip can narrate the otherwise-silent stages
        // (assembly, verification, baselines, region extraction).
        let emit_phase = |v: serde_json::Value| {
            let _ = progress.call1(&JsValue::NULL, &JsValue::from_str(&v.to_string()));
        };
        emit_phase(serde_json::json!({"phase": "assemble"}));
        let solid = opts.solid;
        // Calibrated pattern law: every stiffness EVALUATION uses this. In SOLID
        // topology mode the kept material is plain solid plastic, so the eval
        // law is LINEAR E = ρ — exact at the {void, solid} endpoints.
        let (eval_exp, eval_coeff) = if solid {
            (1.0, 1.0)
        } else {
            (opts.exponent.clamp(1.0, 3.5), opts.coeff.clamp(0.05, 2.0))
        };
        // Optimizer law: binary AND solid modes swap in SIMP penalization p=3 so
        // the continuous field converges toward the extremes ({floor, solid} for
        // binary, {void, solid} for topology) before quantization — quantizing a
        // physically-graded (n≈1.5) field straight to two levels throws away far
        // more.
        let (opt_exp, opt_coeff) =
            if opts.binary || solid { (3.0, 1.0) } else { (eval_exp, eval_coeff) };
        // SOLID mode lower bound is ersatz VOID (material removed), not a
        // printability floor; everything else uses the printable band.
        let floor = if solid { 1e-3 } else { (opts.floor_pct / 100.0).clamp(0.01, 0.5) };
        let cap = if solid { 1.0 } else { (opts.cap_pct / 100.0).clamp(floor + 0.05, 1.0) };
        let budget_pct = opts.budget_pct;
        let (perimeters, wall_mm) = resolve_wall(opts.perimeters, opts.line_width);
        let smooth_iters = (opts.smooth_iters as usize).min(60);
        let n_bins = (opts.n_bins as usize).clamp(2, 4);

        // Assemble + check before burning time. MULTI-LOAD (DESIGN §13): when
        // load cases are registered, the FIRST is the primary (drives the cache
        // + skin classification) and the rest are weighted extras; the optimizer
        // minimizes the weighted-sum compliance. No cases ⇒ single-load via
        // `self.bcs` (the byte-identical path).
        let (grid, levels) = self.grid.as_ref().unwrap();
        let primary_bcs: &[BcSpec] =
            if self.load_cases.is_empty() { &self.bcs } else { &self.load_cases[0].0 };
        // DESIGN §16 dec. 4: acceleration steps ARE optimized now. Each case's
        // summed accel drives a MASS-ONLY assemble — remote masses (F = m·a) and
        // the RBM load flag are realized, but the distributed self-weight FORCE
        // is left out (empty vfrac) and recomputed from the LIVE density every
        // SIMP iteration via `LoadSet::{primary,extra}_body`. No accel ⇒
        // `mass_only_body` is None ⇒ the plain surface-load assembly, byte-
        // identical to the pre-accel path.
        let primary_accel =
            if self.load_cases.is_empty() { self.accel } else { self.load_cases[0].2 };
        let asm = assemble(
            &self.mesh,
            grid,
            primary_bcs,
            Self::mass_only_body(primary_accel, self.density),
            &self.settings,
        )
        .map_err(err)?;
        let report = check_problem(grid, &asm);
        if !report.ok {
            return Err(err("model is under-constrained — fix the setup first (run Check)"));
        }
        let mut load_set = filasim_core::simp::LoadSet {
            primary_body: Self::opt_body_accel(primary_accel, self.density),
            ..Default::default()
        };
        if !self.load_cases.is_empty() {
            load_set.primary_weight = self.load_cases[0].1;
            for (case_bcs, w, case_accel) in &self.load_cases[1..] {
                let a = assemble(
                    &self.mesh,
                    grid,
                    case_bcs,
                    Self::mass_only_body(*case_accel, self.density),
                    &self.settings,
                )
                .map_err(err)?;
                if !check_problem(grid, &a).ok {
                    return Err(err("a load case is under-constrained — fix the setup first (run Check)"));
                }
                load_set.extra.push((a.problem, *w));
                load_set.extra_body.push(Self::opt_body_accel(*case_accel, self.density));
            }
        }
        // DESIGN §16 dec. 10: a self-weight-loaded optimization compares designs
        // that each carry their OWN true weight — surfaced with a fine-print note.
        let has_self_weight = load_set.has_self_weight();
        // DESIGN §20 dec. 5/7: the BC singularity exclusion, unioned over EVERY
        // included step so the envelope scores one consistent cell set. Only the
        // strength goal reads it (budget/match never build a criterion mask), so
        // those paths stay byte-identical.
        let bc_excl = if opts.goal == "strength" {
            let sets: Vec<&[BcSpec]> = if self.load_cases.is_empty() {
                vec![&self.bcs]
            } else {
                self.load_cases.iter().map(|(b, _, _)| b.as_slice()).collect()
            };
            self.bc_exclusion(grid, &sets)?
        } else {
            Vec::new()
        };
        let bc_excl_cells = bc_excl.iter().filter(|&&e| e).count();

        let params = OptimizeParams {
            // Budget = target mean INFILL density of the interior — the
            // engine clamps it to the printable [floor, cap] band.
            // §26: the frequency goal swaps the OBJECTIVE, not the budget — the
            // mass constraint stays exactly what the user asked for.
            objective: if opts.goal == "frequency" {
                filasim_core::simp::Objective::MaxFundamental
            } else {
                filasim_core::simp::Objective::Compliance
            },
            budget: (budget_pct / 100.0).clamp(0.01, 1.0),
            exponent: opt_exp,
            coeff: opt_coeff,
            floor,
            cap,
            wall_mm,
            top_mm: (opts.top_bottom_layers.min(20) as f64
                * opts.layer_height.clamp(0.04, 0.6))
            .min(5.0),
            bottom_mm: (opts.top_bottom_layers.min(20) as f64
                * opts.layer_height.clamp(0.04, 0.6))
            .min(5.0),
            composite_skin: self.composite_skin,
            symmetry: opts.symmetry.as_ref().and_then(|v| {
                if v.len() == 4 && (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]) > 1e-12 {
                    Some([v[0], v[1], v[2], v[3]])
                } else {
                    None
                }
            }),
            // Minimum member size: clamp to a sane mm range; the core maps it
            // to a filter radius and applies its own cell-radius bounds.
            min_member_mm: opts.min_member_mm.clamp(0.0, 10.0),
            // SOLID topology mode: material removal (no skin). The
            // self-supporting overhang filter is available in every mode (in
            // infill modes it shapes the dense regions; unsupported cells fall
            // to the floor density instead of void).
            solid_mode: solid,
            retain_bc: opts.retain_bc,
            self_support: opts.self_support,
            overhang_deg: opts.overhang_deg.clamp(0.0, 90.0),
            // Cap is a safety net; the change-based convergence criterion
            // normally stops the loop earlier. Raised from 40 — complex parts
            // can still be moving at 40.
            max_iter: 80,
            ..Default::default()
        };

        // ---- pipeline (core) ----
        // The orchestration — goal-match budget secant, binning, the binned
        // verification + uniform/solid reference solves, and region extraction —
        // lives in filasim_core::pipeline::run_optimization. This adapter resolves
        // params (above), marshals the per-iteration callback to JS, and
        // serializes the outcome. The grid/mesh borrows are disjoint fields from
        // the &mut solver_cache the pipeline takes.
        let goal_match = opts.goal == "match" && !solid;
        // Strength goal (§17): all three modes (dec. 7). Allowables are the
        // material's solid strengths; graded knockdown happens per cell in the
        // core (same Gibson–Ashby factor as the SF display, so "optimizer says
        // SF 2.0" matches the plot). Target clamped inside the meaningful band
        // (≥ SF_CAP would always be infeasible by construction).
        let strength_goal = (opts.goal == "strength").then(|| filasim_core::pipeline::StrengthGoal {
            target: opts.sf_target.clamp(1.0, 9.5),
            spec: filasim_core::strength::StrengthSpec {
                measure: filasim_core::strength::SfMeasure::parse(&opts.sf_measure)
                    .unwrap_or(filasim_core::strength::SfMeasure::Both),
                strength: self.strength,
                strength_z: self.strength_z,
                shear_z: self.shear_strength_z_eff(),
            },
        });
        // Frequency goal (§26): maximize f1 at the user's budget. Force-free —
        // only the PRIMARY case's supports enter (the modal design note §3 rule,
        // reused verbatim), so extra load cases are silently irrelevant here and
        // the UI says so. Remote point masses DO matter and are lumped from the
        // BCs exactly as `modal_analysis` does, so a motor/battery mount drags
        // the design the way it drags the real part.
        let freq_spec = (opts.goal == "frequency").then(|| filasim_core::simp::FreqSpec {
            density: self.density,
            extra_mass: filasim_core::attach::point_mass_lumping(&self.mesh, grid, primary_bcs),
            num_modes: 0, // module default
            kappa: 0.0,   // module default
        });
        let ref_frac = (budget_pct / 100.0).clamp(params.floor, params.cap);
        // Manual level override (binary {floor,1} or user densities): clamp,
        // sort, dedup once here; the pipeline takes the list verbatim.
        let levels_clean: Option<Vec<f64>> = opts.levels_pct.as_ref().and_then(|user| {
            if user.is_empty() {
                None
            } else {
                let mut l: Vec<f64> = user.iter().map(|&p| (p / 100.0).clamp(0.01, 1.0)).collect();
                l.sort_by(|a, b| a.partial_cmp(b).unwrap());
                l.dedup_by(|a, b| (*a - *b).abs() < 0.005);
                Some(l)
            }
        });
        let cfg = filasim_core::pipeline::PipelineCfg {
            eval: filasim_core::pipeline::EvalLaw { exp: eval_exp, coeff: eval_coeff },
            goal_match,
            strength: strength_goal,
            freq: freq_spec.as_ref(),
            ref_frac,
            n_bins,
            levels_pct: levels_clean.as_deref(),
            smooth_iters,
            bc_excl: &bc_excl,
        };
        let tris = &self.mesh.tris;
        let max_iter = params.max_iter;
        // Isosurface threshold for the live "shape emerging" preview.
        const SKEL_DENSITY: f64 = 0.4;
        let oc = filasim_core::pipeline::run_optimization(
            &mut self.solver_cache,
            grid,
            *levels,
            &asm.problem,
            &self.settings,
            &params,
            &cfg,
            &load_set,
            |upd, x_phys, design_cells| {
                let mut field: std::collections::HashMap<u32, f64> =
                    std::collections::HashMap::with_capacity(design_cells.len());
                for (k, &c) in design_cells.iter().enumerate() {
                    field.insert(c, x_phys[k]);
                }
                // Inline vertex sampling (cannot call &self methods here).
                let vd = sample_field_static(tris, grid, &field);
                // Evolving dense-core isosurface on the CONTINUOUS filtered field
                // (smooth level set; a per-cell binary indicator grows tent spikes
                // wherever a single cell crosses the threshold).
                let value = |ci: usize| field.get(&(ci as u32)).copied().unwrap_or(0.0);
                let mut skel = extract_iso(grid, &value, SKEL_DENSITY);
                taubin_smooth(&mut skel.positions, &skel.indices, 3);
                let skel_density = sample_points_static(&skel.positions, grid, &field);
                let json = serde_json::json!({
                    "iteration": upd.progress.iteration,
                    "maxIter": max_iter,
                    "pass": upd.pass,
                    "passes": upd.passes,
                    "budgetNow": upd.budget,
                    "compliance": upd.progress.compliance,
                    // §26: the frequency arm solves no static case, so
                    // `compliance` is 0 there and this is the live headline.
                    "f1Hz": upd.progress.f1_hz,
                    "massFrac": upd.progress.mass_frac,
                    "meanInfill": upd.progress.mean_infill,
                    "change": upd.progress.change,
                    "meanChange": upd.progress.mean_change,
                    "innerIters": upd.progress.inner_iters,
                    "innerRes": upd.progress.inner_residual,
                })
                .to_string();
                let args = js_sys::Array::of5(
                    &JsValue::from_str(&json),
                    &js_sys::Float32Array::from(vd.as_slice()),
                    &js_sys::Float32Array::from(skel.positions.as_slice()),
                    &js_sys::Uint32Array::from(skel.indices.as_slice()),
                    &js_sys::Float32Array::from(skel_density.as_slice()),
                );
                let _ = progress.apply(&JsValue::NULL, &args);
            },
            |phase| {
                use filasim_core::pipeline::PipelinePhase as P;
                emit_phase(match phase {
                    P::ReferenceSolve => serde_json::json!({"phase": "reference"}),
                    P::Preflight => serde_json::json!({"phase": "preflight"}),
                    P::SfEval => serde_json::json!({"phase": "sf_eval"}),
                    P::OptimizePass { pass, passes } => {
                        serde_json::json!({"phase": "optimize_pass", "pass": pass, "passes": passes})
                    }
                    P::Binning => serde_json::json!({"phase": "binning"}),
                    P::VerifySolve => serde_json::json!({"phase": "verify"}),
                    P::UniformSolve => serde_json::json!({"phase": "uniform"}),
                    P::SolidSolve => serde_json::json!({"phase": "solid_ref"}),
                    P::StressRecovery => serde_json::json!({"phase": "stress"}),
                    P::Regions => serde_json::json!({"phase": "regions"}),
                    P::Smoothing => serde_json::json!({"phase": "smoothing"}),
                });
            },
        )
        .map_err(err)?;
        // Everything after the pipeline (summary, stress eps, baseline stashes,
        // and the worker's region/vertex-buffer collection once this returns).
        emit_phase(serde_json::json!({"phase": "finalize"}));

        // ---- mass + summary (gram conversion needs the material density) ----
        let cell_vol = grid.h * grid.h * grid.h;
        let grams =
            |infill_vol: f64| (oc.vol_skin + oc.sum_f + infill_vol) * cell_vol * self.density * 1e6;
        let mass_part = grams(oc.infill_vol_binned);
        let mass_solid = grams(oc.w_sum);
        let n_solid = oc.vol_skin + oc.sum_f + oc.w_sum;
        let mass_frac = (oc.vol_skin + oc.sum_f + oc.infill_vol_binned) / n_solid;

        let bin_counts: Vec<usize> = (0..oc.centers.len())
            .map(|c| oc.bins.iter().filter(|&&b| b as usize == c).count())
            .collect();
        let mut summary_v = serde_json::json!({
            "iterations": oc.total_iters,
            "converged": oc.design_converged,
            "bins": oc.centers.iter().zip(&bin_counts).map(|(&d, &n)| serde_json::json!({
                "density": d, "cells": n,
            })).collect::<Vec<_>>(),
            "baseDensity": oc.centers[0],
            "regionCount": oc.regions.len(),
            "massGrams": mass_part,
            "massSolidGrams": mass_solid,
            "massFrac": mass_frac,
            // Achieved mean infill of the binned layout — the uniform-print
            // percentage the comparison card references ("vs X% uniform").
            "meanInfill": oc.mean_binned,
            // Requested budget after printable-floor/cap clamping.
            "targetInfill": oc.effective_budget,
            "stiffnessVsSolid": oc.c_solid / oc.c_binned,
            "gainVsUniform": oc.c_uniform / oc.c_binned - 1.0,
            "maxDisplacement": oc.max_disp,
            // Max |u| of the equal-mass uniform + fully-solid baseline solves,
            // for the Results-view provenance card. Baselines are stashed (and
            // selectable) for infill modes only — see the stash block below.
            "uniformMaxDisp": oc.max_disp_uniform,
            "solidMaxDisp": oc.max_disp_solid,
            "hasBaselines": !solid,
            // DESIGN §16 dec. 10: with acceleration active every design carries
            // its OWN self-weight (the fully-solid baseline is heavier and sags
            // more) — the comparison card shows a fine-print note.
            "selfWeight": has_self_weight,
            "binary": opts.binary,
            "solid": solid,
            "goal": if goal_match {
                "match"
            } else if strength_goal.is_some() {
                "strength"
            } else if freq_spec.is_some() {
                "frequency"
            } else {
                "budget"
            },
            "passes": oc.pass_trace.len(),
        });
        if freq_spec.is_some() {
            // Frequency summary (§26). `f1Hz` is the DELIVERED (binned) number —
            // the continuous field it came from is not printable, so reporting
            // that one would overstate the result. `f1UniformHz` is the same
            // mass spent as plain uniform infill: the only honest way to read
            // the gain, and it is quoted even when negative.
            let o = summary_v.as_object_mut().unwrap();
            o.insert("f1Hz".into(), serde_json::json!(oc.f1_binned));
            o.insert("f1UniformHz".into(), serde_json::json!(oc.f1_uniform));
            o.insert("f1DesignHz".into(), serde_json::json!(oc.f1_design));
            o.insert(
                "f1GainVsUniform".into(),
                serde_json::json!(if oc.f1_uniform > 0.0 {
                    oc.f1_binned / oc.f1_uniform - 1.0
                } else {
                    0.0
                }),
            );
            // Quantization loss: how much of the optimizer's gain binning gave
            // back. Large ⇒ the design wanted a grading the level count can't
            // express, and more bins would help.
            o.insert(
                "f1BinningLoss".into(),
                serde_json::json!(if oc.f1_design > 0.0 {
                    1.0 - oc.f1_binned / oc.f1_design
                } else {
                    0.0
                }),
            );
            // §26 / modal design note §3: the eigenproblem is force-free and
            // takes ONE support set. Extra load cases contributed nothing, and
            // silently ignoring them would be the wrong kind of quiet.
            o.insert(
                "f1IgnoredLoadCases".into(),
                serde_json::json!(self.load_cases.len().saturating_sub(1)),
            );
        }
        if let Some(sg) = &strength_goal {
            // Strength summary (§17): target vs achieved, the pre-flight's
            // best-achievable ceiling, and the binding-region diagnosis the
            // infeasibility banner narrates (dec. 6).
            let o = summary_v.as_object_mut().unwrap();
            o.insert("sfTarget".into(), serde_json::json!(sg.target));
            o.insert("sfAchieved".into(), serde_json::json!(oc.sf_crit));
            o.insert("sfBest".into(), serde_json::json!(oc.sf_crit_cap));
            o.insert("sfFeasible".into(), serde_json::json!(oc.sf_feasible));
            o.insert(
                "sfMeasure".into(),
                serde_json::json!(match sg.spec.measure {
                    filasim_core::strength::SfMeasure::Material => "material",
                    filasim_core::strength::SfMeasure::Layer => "layer",
                    filasim_core::strength::SfMeasure::Both => "both",
                }),
            );
            o.insert("sfPerStep".into(), serde_json::json!(oc.sf_per_step));
            o.insert("bindingCellCount".into(), serde_json::json!(oc.binding_cells.len()));
            o.insert("bindingSkinShare".into(), serde_json::json!(oc.binding_skin_share));
            // §20 dec. 5/7: how much the criterion stopped scoring, so the
            // exclusion is never silent.
            o.insert("bcExcludedCells".into(), serde_json::json!(bc_excl_cells));
            o.insert(
                "sfTrace".into(),
                serde_json::json!(oc.sf_trace
                    .iter()
                    .map(|&(b, sf)| serde_json::json!({"budget": b, "sf": sf}))
                    .collect::<Vec<_>>()),
            );
        }
        if goal_match {
            let o = summary_v.as_object_mut().unwrap();
            o.insert("refUniformPct".into(), serde_json::json!(ref_frac * 100.0));
            o.insert("targetCompliance".into(), serde_json::json!(oc.c_target));
            o.insert("achievedCompliance".into(), serde_json::json!(oc.c_binned));
            o.insert("matchDeviation".into(), serde_json::json!(oc.c_binned / oc.c_target - 1.0));
            // Mass of the uniform reference print (same skin, ref% interior).
            o.insert(
                "massUniformRefGrams".into(),
                serde_json::json!(grams(ref_frac * oc.design_cells.len() as f64)),
            );
            o.insert(
                "passTrace".into(),
                serde_json::json!(oc.pass_trace
                    .iter()
                    .map(|&(b, c)| serde_json::json!({"budget": b, "compliance": c}))
                    .collect::<Vec<_>>()),
            );
        }
        let summary = summary_v.to_string();

        // ---- deformed-view Solution + stress eps ----
        let (mx, my, mz) = (grid.nx + 1, grid.ny + 1, grid.nz + 1);
        self.solution_eps = Some(oc.solution_eps);
        // Keep the optimized stiffness field for the per-step Results roster: it
        // survives load-step changes so solve_optimized can re-evaluate this one
        // design under every load step (DESIGN §13).
        self.opt_eps = self.solution_eps.clone();
        self.solution = Some(Solution {
            u: oc.u_binned.iter().map(|&v| v as f32).collect(),
            mx,
            my,
            mz,
            h: grid.h,
            origin: grid.origin,
            active: active_nodes(grid),
            // The optimizer's outer count of the final pass (what the progress UI
            // reports); residual/converged are the binned verification solve's.
            iterations: oc.design_iters,
            rel_residual: oc.verify_residual,
            converged: oc.verify_converged,
            residuals: Vec::new(),
        });

        // ---- stash the equal-mass uniform + solid baseline solutions ----
        // The pipeline already solved these for the comparison card and we now
        // keep their displacement fields (otherwise discarded). Stashing them
        // here lets the Results view switch to them instantly (same grid, so a
        // stash is just the u vector + its eps). Infill modes only: in solid
        // (Part Topo) mode the baselines live on the full envelope, not the
        // carved body, so they would be misleading — drop any stale ones.
        // The optimized solution itself is stashed by the caller (stash_result).
        if !solid {
            let active = active_nodes(grid);
            let (gh, gorigin) = (grid.h, grid.origin);
            let mk = |u: &[f64], eps: &[f32]| StashedResult {
                sol: Solution {
                    u: u.iter().map(|&v| v as f32).collect(),
                    mx,
                    my,
                    mz,
                    h: gh,
                    origin: gorigin,
                    active: active.clone(),
                    iterations: 0,
                    rel_residual: 0.0,
                    converged: true,
                    residuals: Vec::new(),
                },
                eps: Some(eps.to_vec()),
            };
            self.results.insert("uniform".into(), mk(&oc.u_uniform, &oc.eps_uniform));
            self.results.insert("solid".into(), mk(&oc.u_solid, &oc.eps_solid));
        } else {
            self.results.remove("uniform");
            self.results.remove("solid");
        }

        // ---- store the optimization result ----
        let mut field: std::collections::HashMap<u32, f64> = Default::default();
        for (i, &c) in oc.design_cells.iter().enumerate() {
            field.insert(c, oc.x_binned[i]);
        }
        self.opt = Some(OptOutput {
            regions: oc.regions,
            regions_raw: oc.regions_raw,
            base_density: oc.centers[0],
            cell_density: field,
            design_cells: oc.design_cells,
            x_cont: oc.x_cont,
            perimeters,
            top_bottom_layers: opts.top_bottom_layers.min(20),
            solid_pattern: opts.solid_pattern.clone(),
            summary: summary.clone(),
            solid,
            anchor_cells: oc.skin_cells,
            iso_threshold: 0.5,
            bins: oc.bins,
            centers: oc.centers,
            x_binned: oc.x_binned.iter().map(|&x| x as f32).collect(),
            wall_mm,
            tb_mm: params.top_mm,
            eval_exp,
            eval_coeff,
            smooth_iters: smooth_iters as u32,
            binary: opts.binary,
        });
        Ok(summary)
    }

    /// Re-apply constrained smoothing to the extracted regions (live preview
    /// of the smoothing slider). Affects display AND subsequent exports.
    pub fn resmooth_regions(&mut self, iters: u32) -> Result<(), JsValue> {
        let h = self.grid.as_ref().ok_or_else(|| err("no grid"))?.0.h;
        let opt = self.opt.as_mut().ok_or_else(|| err("no optimization result"))?;
        opt.regions = smooth_regions(&opt.regions_raw, (iters as usize).min(60), h);
        Ok(())
    }

    /// Re-extract the EXPORTED geometry from the CONTINUOUS optimized field at a
    /// new isosurface density `threshold` (0..1) — the post-run "fine-tune how
    /// the part looks" knob. SOLID mode rebuilds the single body (with the
    /// connected-keep anchored to the load/support regions); BINARY mode rebuilds
    /// the dense modifier region. The budget/density target is NOT touched — this
    /// only moves the level the shape is cut at. Affects display + exports; the
    /// regions are re-smoothed with `smooth_iters`. No-op for graded infill (its
    /// regions are bin sets, not a single isosurface level).
    pub fn set_iso_threshold(&mut self, threshold: f64, smooth_iters: u32) -> Result<(), JsValue> {
        let (grid, _) = self.grid.as_ref().ok_or_else(|| err("no grid"))?;
        let opt = self.opt.as_mut().ok_or_else(|| err("no optimization result"))?;
        let t = threshold.clamp(0.05, 0.95);
        let n = grid.cell_count();
        // Build a BINARY keep indicator, then extract its watertight surface —
        // the same robust path the run uses (`extract_region_smooth` on a set,
        // iso 0.4, one indicator blur pass so no vertex knots/needle spikes).
        // Extracting the CONTINUOUS field at an arbitrary level instead produces
        // sliver/degenerate triangles wherever the level grazes the flat
        // boundary nodes (≈0.5), which smoothing then tears into holes/spikes.
        let mut inside = vec![false; n];
        if opt.solid {
            for &c in &opt.anchor_cells {
                inside[c as usize] = true;
            }
            let kept =
                solid_keep_bins(grid, &opt.anchor_cells, &opt.design_cells, &opt.x_cont, t);
            for (i, &c) in opt.design_cells.iter().enumerate() {
                if kept[i] == 1 {
                    inside[c as usize] = true;
                }
            }
        } else {
            // Binary: dense modifier = the design cells denser than the level.
            // No connected-keep (sparse infill supports interior dense islands).
            for (i, &c) in opt.design_cells.iter().enumerate() {
                if opt.x_cont[i] >= t {
                    inside[c as usize] = true;
                }
            }
        }
        let mut r = extract_region_smooth(grid, &|ci| inside[ci], 0.4);
        r.density = 1.0; // solid body / dense modifier
        opt.regions_raw = vec![r];
        opt.regions = smooth_regions(&opt.regions_raw, (smooth_iters as usize).min(60), grid.h);
        opt.iso_threshold = t;
        Ok(())
    }

    /// Isosurface of the final continuous density field at `threshold`
    /// (0..1): everything denser than the threshold. Returns
    /// [positions f32, indices u32, per-vertex density f32] for the
    /// cutaway view (colored with the density legend ramp).
    pub fn density_isosurface(&self, threshold: f64) -> Result<js_sys::Array, JsValue> {
        let opt = self.opt.as_ref().ok_or_else(|| err("no optimization result"))?;
        let (grid, _) = self.grid.as_ref().ok_or_else(|| err("no grid"))?;
        let mut field: std::collections::HashMap<u32, f64> =
            std::collections::HashMap::with_capacity(opt.design_cells.len());
        for (i, &c) in opt.design_cells.iter().enumerate() {
            field.insert(c, opt.x_cont[i]);
        }
        // Part Topo: the frozen load/support cells are solid — show them in the
        // cutaway so the preview matches the exported body. NOT in infill modes,
        // where `anchor_cells` is the whole wall skin (it would hide the
        // interior — the cutaway must stay the dense core only).
        if opt.solid {
            for &c in &opt.anchor_cells {
                field.insert(c, 1.0);
            }
        }
        let t = threshold.clamp(0.0, 1.0);
        // Continuous level set of the filtered field — smooth by nature.
        let value = |ci: usize| field.get(&(ci as u32)).copied().unwrap_or(0.0);
        let mut r = extract_iso(grid, &value, t);
        taubin_smooth(&mut r.positions, &r.indices, 3);
        let density = sample_points_static(&r.positions, grid, &field);
        Ok(js_sys::Array::of3(
            &js_sys::Float32Array::from(r.positions.as_slice()),
            &js_sys::Uint32Array::from(r.indices.as_slice()),
            &js_sys::Float32Array::from(density.as_slice()),
        ))
    }

    pub fn region_count(&self) -> u32 {
        self.opt.as_ref().map_or(0, |o| o.regions.len() as u32)
    }

    pub fn region_density(&self, i: u32) -> f64 {
        self.opt.as_ref().and_then(|o| o.regions.get(i as usize)).map_or(0.0, |r| r.density)
    }

    pub fn region_positions(&self, i: u32) -> Vec<f32> {
        self.opt
            .as_ref()
            .and_then(|o| o.regions.get(i as usize))
            .map_or(Vec::new(), |r| r.positions.clone())
    }

    pub fn region_indices(&self, i: u32) -> Vec<u32> {
        self.opt
            .as_ref()
            .and_then(|o| o.regions.get(i as usize))
            .map_or(Vec::new(), |r| r.indices.clone())
    }

    /// Final binned density per soup vertex (density view).
    pub fn vertex_density(&self) -> Result<Vec<f32>, JsValue> {
        let opt = self.opt.as_ref().ok_or_else(|| err("no optimization result"))?;
        let (grid, _) = self.grid.as_ref().ok_or_else(|| err("no grid"))?;
        Ok(self.sample_cell_field(grid, &opt.cell_density))
    }

    /// Per-cell scalar values of a result field on the padded grid (valid
    /// where grid.scale > 0), evaluated with the eps the solve actually used.
    fn cell_values(&self, kind: &str) -> Result<Vec<f32>, JsValue> {
        self.cell_values_opt(kind, self.surface_recovery)
    }

    /// [`cell_values`] with the surface recovery forced on or off, so
    /// `field_uncertainty` can price the difference between the two.
    fn cell_values_opt(&self, kind: &str, recover_on: bool) -> Result<Vec<f32>, JsValue> {
        let sol =
            self.solution.as_ref().ok_or_else(|| err("no solution — run Solve or Optimize"))?;
        // Build-sim results carry a per-cell eigenstrain so stress comes out as
        // the residual print stress; analysis solves get eigen = 0 (unchanged).
        let (grid, eps_opt, eigen) = self.solution_grid()?;
        let scale_eps;
        let eps: &[f32] = match eps_opt {
            Some(e) => e,
            None => {
                scale_eps = grid.scale.clone();
                &scale_eps
            }
        };
        // Modulus / strength factor per cell. With `material_stress` on we strip
        // the geometric occupancy out of eps (material_factor → eps ÷ occupancy),
        // so a finite-cell cut cell reports its TRUE material stress instead of
        // E0·occ·ε — killing the curved-skin staircase stripes. Off = legacy
        // (eps exactly as the solve used it). The SAME factor feeds the SF
        // allowable below, so the safety factor cancels and is identical either
        // way — this toggle only ever moves the displayed stress magnitude.
        let occ_free;
        let factor: &[f32] = if self.material_stress {
            occ_free = material_factor(grid, eps);
            &occ_free
        } else {
            eps
        };
        // DESIGN §22: the infill share of a TI solve, normalized the SAME way
        // as `factor` so the two blend consistently. `None` for every isotropic
        // solve, which is every path except `solve_printed(anisotropic)`.
        let ti_occ_free;
        let ti_factor: Option<(&[f32], &filasim_core::ti::TiRatios)> = match &self.solution_ti {
            Some((ti_eps, ratios)) if ti_eps.len() == grid.cell_count() => {
                let f: &[f32] = if self.material_stress {
                    ti_occ_free = material_factor(grid, ti_eps);
                    &ti_occ_free
                } else {
                    ti_eps
                };
                Some((f, ratios))
            }
            _ => None,
        };
        // `factor` is the TOTAL material share (see solve_printed). The stress
        // blend needs the two shares separately, so recover solid = total −
        // infill; the SF ALLOWABLE keeps using the total, which is what the
        // pre-§22 single-field code meant all along.
        let solid_owned;
        let (stress_factor, ti): (&[f32], Option<(&[f32], &filasim_core::ti::TiRatios)>) =
            match ti_factor {
                Some((f, ratios)) => {
                    solid_owned = factor
                        .iter()
                        .zip(f)
                        .map(|(t, i)| (t - i).max(0.0))
                        .collect::<Vec<f32>>();
                    (&solid_owned, Some((f, ratios)))
                }
                None => (factor, None),
            };
        let mat: &[f32] = factor;
        // WHICH MATERIAL each cell is, for the surface-recovery patch gate.
        // Always the occupancy-free share, whatever the `material_stress`
        // display toggle says: a half-covered cut cell is the same material as
        // the full cell beside it, and gating on the occupancy-scaled eps would
        // cut every cut cell off from its own interior.
        let mat_id = material_factor(grid, eps);
        // DESIGN §21 / F1: the occupancy decoupling is DIRECTIONAL — the
        // in-plane block of a cut cell keeps the 1/occ, the traction on the
        // cut face does not (see `stress::decouple_traction`). Needs the cut
        // normals; a no-op on every fully-solid cell, so a part with no cut
        // cells is byte-identical.
        let cut = cut_normals(grid);
        // Plain stress fields only get it when they are showing MATERIAL
        // stress; the raw ersatz read-back stays exactly as it was. The
        // SAFETY FACTORS always get it — the factor cancels there, so an SF
        // is a material-stress quantity whichever way the toggle is set.
        let cut_stress: Option<&[[f32; 3]]> =
            if self.material_stress { Some(&cut) } else { None };
        // Safety factors: allowable = strength × the SAME relative factor as
        // the stiffness (Gibson–Ashby, first order; the skin carries full
        // strength). "sfm" checks the material against σ_vM; "sfz" checks
        // layer adhesion via the DESIGN §15 interaction of tension across the
        // layers (σzz > 0 only — compression doesn't delaminate) and shear
        // along the layer plane: (⟨σzz⟩₊/Sᵗᶻ)² + (τ/Sˢᶻ)² = 1/SF²;
        // "sf" is the per-cell worst of both. All capped at SF_CAP.
        let sf_material = || -> Vec<f32> {
            let mut c = cell_field_cut(
                grid, &sol.u, self.settings.e0, self.settings.nu, stress_factor, ti, eigen,
                FieldKind::VonMises, Some(&cut),
            );
            for (i, v) in c.iter_mut().enumerate() {
                let allow = self.strength as f32 * mat[i];
                *v = (allow / v.max(1e-9)).min(SF_CAP);
            }
            c
        };
        let sf_layer = || -> Result<Vec<f32>, JsValue> {
            let field = |name: &str| -> Result<Vec<f32>, JsValue> {
                let k = FieldKind::parse(name).ok_or_else(|| err("stress field missing"))?;
                Ok(cell_field_cut(
                    grid, &sol.u, self.settings.e0, self.settings.nu, stress_factor, ti, eigen, k,
                    Some(&cut),
                ))
            };
            let mut c = field("szz")?;
            let tyz = field("syz")?;
            let tzx = field("szx")?;
            let ss = self.shear_strength_z_eff() as f32;
            for i in 0..c.len() {
                let allow_t = (self.strength_z as f32 * mat[i]).max(1e-9);
                let allow_s = (ss * mat[i]).max(1e-9);
                let sn = (c[i] / allow_t).max(0.0); // tension only
                let tau2 = (tyz[i] * tyz[i] + tzx[i] * tzx[i]) / (allow_s * allow_s);
                let q = sn * sn + tau2;
                c[i] = if q <= 1e-18 { SF_CAP } else { (1.0 / q.sqrt()).min(SF_CAP) };
            }
            Ok(c)
        };
        let sf_worst = || -> Result<Vec<f32>, JsValue> {
            let mut a = sf_material();
            let b = sf_layer()?;
            for (va, &vb) in a.iter_mut().zip(&b) {
                *va = va.min(vb);
            }
            Ok(a)
        };
        // DESIGN §20 dec. 7: the `…x` kinds plot the CRITERION — the very field
        // the SF-target goal and the settings optimizer reduce to one number.
        // That means the §17 chain, not just the raw per-cell factor: masked
        // nodal smoothing (single-cell staircase spikes are mesh artifacts) with
        // the BC singularity zone dropped, greyed out below. Whether the display
        // smoothing toggle is on does NOT change it — otherwise the plot and the
        // reported number would disagree for a display reason, which is exactly
        // the confusion these kinds exist to remove. The plain `sf`/`sfm`/`sfz`
        // fields stay raw and unmasked: they keep showing the clamp hotspot.
        let criterion = |cells: Vec<f32>, this: &Self| -> Vec<f32> {
            let excl = this.bc_exclusion_live();
            let excl = if excl.len() == cells.len() { excl } else { Vec::new() };
            let mask = filasim_core::strength::criterion_mask(grid, &[], &[], false, &excl);
            filasim_core::strength::smooth_masked(grid, &cells, &mask)
        };
        // F3 / surface recovery: the `…x` CRITERION fields are excluded on
        // purpose — they must stay exactly the field the reported number is
        // computed from (§20 dec. 7), and that number comes from the core
        // `sf_cells` path, which does its own masked smoothing.
        // The patch is restricted to cells of the same MATERIAL as the boundary
        // cell (`mat` = the per-cell stiffness share). On an as-printed part the
        // skin→infill step is a real discontinuity — extrapolating a degree-1
        // fit across it paints plateaus instead of a gradient and inflates the
        // peak. A homogeneous (solid) field is unaffected: every cell matches.
        let recover = |c: Vec<f32>, _this: &Self| -> Vec<f32> {
            let mut c = if recover_on && !matches!(kind, "sfx" | "sfmx" | "sfzx") {
                recover_surface_material(grid, &c, Some(&mat_id))
            } else {
                c
            };
            // A safety factor is capped at SF_CAP before any of this; the fit
            // and the nodal average that follow can carry a cell a float hair
            // past it (measured: 10.000116 on 168 of 88 428 vertices). Put it
            // back inside its own documented range — the cap is a contract the
            // legend and the readouts are written against.
            if kind.starts_with("sf") {
                for v in c.iter_mut() {
                    if v.is_finite() {
                        *v = v.min(SF_CAP).max(0.0);
                    }
                }
            }
            c
        };
        Ok(recover(match kind {
            "sfm" => sf_material(),
            "sfz" => sf_layer()?,
            "sf" => sf_worst()?,
            "sfmx" => criterion(sf_material(), self),
            "sfzx" => criterion(sf_layer()?, self),
            "sfx" => criterion(sf_worst()?, self),
            _ => {
                let k = FieldKind::parse(kind).ok_or_else(|| err("unknown result field"))?;
                cell_field_cut(
                    grid, &sol.u, self.settings.e0, self.settings.nu, stress_factor, ti, eigen, k,
                    cut_stress,
                )
            }
        }, self))
    }

    /// **Discretization uncertainty of a result field** — the number that says
    /// how much to believe the peak.
    ///
    /// A voxel stress peak is read off the cells the staircase runs through,
    /// and that maximum is not a convergent quantity on its own: measured on
    /// the Kirsch plate it scattered −26…+30 % over a 1000× cell-count range
    /// with no trend. `stress::recover_surface` fixes the ESTIMATE by fitting
    /// the clean interior instead, but the honest thing to ship alongside it is
    /// how far the two disagree — which is exactly how much staircase is in the
    /// answer, and it costs nothing because both fields already exist.
    ///
    /// Returns JSON: `peak` (recovered — mesh-stable, the one to compare
    /// between designs), `bound` (un-recovered — the conservative figure, and
    /// by construction never below what the app reported before surface
    /// recovery existed), `band` = their relative gap, `quality` of
    /// `"resolved"` / `"marginal"` / `"unresolved"`, and `at` (the peak's
    /// location). A verdict should be taken from `bound`; a design comparison
    /// from `peak`; and when `quality` is `"unresolved"` neither is a number —
    /// the mesh does not see the feature and the answer is to refine.
    pub fn field_uncertainty(&self, kind: &str) -> Result<String, JsValue> {
        let (grid, _, _) = self.solution_grid()?;
        let recovered = self.cell_values_opt(kind, true)?;
        let raw = self.cell_values_opt(kind, false)?;
        let b = surface_band(grid, &raw, &recovered)
            .ok_or_else(|| err("no solid cells to measure"))?;
        Ok(serde_json::json!({
            "kind": kind,
            "peak": b.peak,
            "bound": b.bound,
            "band": b.band,
            "quality": b.quality.as_str(),
            "at": { "x": b.at[0], "y": b.at[1], "z": b.at[2] },
        })
        .to_string())
    }

    /// Stress/strain scalar per soup vertex, from the current solution.
    /// Kinds: "vm" | "sxx" | "syy" | "szz" | "sxy" | "syz" | "szx" |
    /// "s1" | "s2" | "s3" (principal stresses, descending — MPa),
    /// "evm" | "exx" | "eyy" | "ezz" | "gxy" | "gyz" | "gzx" (strain), and
    /// "sf" — safety factor σ_allow/σ_vM, where the allowable of graded
    /// infill scales with the SAME relative factor as its stiffness
    /// (Gibson–Ashby strength tracks stiffness to first order; the skin
    /// carries the full tensile strength). Capped at `SF_CAP`.
    /// Evaluated at cell centers with the eps the solve actually used.
    /// With smooth_stress on, the per-cell field is recovered to the nodes
    /// (volume-averaged) and interpolated AT the surface vertex — the
    /// boundary cells' staircase noise averages out instead of being copied
    /// onto the surface.
    pub fn result_field(&self, kind: &str) -> Result<Vec<f32>, JsValue> {
        let cells = self.cell_values(kind)?;
        let (grid, _eps, _eigen) = self.solution_grid()?;
        // DESIGN §20 dec. 7: `sfx`/`sfmx`/`sfzx` grey the BC singularity zone —
        // the cells the criterion does NOT score. Excluded cells are kept out
        // of the nodal recovery too (so they can't drag their neighbors), then
        // blanked to NaN, which the renderer draws in its neutral mask grey.
        let excl = self.criterion_exclusion(kind, grid.cell_count());
        let is_criterion = matches!(kind, "sfx" | "sfmx" | "sfzx");
        let mut out = if self.smooth_stress && !is_criterion {
            let nodal = recover_nodal(grid, &cells);
            sample_nodal_values(&self.mesh.tris, grid, &nodal, &cells)
        } else {
            // A criterion field is already the smoothed one — recovering it
            // again would blur past what the number was computed from.
            sample_cell_values(&self.mesh.tris, grid, &cells)
        };
        if !excl.is_empty() {
            let flags: Vec<f32> = excl.iter().map(|&e| if e { 1.0 } else { 0.0 }).collect();
            for (v, f) in out.iter_mut().zip(sample_cell_values(&self.mesh.tris, grid, &flags)) {
                if f > 0.5 {
                    *v = f32::NAN;
                }
            }
        }
        Ok(out)
    }

    /// DESIGN §27.6 — the WHOLE-MODEL surface reading: stress computed on the
    /// part's own CAD triangles with `σ·n = 0` imposed, one value per soup
    /// vertex (3 per triangle), exactly the layout `result_field` returns so the
    /// renderer needs no new path.
    ///
    /// Where it is BLANK, and why each case has to be:
    ///
    /// * elements the shell could not read (slivers, no fully-active support at
    ///   depth) — a renormalized guess there is how the whole method goes wrong;
    /// * every triangle attached to a load or support, plus the §17/§20 BC
    ///   singularity zone around a rigid one. The closure is `σ·n = 0`, which is
    ///   exactly false where a traction or a reaction is applied. A pressure
    ///   face could in principle be projected onto its known traction, but a
    ///   support's is a REACTION, not an input, so there is no honest value —
    ///   one rule for both, and it is the mask-grey the criterion fields already
    ///   use.
    ///
    /// Smoothing follows the global `smooth_stress` toggle, through
    /// `surfshell::smooth_to_corners`: area-weighted at shared vertices, but
    /// never across a CAD feature edge, where the stress genuinely jumps.
    ///
    /// Recomputed per call rather than cached — the same discipline
    /// `result_field` follows (it re-derives its cell field every time), and the
    /// element TENSOR is what costs, so all three quantities come from one pass.
    pub fn surface_field(&self, kind: &str) -> Result<Vec<f32>, JsValue> {
        use filasim_core::surfshell as sh;
        let (grid, _eps, _eigen) = self.solution_grid()?;
        let sol = self
            .solution
            .as_ref()
            .ok_or_else(|| err("no solution — run Solve first"))?;
        if sol.mx != grid.nx + 1 || sol.my != grid.ny + 1 || sol.mz != grid.nz + 1 {
            return Err(err("the live result is not on the analysis grid"));
        }
        let opts = sh::ShellOpts::new(
            self.settings.e0,
            self.settings.nu,
            Some(filasim_core::strength::StrengthSpec {
                measure: filasim_core::strength::SfMeasure::Both,
                strength: self.strength,
                strength_z: self.strength_z,
                shear_z: self.shear_strength_z_eff(),
            }),
        );
        let active = filasim_core::solve::active_nodes(grid);
        let mut field = sh::shell_stress(grid, &sol.u, &active, &self.mesh.tris, &opts);

        // Triangles carrying a BC, plus the singularity zone around the rigid
        // ones. `bcs[i].tris` index the working mesh directly, so membership is
        // exact — no geometric radius needed for the patch itself.
        let mut masked = vec![false; self.mesh.tris.len()];
        for bc in &self.bcs {
            for &t in &bc.tris {
                if let Some(m) = masked.get_mut(t as usize) {
                    *m = true;
                }
            }
        }
        let excl = self.bc_exclusion(grid, &[&self.bcs]).unwrap_or_default();
        if !excl.is_empty() {
            for (i, t) in self.mesh.tris.iter().enumerate() {
                if masked[i] {
                    continue;
                }
                let c = [
                    ((t[0] + t[3] + t[6]) as f64) / 3.0,
                    ((t[1] + t[4] + t[7]) as f64) / 3.0,
                    ((t[2] + t[5] + t[8]) as f64) / 3.0,
                ];
                let idx = |d: usize, n: usize| -> Option<usize> {
                    let f = ((c[d] - grid.origin[d]) / grid.h).floor();
                    (f >= 0.0 && (f as usize) < n).then_some(f as usize)
                };
                if let (Some(cx), Some(cy), Some(cz)) =
                    (idx(0, grid.nx), idx(1, grid.ny), idx(2, grid.nz))
                {
                    masked[i] = excl[(cz * grid.ny + cy) * grid.nx + cx];
                }
            }
        }

        // Retire the masked elements BEFORE anything averages, not after. A
        // support carries a singular stress; leaving it in the smoothing pool
        // and blanking it afterwards lets it drag its neighbours up while
        // itself vanishing — the peak then grows under smoothing, which is
        // impossible for an average (σ₁ is convex, so σ₁(mean) ≤ max σ₁) and is
        // therefore a reliable tell. `refine_field` states the same invariant
        // for cells; this is it on the surface.
        for (i, &m) in masked.iter().enumerate() {
            if m {
                field.tris[i] = sh::ShellTri {
                    sigma: [f32::NAN; 6],
                    area: 0.0,
                    normal: [0.0; 3],
                    ok: false,
                };
            }
        }

        let k = normalize_surface_kind(kind);
        Ok(if self.smooth_stress {
            let corners = sh::smooth_to_corners(&self.mesh.tris, &field, sh::CREASE_COS);
            sh::corner_values(&corners, k, &opts)
        } else {
            // Flat: one constant-strain element, one value, repeated per corner.
            let per = field.values(k, &opts);
            per.iter().flat_map(|&v| [v, v, v]).collect()
        })
    }

    /// Support reaction forces + moments of the current ANALYSIS solution:
    /// a JSON array with one entry per current BC, in `bcs` order — `null`
    /// for loads, else `{ force:[N;3], moment:[N·mm;3], centroid:[mm;3],
    /// nodes }`. Sign convention: the force the support exerts ON the part,
    /// so summed over all supports it balances the applied loads. Fixed
    /// supports recover `R = K·u − f` with the eps/TI blend the solve used;
    /// penalty supports report their exact spring force (see
    /// `filasim_core::reaction`). Build-sim solutions live on a coarser grid
    /// and are rejected. Self-weight at fixed-patch nodes uses the occupancy
    /// vfrac — exact for solid solves; for graded-infill solves the (small)
    /// difference only shifts the self-weight share of the cells touching a
    /// fixed patch.
    pub fn reaction_forces(&self) -> Result<String, JsValue> {
        let sol =
            self.solution.as_ref().ok_or_else(|| err("no solution — run Solve or Optimize"))?;
        let (grid, _) = self.grid.as_ref().ok_or_else(|| err("no grid"))?;
        if sol.mx != grid.nx + 1 || sol.my != grid.ny + 1 || sol.mz != grid.nz + 1 {
            return Err(err("reaction forces need an analysis solve on the current grid"));
        }
        let asm =
            assemble(&self.mesh, grid, &self.bcs, self.body_arg(&grid.scale), &self.settings)
                .map_err(err)?;
        // `solution_eps` stores the TOTAL material share (see solve_printed);
        // recover the solid share by subtracting the TI infill weights, the
        // same split the stress readback does.
        let total: &[f32] = self.solution_eps.as_deref().unwrap_or(&grid.scale);
        let solid_owned;
        let (eps_solid, ti): (&[f32], Option<(&[f32], &filasim_core::ti::TiRatios)>) =
            match &self.solution_ti {
                Some((ti_eps, ratios)) if ti_eps.len() == grid.cell_count() => {
                    solid_owned = total
                        .iter()
                        .zip(ti_eps)
                        .map(|(t, i)| (t - i).max(0.0))
                        .collect::<Vec<f32>>();
                    (&solid_owned, Some((ti_eps.as_slice(), ratios)))
                }
                _ => (total, None),
            };
        let reactions = filasim_core::reaction::support_reactions(
            grid,
            &self.bcs,
            &asm,
            &sol.u,
            eps_solid,
            ti,
            &self.settings,
        );
        let items: Vec<serde_json::Value> = reactions
            .iter()
            .map(|r| match r {
                Some(r) => serde_json::json!({
                    "force": r.force,
                    "moment": r.moment,
                    "centroid": r.centroid,
                    "nodes": r.nodes,
                }),
                None => serde_json::Value::Null,
            })
            .collect();
        Ok(serde_json::Value::Array(items).to_string())
    }

    /// The exclusion a `…x` criterion field greys, or empty for every other
    /// kind (and whenever the display grid isn't the analysis grid).
    fn criterion_exclusion(&self, kind: &str, cells: usize) -> Vec<bool> {
        if !matches!(kind, "sfx" | "sfmx" | "sfzx") {
            return Vec::new();
        }
        let excl = self.bc_exclusion_live();
        if excl.len() == cells {
            excl
        } else {
            Vec::new()
        }
    }

    /// Part Topo display mask: per-cell keep of the RETAINED body (frozen
    /// load/support anchors + connected-keep of the design cells above the
    /// current `iso_threshold` — the exact `set_iso_threshold` membership, so
    /// the masked result hull matches the exported body cell for cell). None
    /// unless a solid-topology optimization result is present.
    fn solid_topo_keep(&self) -> Option<Vec<bool>> {
        let opt = self.opt.as_ref().filter(|o| o.solid)?;
        let (grid, _) = self.grid.as_ref()?;
        let mut inside = vec![false; grid.cell_count()];
        for &c in &opt.anchor_cells {
            inside[c as usize] = true;
        }
        let kept = solid_keep_bins(
            grid,
            &opt.anchor_cells,
            &opt.design_cells,
            &opt.x_cont,
            opt.iso_threshold,
        );
        for (i, &c) in opt.design_cells.iter().enumerate() {
            if kept[i] == 1 {
                inside[c as usize] = true;
            }
        }
        Some(inside)
    }

    /// Voxel-hull result geometry: the analysis mesh with EXACT nodal
    /// displacements (hull vertices ARE grid nodes — no surface sampling
    /// like the STL view). With `solid_body` on (Part Topo result active)
    /// the hull covers only the RETAINED cells, so the validation fields
    /// display on the optimized shape instead of the original envelope —
    /// silently full when no solid-topo result exists (defensive: the flag
    /// follows UI state). Returns [positions f32 (9/tri), displacements
    /// f32 (9/tri), edges f32 (6/segment), edge displacements f32].
    pub fn voxel_results(&self, solid_body: bool) -> Result<js_sys::Array, JsValue> {
        let sol =
            self.solution.as_ref().ok_or_else(|| err("no solution — run Solve or Optimize"))?;
        let (grid, _) = self.grid.as_ref().ok_or_else(|| err("no grid"))?;
        let keep = if solid_body { self.solid_topo_keep() } else { None };
        let (tris, edges) = match &keep {
            Some(k) => {
                let (t, e, _) = grid.surface_mesh_where(&|ci| k[ci]);
                (t, e)
            }
            None => grid.surface_mesh(),
        };
        let tri_disp = node_displacements(&tris, grid, sol);
        let edge_disp = node_displacements(&edges, grid, sol);
        Ok(js_sys::Array::of4(
            &js_sys::Float32Array::from(tris.as_slice()),
            &js_sys::Float32Array::from(tri_disp.as_slice()),
            &js_sys::Float32Array::from(edges.as_slice()),
            &js_sys::Float32Array::from(edge_disp.as_slice()),
        ))
    }

    /// Result field on the voxel hull: one value per hull vertex (3 per
    /// triangle). Default: each triangle carries its OWNING CELL's value —
    /// crisp per-cell coloring. With smooth_stress on, every hull vertex IS
    /// a grid node, so it carries the recovered nodal value — the hull
    /// shades smoothly instead of flat per cell. `solid_body` must match the
    /// flag `voxel_results` was fetched with — same mask, so the values line
    /// up per triangle AND the nodal recovery ignores the carved (SIMP-floor)
    /// cells whose near-void stresses are meaningless. Kinds as in
    /// `result_field`.
    pub fn voxel_result_field(&self, kind: &str, solid_body: bool) -> Result<Vec<f32>, JsValue> {
        let cells = self.cell_values(kind)?;
        let (grid, _) = self.grid.as_ref().ok_or_else(|| err("no grid"))?;
        let mask = if solid_body { self.solid_topo_keep() } else { None };
        // §20 dec. 7: a `…x` criterion field also drops the BC singularity zone
        // from the recovery, and greys those triangles below.
        let excl = self.criterion_exclusion(kind, grid.cell_count());
        let is_criterion = matches!(kind, "sfx" | "sfmx" | "sfzx");
        let keep = |ci: usize| {
            mask.as_ref().map_or(true, |k| k[ci]) && (excl.is_empty() || !excl[ci])
        };
        let (tris, _edges, cell_of_tri) = grid.surface_mesh_where(&|ci| {
            mask.as_ref().map_or(true, |k| k[ci])
        });
        let mut out = if self.smooth_stress && !is_criterion {
            let nodal = recover_nodal_where(grid, &cells, &keep);
            let (mx, my, mz) = (grid.nx + 1, grid.ny + 1, grid.nz + 1);
            let (h, o) = (grid.h, grid.origin);
            let mut out = Vec::with_capacity(tris.len() / 3);
            for p in tris.chunks_exact(3) {
                // Hull vertices lie exactly on grid nodes; nodes of a solid
                // cell always have a recovered value.
                let x = (((p[0] as f64 - o[0]) / h).round() as usize).min(mx - 1);
                let y = (((p[1] as f64 - o[1]) / h).round() as usize).min(my - 1);
                let z = (((p[2] as f64 - o[2]) / h).round() as usize).min(mz - 1);
                let v = nodal[(z * my + y) * mx + x];
                // NaN here means "no contributing cell" — void in the plain
                // case, the excluded zone in a criterion field. 0.0 keeps the
                // legacy look; the explicit grey pass below overrides it where
                // the exclusion is what did it.
                out.push(if v.is_nan() { 0.0 } else { v });
            }
            out
        } else {
            let mut out = Vec::with_capacity(cell_of_tri.len() * 3);
            for &ci in &cell_of_tri {
                let v = cells[ci as usize];
                out.extend_from_slice(&[v, v, v]);
            }
            out
        };
        if !excl.is_empty() {
            for (t, &ci) in cell_of_tri.iter().enumerate() {
                if excl[ci as usize] {
                    for v in out[3 * t..3 * t + 3].iter_mut() {
                        *v = f32::NAN;
                    }
                }
            }
        }
        Ok(out)
    }

    // ---- DESIGN §27: local refinement (voxel submodeling at a picked point) ----

    /// Plan a refinement box WITHOUT touching the mesh — the live cell estimate
    /// the card shows before anything is voxelized, so an over-cap request is
    /// refused with the two fixes named instead of being attempted.
    /// JSON: `{ lo, hi, h, cells, overCap }`.
    pub fn refine_plan(
        &self,
        x: f64,
        y: f64,
        z: f64,
        half_cells: u32,
        refine: u32,
        cell_cap: u32,
    ) -> Result<String, JsValue> {
        let (grid, _) = self.grid.as_ref().ok_or_else(|| err("no grid — run Solve first"))?;
        let p = filasim_core::submodel::plan(
            grid,
            [x, y, z],
            half_cells.max(1) as usize,
            refine.max(1) as usize,
        )
        .map_err(err)?;
        Ok(serde_json::json!({
            "lo": p.lo,
            "hi": p.hi,
            "h": p.h,
            "cells": p.cells,
            "overCap": p.cells > cell_cap as usize,
            "cellCap": cell_cap,
        })
        .to_string())
    }

    /// Run a local refinement around a picked point (DESIGN §27).
    ///
    /// Two solves on one sub grid — walls re-derived (the headline) and the
    /// parent's material inherited (the attribution + the face diagnostic) —
    /// except on a solid model, where the two coincide and only one runs.
    /// The result is kept for `refine_hull`/`refine_field` until anything
    /// invalidates it; it is a READING, never a stashed result.
    pub fn local_refine(&mut self, opts_json: &str) -> Result<String, JsValue> {
        use filasim_core::submodel as sm;
        let o: RefineOpts = serde_json::from_str(opts_json).map_err(err)?;
        // §28.6: every refine card says whether the grid resolves the gaps in
        // its box (cached per grid after the first call).
        if self.solution.is_some() {
            self.ensure_gap_scan()?;
        }
        let sol = self
            .solution
            .as_ref()
            .ok_or_else(|| err("no solution — run Solve first"))?;
        let (grid, _) = self.grid.as_ref().ok_or_else(|| err("no grid"))?;
        if sol.mx != grid.nx + 1 || sol.my != grid.ny + 1 || sol.mz != grid.nz + 1 {
            return Err(err("the live result is not on the analysis grid"));
        }
        // §27 dec. 5: the print structure the re-derive run rebuilds. Absent =
        // a solid (CAD-ideal) result, where both modes coincide.
        let printed = o.printed.as_ref().map(|p| {
            let (_, wall_mm) = resolve_wall(p.perimeters, p.line_width);
            sm::PrintedSpec {
                wall_mm,
                tb_mm: (p.top_bottom_layers.min(20) as f64
                    * p.layer_height.clamp(0.04, 0.6))
                .min(5.0),
                infill: (p.infill_pct / 100.0).clamp(0.01, 1.0),
                exponent: p.exponent.clamp(1.0, 3.5),
                coeff: p.coeff.clamp(0.05, 2.0),
                composite_skin: self.composite_skin,
                ti: p.anisotropic.then(|| {
                    p.ti_ratios.map_or(filasim_core::ti::CUBIC, Into::into)
                }),
            }
        });
        let mode = RefineMode::parse(&o.mode);
        let half_cells = o.half_cells.max(1) as usize;
        let refine = o.refine.max(1) as usize;
        let center = [o.x, o.y, o.z];

        // The box is decided identically in every mode, so two readings of the
        // same click cover the same region of space and stay comparable.
        let plan = sm::plan(grid, center, half_cells, refine).map_err(err)?;

        // §28: a Solid result read by the voxel method goes through the deep
        // probe — A1eq on the box surface, the resolution gate, one nested box.
        if mode == RefineMode::Voxel && printed.is_none() && o.deep.unwrap_or(true) {
            let pending = self.refine_pending_surface.take();
            return self.deep_refine(&o, plan, pending);
        }
        self.refine_pending_surface = None;

        let (head, inherit) = if mode.solves() {
            let req = sm::RefineRequest {
                mesh: &self.mesh,
                global: grid,
                u_global: &sol.u,
                eps_global: self.solution_eps.as_deref(),
                bcs: &self.bcs,
                settings: &self.settings,
                accel: self.accel,
                density: self.density,
                printed,
                center,
                half_cells,
                refine,
                cell_cap: o.cell_cap as usize,
            };
            let (_, head, inherit) = sm::refine(&req).map_err(err)?;
            (Some(head), inherit)
        } else {
            (None, None)
        };

        let shell = mode.shells().then(|| self.build_shell(&plan, head.as_ref())).transpose()?;
        let report =
            self.refine_report(mode, &plan, head.as_ref(), inherit.as_ref(), shell.as_ref(), &o.kind)?;
        self.refine = Some(RefineState { plan, head, shell, deep: None });
        Ok(report)
    }

    /// CAD face (dense id) of every working-mesh triangle for a STEP import —
    /// the face ids meshStep's `faceOfTri` densifies to — or the segmentation
    /// patches of a mesh import (crease detection only).
    fn work_faces(&self) -> Vec<u32> {
        match &self.cad_face_of_orig {
            Some(fot) => self.parents.iter().map(|&p| fot[p as usize]).collect(),
            None => self.seg.patch_of_tri.clone(),
        }
    }

    fn refine_strength_spec(&self) -> filasim_core::strength::StrengthSpec {
        filasim_core::strength::StrengthSpec {
            measure: filasim_core::strength::SfMeasure::Both,
            strength: self.strength,
            strength_z: self.strength_z,
            shear_z: self.shear_strength_z_eff(),
        }
    }

    /// Hand over a re-tessellation of the part for the next deep probe
    /// (DESIGN §28 dec. 9): indexed positions in the ANALYSIS frame, and a
    /// dense CAD face id per triangle (the import's numbering). Must cover the
    /// whole part — the box voxelizes it with the same winding-number test as
    /// the global grid.
    pub fn set_refine_surface(
        &mut self,
        positions: &[f32],
        indices: &[u32],
        face_of_tri: &[u32],
    ) -> Result<(), JsValue> {
        if self.cad_face_of_orig.is_none() {
            return Err(err("re-tessellation needs a STEP import"));
        }
        let nv = positions.len() / 3;
        let nt = indices.len() / 3;
        if positions.len() % 3 != 0 || indices.len() % 3 != 0 || nt == 0 {
            return Err(err("positions/indices must be xyz / triangle triples"));
        }
        if face_of_tri.len() != nt {
            return Err(err("face_of_tri length must equal the triangle count"));
        }
        let nf = self.cad_face_of_orig.as_ref().map_or(0, |f| f.iter().copied().max().map_or(0, |m| m as usize + 1));
        if face_of_tri.iter().any(|&f| f as usize >= nf) {
            return Err(err("face ids do not belong to this import"));
        }
        let mut tris = Vec::with_capacity(nt);
        for t in indices.chunks_exact(3) {
            let mut tri = [0f32; 9];
            for (k, &v) in t.iter().enumerate() {
                let v = v as usize;
                if v >= nv {
                    return Err(err("index out of range"));
                }
                tri[3 * k..3 * k + 3].copy_from_slice(&positions[3 * v..3 * v + 3]);
            }
            tris.push(tri);
        }
        self.refine_pending_surface = Some(BoxSurfaceMesh {
            mesh: TriMesh::from_triangles(tris),
            face: face_of_tri.to_vec(),
        });
        Ok(())
    }

    /// Drop a pending re-tessellation without probing.
    pub fn clear_refine_surface(&mut self) {
        self.refine_pending_surface = None;
    }

    /// DESIGN §28 dec. 8: the per-face meshStep overrides a probe at this
    /// point needs, priced from the working mesh alone (no solve). JSON array
    /// of `{ face, rhoMm, hTarget, normalDev, maxEdge }` — `face` the dense
    /// CAD face id; empty for a mesh import or when no face needs it.
    pub fn refine_retess_request(
        &self,
        x: f64,
        y: f64,
        z: f64,
        half_cells: u32,
        refine: u32,
        normal_dev_deg: f64,
        max_edge: f64,
    ) -> Result<String, JsValue> {
        let (grid, _) = self.grid.as_ref().ok_or_else(|| err("no grid — run Solve first"))?;
        if self.cad_face_of_orig.is_none() {
            return Ok("[]".into());
        }
        let plan = filasim_core::submodel::plan(
            grid,
            [x, y, z],
            half_cells.max(1) as usize,
            refine.max(1) as usize,
        )
        .map_err(err)?;
        let faces = self.work_faces();
        let req = filasim_core::deepprobe::retess_request(
            &self.mesh,
            &faces,
            &plan,
            filasim_core::deepprobe::GATE_CELLS,
            normal_dev_deg,
            max_edge,
        );
        Ok(serde_json::Value::Array(
            req.iter()
                .map(|o| {
                    serde_json::json!({
                        "face": o.face,
                        "rhoMm": o.rho_mm,
                        "hTarget": o.h_target,
                        "normalDev": o.normal_dev_deg,
                        "maxEdge": o.max_edge,
                    })
                })
                .collect(),
        )
        .to_string())
    }

    /// The §28 deep probe: first box, A1eq, gate, nested box, A1eq — on the
    /// re-tessellated surface when one was handed over and its BCs carry over.
    fn deep_refine(
        &mut self,
        o: &RefineOpts,
        plan0: filasim_core::submodel::BoxPlan,
        pending: Option<BoxSurfaceMesh>,
    ) -> Result<String, JsValue> {
        use filasim_core::deepprobe as dp;
        use filasim_core::submodel as sm;
        let sol = self.solution.as_ref().ok_or_else(|| err("no solution"))?;
        let (grid, _) = self.grid.as_ref().ok_or_else(|| err("no grid"))?;
        let work_faces = self.work_faces();
        // §28 dec. 9: the re-tessellated surface, if its BCs carry over.
        let (surface, surface_note, mapped) = match pending {
            Some(bs) => match dp::map_bcs_by_face(&self.bcs, &self.mesh, &work_faces, &bs.face, plan0.lo, plan0.hi) {
                Ok(b) => (Some(bs), None, Some(b)),
                Err(e) => (None, Some(e), None),
            },
            None => (None, None, None),
        };
        let (mesh, faces, bcs): (&TriMesh, &[u32], &[filasim_core::attach::BcSpec]) = match (&surface, &mapped) {
            (Some(bs), Some(b)) => (&bs.mesh, &bs.face, b),
            _ => (&self.mesh, &work_faces, &self.bcs),
        };
        let live = normalize_refine_kind(&o.kind);
        let spec = self.refine_strength_spec();
        let kind = match live {
            "vm" => dp::PeakKind::VonMises,
            "sf" => dp::PeakKind::Sf(spec),
            _ => dp::PeakKind::S1,
        };
        let req = dp::DeepRequest {
            refine: sm::RefineRequest {
                mesh,
                global: grid,
                u_global: &sol.u,
                eps_global: self.solution_eps.as_deref(),
                bcs,
                settings: &self.settings,
                accel: self.accel,
                density: self.density,
                printed: None,
                center: [o.x, o.y, o.z],
                half_cells: o.half_cells.max(1) as usize,
                refine: o.refine.max(1) as usize,
                cell_cap: o.cell_cap as usize,
            },
            face: faces,
            kind,
            gate: Some(dp::GATE_CELLS),
        };
        let res = dp::deep_probe(&req).map_err(err)?;
        let deepest = res.deepest();
        let plan = deepest.plan;
        // The cell readings (raw convention, as §27) of the deepest box.
        let mut fields = Vec::new();
        let mut cells_of: std::collections::HashMap<&str, (f64, f64)> = Default::default();
        for k in ["s1", "vm", "sf"] {
            if let Ok((v, g, j)) = self.refine_one_field(&plan, &deepest.run, k) {
                cells_of.insert(k, (v, g));
                fields.push(j);
            }
        }
        let kinds: [(&str, dp::PeakKind); 3] =
            [("s1", dp::PeakKind::S1), ("vm", dp::PeakKind::VonMises), ("sf", dp::PeakKind::Sf(spec))];
        let resolved = res.resolved();
        let level_json = |l: &dp::Level| {
            let r = &l.reading;
            let peak = r.peak.map(|(_, _, v, p)| serde_json::json!({ "value": v, "x": p[0], "y": p[1], "z": p[2] }));
            serde_json::json!({
                "h": l.plan.h,
                "driverH": l.driver_h,
                "cells": l.plan.cells,
                "lo": l.plan.lo,
                "hi": l.plan.hi,
                "scoredTris": r.scored,
                "readTris": r.tris.len(),
                "depth": match r.depth { dp::ReadDepth::Coarse => "coarse", dp::ReadDepth::Full => "full" },
                "rhoCells": r.rho_cells,
                "rhoMm": r.rho_cells * l.plan.h,
                "peak": peak,
                "peakCrease": r.peak_crease,
                "driverSlip": l.run.diag.driver_slip,
                "faceStress": l.run.diag.face_stress,
                "faceOk": l.run.diag.face_ok(),
                "iterations": l.run.iterations,
                "converged": l.run.converged,
            })
        };
        let mut deep_fields = Vec::new();
        for (k, pk) in kinds {
            let is_sf = k == "sf";
            let mut best: Option<(f64, [f64; 3])> = None;
            let r = &deepest.reading;
            for (j, c) in r.corners.iter().enumerate() {
                for kk in 0..3 {
                    let Some(cc) = c[kk] else { continue };
                    let v = pk.value(cc.sigma);
                    if !v.is_finite() {
                        continue;
                    }
                    if best.map_or(true, |b| if is_sf { v < b.0 } else { v > b.0 }) {
                        let t = &mesh.tris[r.tris[j] as usize];
                        best = Some((v, [t[3 * kk] as f64, t[3 * kk + 1] as f64, t[3 * kk + 2] as f64]));
                    }
                }
            }
            let Some((value, at)) = best else { continue };
            let (cell, global) = cells_of.get(k).copied().unwrap_or((f64::NAN, f64::NAN));
            // §28 dec. 6: under-resolved → the interval to the cell extreme,
            // whose error ran the other way on every measured notch.
            let interval = (!resolved).then(|| {
                if is_sf {
                    [if cell.is_finite() { value.min(cell) } else { value }, value]
                } else {
                    [value, if cell.is_finite() { value.max(cell) } else { value }]
                }
            });
            deep_fields.push(serde_json::json!({
                "kind": k,
                "value": value,
                "at": { "x": at[0], "y": at[1], "z": at[2] },
                "cell": cell,
                "global": global,
                "deltaPct": if global.is_finite() && global.abs() > 1e-12 {
                    (value - global) / global.abs() * 100.0
                } else {
                    f64::NAN
                },
                "interval": interval,
            }));
        }
        let mut levels = vec![level_json(&res.first)];
        if let Some(n) = &res.nested {
            levels.push(level_json(n));
        }
        let d = &deepest.run.diag;
        let report = serde_json::json!({
            "mode": "voxel",
            "box": { "lo": plan.lo, "hi": plan.hi, "h": plan.h, "cells": plan.cells },
            "fields": fields,
            "shell": serde_json::Value::Null,
            "headline": cells_of.get(live).map(|(a, b)| serde_json::json!({ "refined": a, "global": b })),
            "attribution": serde_json::Value::Null,
            "diag": {
                "drivenNodes": d.driven_nodes,
                "undrivenNodes": d.undriven_nodes,
                "driverSlip": d.driver_slip,
                "faceStress": d.face_stress,
                "faceOk": d.face_ok(),
                "excludedCells": d.excluded_cells,
                "scoredCells": d.scored_cells,
                "peakNearFace": self.refine_peak_near_face(&deepest.run, live)?,
            },
            "solve": { "iterations": deepest.run.iterations, "converged": deepest.run.converged },
            "surfaceRecovery": self.surface_recovery,
            "faceDisagreeLimit": sm::FACE_DISAGREE,
            "deep": {
                "reader": "A1eq",
                "kind": live,
                "gateCells": dp::GATE_CELLS,
                "gateFired": res.gate_fired,
                "nested": res.nested.is_some(),
                "nestError": res.nest_error.as_ref().map(|e| e.to_string()),
                "resolved": resolved,
                "surface": if surface.is_some() { "retessellated" } else { "imported" },
                "surfaceNote": surface_note,
                "stepImport": self.cad_face_of_orig.is_some(),
                "levels": levels,
                "fields": deep_fields,
            },
            "gap": self.gap_box_json(res.first.plan.lo, res.first.plan.hi),
        })
        .to_string();
        // Keep the deepest box for the overlay and the hull.
        let (head, reading) = match res.nested {
            Some(n) => (n.run, n.reading),
            None => (res.first.run, res.first.reading),
        };
        self.refine = Some(RefineState {
            plan,
            head: Some(head),
            shell: None,
            deep: Some(DeepState { surface, tris: reading.tris, corners: reading.corners, spec }),
        });
        Ok(report)
    }

    /// Compute the SURFACE-SHELL reading (§27.6) over the box.
    ///
    /// Two deliberate choices, both about which mesh the physics runs on:
    ///
    /// * the elements are the WHOLE original triangles that reach into the box,
    ///   never the clipped fragments — clipping makes slivers whose
    ///   constant-strain gradient is noise, and `refine_surface` re-attaches
    ///   each fragment to its parent's reading for the picture;
    /// * the material is SOLID (`settings.e0`), not the cell's effective
    ///   modulus, on every result kind. The surface of a printed part is wall,
    ///   and in-plane the wall shares the tangential strain with the infill
    ///   under it, so `E_solid · ε` is the stress in the actual extrusion. It
    ///   therefore reads HIGHER than the cell field on an as-printed result and
    ///   the two are not interchangeable — the card says so.
    fn build_shell(
        &self,
        plan: &filasim_core::submodel::BoxPlan,
        head: Option<&filasim_core::submodel::RefineRun>,
    ) -> Result<ShellState, JsValue> {
        use filasim_core::surfshell as sh;
        let (global, _) = self.grid.as_ref().ok_or_else(|| err("no grid"))?;
        let sol = self.solution.as_ref().ok_or_else(|| err("no solution"))?;
        // Read off the sub grid when there is one, off the global otherwise.
        let (grid, u) = match head {
            Some(h) => (&h.grid, &h.u),
            None => (global, &sol.u),
        };
        // Every original triangle whose bounding box reaches the refinement box.
        let sel: Vec<u32> = self
            .mesh
            .tris
            .iter()
            .enumerate()
            .filter(|(_, t)| {
                (0..3).all(|d| {
                    let lo = (t[d] as f64).min(t[3 + d] as f64).min(t[6 + d] as f64);
                    let hi = (t[d] as f64).max(t[3 + d] as f64).max(t[6 + d] as f64);
                    hi >= plan.lo[d] && lo <= plan.hi[d]
                })
            })
            .map(|(i, _)| i as u32)
            .collect();
        if sel.is_empty() {
            return Err(err(
                "no part surface inside the refinement box — a surface reading needs the part's \
                 own skin, so move the box onto the surface or use the voxel mode",
            ));
        }
        let tris: Vec<[f32; 9]> = sel.iter().map(|&i| self.mesh.tris[i as usize]).collect();
        let opts = sh::ShellOpts::new(
            self.settings.e0,
            self.settings.nu,
            Some(filasim_core::strength::StrengthSpec {
                measure: filasim_core::strength::SfMeasure::Both,
                strength: self.strength,
                strength_z: self.strength_z,
                shear_z: self.shear_strength_z_eff(),
            }),
        );
        let active = filasim_core::solve::active_nodes(grid);
        let field = sh::shell_stress(grid, u, &active, &tris, &opts);
        // §27 dec. 12, on the surface. With no submodel there are no driven
        // faces to keep away from — the global field is valid right up to the
        // box wall — but the BC singularity exclusion applies either way: a
        // support concentrates without bound, and a reading that walks into one
        // is reporting the mesh, not the part.
        //
        // Where that exclusion COMES FROM differs by grid, and it has to. On the
        // sub grid it is the submodel's own `score`, which already knows which
        // supports were re-applied inside the box. Re-deriving it would mean
        // assembling the whole part's BCs against a grid a few millimetres
        // across, and a support anywhere else on the part maps to no node there
        // and fails outright.
        let open = if head.is_some() { plan.open } else { [false; 6] };
        let excl: Vec<bool> = match head {
            Some(h) => (0..grid.cell_count())
                .map(|ci| grid.scale[ci] > 0.0 && !h.score.get(ci).copied().unwrap_or(true))
                .collect(),
            None => self.bc_exclusion(grid, &[&self.bcs])?,
        };
        let scored = sh::scored_tris(
            grid,
            &tris,
            plan.lo,
            plan.hi,
            open,
            2.0 * grid.h,
            (!excl.is_empty()).then_some(&excl[..]),
        );
        Ok(ShellState { sel, field, scored, opts, on_submodel: head.is_some() })
    }

    /// The JSON the card reads. Three quantities (§27 dec. 13) — σ₁, von Mises
    /// and safety factor — each with its band and its global counterpart over
    /// the same region of space, plus the two diagnostics and the attribution
    /// split. `|u|` deliberately is NOT among them: the box's displacement is
    /// imposed by the driver, so its peak is the global's interpolated, and it
    /// appears as `driverSlip` instead.
    fn refine_report(
        &self,
        mode: RefineMode,
        plan: &filasim_core::submodel::BoxPlan,
        head: Option<&filasim_core::submodel::RefineRun>,
        inherit: Option<&filasim_core::submodel::RefineRun>,
        shell: Option<&ShellState>,
        live_kind: &str,
    ) -> Result<String, JsValue> {
        use filasim_core::submodel as sm;
        let mut fields = Vec::new();
        let mut headline: Option<(f64, f64)> = None; // (refined, global) of the live kind
        if let Some(head) = head {
            for kind in ["s1", "vm", "sf"] {
                let f = self.refine_one_field(plan, head, kind)?;
                if kind == normalize_refine_kind(live_kind) {
                    headline = Some((f.0, f.1));
                }
                fields.push(f.2);
            }
        }
        let shell_json = match shell {
            Some(sh) => self.refine_shell_report(plan, sh)?,
            None => serde_json::Value::Null,
        };
        // Attribution (§27 dec. 6): the inherit run isolates resolution, the
        // gap between the two is what resolving the wall did.
        let attribution = match (head, inherit) {
            (Some(head), Some(inh)) => {
                let live = normalize_refine_kind(live_kind);
                let (rederive, global, _) = self.refine_one_field(plan, head, live)?;
                let (inherited, _, _) = self.refine_one_field(plan, inh, live)?;
                let pct = |a: f64, b: f64| {
                    if b.abs() > 1e-12 {
                        (a - b) / b.abs() * 100.0
                    } else {
                        0.0
                    }
                };
                let res = pct(inherited, global);
                let wall = pct(rederive, inherited);
                // The two runs disagreeing by much more than the correction
                // itself means the cut faces are sitting in re-derived material
                // the driver never saw — i.e. the box is too small.
                let disagree = (rederive - inherited).abs()
                    > 2.0 * (inherited - global).abs().max(1e-12);
                serde_json::json!({
                    "inherit": inherited,
                    "resolutionPct": res,
                    "wallPct": wall,
                    "disagree": disagree,
                })
            }
            _ => serde_json::Value::Null,
        };
        let diag = match head {
            Some(head) => {
                let d = &head.diag;
                serde_json::json!({
                    "drivenNodes": d.driven_nodes,
                    "undrivenNodes": d.undriven_nodes,
                    "driverSlip": d.driver_slip,
                    "faceStress": d.face_stress,
                    "faceOk": d.face_ok(),
                    "excludedCells": d.excluded_cells,
                    "scoredCells": d.scored_cells,
                    "peakNearFace":
                        self.refine_peak_near_face(head, normalize_refine_kind(live_kind))?,
                })
            }
            None => serde_json::Value::Null,
        };
        Ok(serde_json::json!({
            "mode": mode.as_str(),
            "box": {
                "lo": plan.lo, "hi": plan.hi, "h": plan.h, "cells": plan.cells,
            },
            "fields": fields,
            "shell": shell_json,
            "headline": headline.map(|(a, b)| serde_json::json!({ "refined": a, "global": b })),
            "attribution": attribution,
            "diag": diag,
            "solve": head.map(|h| serde_json::json!({
                "iterations": h.iterations, "converged": h.converged,
            })),
            "surfaceRecovery": self.surface_recovery,
            "faceDisagreeLimit": sm::FACE_DISAGREE,
            "gap": self.gap_box_json(plan.lo, plan.hi),
        })
        .to_string())
    }

    /// The `shell` block of the report: the surface reading of each quantity,
    /// against the CELL reading of the same quantity over the same box, plus the
    /// mesh-quality numbers that stand in for a solve residual.
    ///
    /// A surface shell has no iterations and no driver, so its trustworthiness
    /// lives entirely in these: how many elements reported, how they sit against
    /// the cell size, and the traction residual (which must be ~0 — it is zero
    /// by construction, so a non-zero one means the frame arithmetic is wrong,
    /// not that the part is loaded oddly).
    fn refine_shell_report(
        &self,
        plan: &filasim_core::submodel::BoxPlan,
        sh: &ShellState,
    ) -> Result<serde_json::Value, JsValue> {
        let q = &sh.field.quality;
        let scored = sh.scored.iter().filter(|k| **k).count();
        let mut fields = Vec::new();
        for kind in ["s1", "vm", "sf"] {
            let is_sf = kind == "sf";
            let vals = sh.field.values(kind, &sh.opts);
            let mut best: Option<f64> = None;
            let mut sorted: Vec<f64> = Vec::new();
            for (v, &k) in vals.iter().zip(&sh.scored) {
                if !k || !v.is_finite() {
                    continue;
                }
                let v = *v as f64;
                sorted.push(v);
                best = Some(match best {
                    Some(b) if (is_sf && b <= v) || (!is_sf && b >= v) => b,
                    _ => v,
                });
            }
            let Some(value) = best else { continue };
            // The extreme over thousands of elements is an extreme-value
            // statistic. Report the 99.9th percentile beside it so a headline
            // resting on ONE element is visible as one — the surface analogue of
            // the cell path's recovered-vs-raw band.
            sorted.sort_by(|a, b| a.partial_cmp(b).unwrap());
            let idx = if is_sf {
                ((sorted.len() as f64 * 0.001) as usize).min(sorted.len() - 1)
            } else {
                ((sorted.len() as f64 * 0.999) as usize).min(sorted.len() - 1)
            };
            let robust = sorted[idx];
            // What the CELLS say about the same quantity over the same box —
            // the number the rest of the app is showing.
            let cells = self.refine_cells_in_box(plan, kind, is_sf);
            fields.push(serde_json::json!({
                "kind": kind,
                "value": value,
                "robust": robust,
                "global": cells,
                "deltaPct": if cells.is_finite() && cells.abs() > 1e-12 {
                    (value - cells) / cells.abs() * 100.0
                } else {
                    f64::NAN
                },
            }));
        }
        Ok(serde_json::json!({
            "onSubmodel": sh.on_submodel,
            "fields": fields,
            "trisTotal": q.tris_total,
            "trisOk": q.tris_ok,
            "trisScored": scored,
            "skippedSliver": q.skipped_sliver,
            "skippedUnsupported": q.skipped_unsupported,
            "shifted": q.shifted,
            "shiftMax": q.shift_max,
            "edgeHMin": q.edge_h_min,
            "edgeHMean": q.edge_h_mean,
            "edgeHMax": q.edge_h_max,
            "tractionResidual": q.traction_residual,
        }))
    }

    /// The GLOBAL cell reading of one quantity over the refinement box — the
    /// baseline every refined number is quoted against.
    fn refine_cells_in_box(
        &self,
        plan: &filasim_core::submodel::BoxPlan,
        kind: &str,
        is_sf: bool,
    ) -> f64 {
        let Ok(cells) = self.cell_values(kind) else { return f64::NAN };
        let Some((grid, _)) = self.grid.as_ref() else { return f64::NAN };
        let mut best: Option<f64> = None;
        for ci in 0..grid.cell_count() {
            if grid.scale[ci] <= 0.0 {
                continue;
            }
            let (cx, cy, cz) = (ci % grid.nx, (ci / grid.nx) % grid.ny, ci / (grid.nx * grid.ny));
            let c = [
                grid.origin[0] + (cx as f64 + 0.5) * grid.h,
                grid.origin[1] + (cy as f64 + 0.5) * grid.h,
                grid.origin[2] + (cz as f64 + 0.5) * grid.h,
            ];
            if !(0..3).all(|d| c[d] >= plan.lo[d] && c[d] <= plan.hi[d]) {
                continue;
            }
            let v = cells[ci] as f64;
            if !v.is_finite() {
                continue;
            }
            best = Some(match best {
                Some(b) if (is_sf && b <= v) || (!is_sf && b >= v) => b,
                _ => v,
            });
        }
        best.unwrap_or(f64::NAN)
    }

    /// One quantity: the refined extreme over the SCORED cells, its band, its
    /// provenance, and the global's reading of the same quantity over the same
    /// box. Returns `(refined, global, json)`.
    fn refine_one_field(
        &self,
        plan: &filasim_core::submodel::BoxPlan,
        run: &filasim_core::submodel::RefineRun,
        kind: &str,
    ) -> Result<(f64, f64, serde_json::Value), JsValue> {
        // A safety factor is a MINIMUM; a stress is a maximum.
        let is_sf = kind == "sf";
        // The BAND is always recovered-vs-raw — it is the gap between the two
        // conventions, so it cannot be read off whichever one is on screen. The
        // headline still follows the display (§27 dec. 11), which is now the
        // raw reading by default.
        let recovered = self.run_cell_values(run, kind, true);
        let raw = self.run_cell_values(run, kind, false);
        let shown: &[f32] = if self.surface_recovery { &recovered } else { &raw };
        let pick = |v: &[f32]| -> Option<(f64, usize)> {
            v.iter()
                .zip(&run.score)
                .enumerate()
                .filter(|(_, (x, &k))| k && x.is_finite())
                .map(|(i, (x, _))| (*x as f64, i))
                .fold(None, |best: Option<(f64, usize)>, c| match best {
                    Some(b) if (is_sf && b.0 <= c.0) || (!is_sf && b.0 >= c.0) => Some(b),
                    _ => Some(c),
                })
        };
        let (value, at) = pick(shown).ok_or_else(|| {
            err("the refinement scored no cells — the box is entirely boundary shell")
        })?;
        // The band: recovered vs un-recovered, measured over the SAME scored
        // set as the peak, so the number and its uncertainty describe the same
        // cells. Safety factors carry no band — `surface_band` is defined on the
        // stress extreme, and the SF field is the criterion's own reduction.
        let band = (!is_sf)
            .then(|| {
                filasim_core::stress::surface_band_where(
                    &run.grid,
                    &raw,
                    &recovered,
                    &run.score,
                )
            })
            .flatten();
        // The global's reading of the same quantity, over the same region.
        let gcells = self.cell_values(kind)?;
        let (grid, _) = self.grid.as_ref().ok_or_else(|| err("no grid"))?;
        let mut gbest: Option<f64> = None;
        for ci in 0..grid.cell_count() {
            if grid.scale[ci] <= 0.0 {
                continue;
            }
            let (cx, cy, cz) = (ci % grid.nx, (ci / grid.nx) % grid.ny, ci / (grid.nx * grid.ny));
            let c = [
                grid.origin[0] + (cx as f64 + 0.5) * grid.h,
                grid.origin[1] + (cy as f64 + 0.5) * grid.h,
                grid.origin[2] + (cz as f64 + 0.5) * grid.h,
            ];
            if !(0..3).all(|d| c[d] >= plan.lo[d] && c[d] <= plan.hi[d]) {
                continue;
            }
            let v = gcells[ci] as f64;
            if !v.is_finite() {
                continue;
            }
            gbest = Some(match gbest {
                Some(b) if (is_sf && b <= v) || (!is_sf && b >= v) => b,
                _ => v,
            });
        }
        let global = gbest.unwrap_or(f64::NAN);
        let (nx, ny) = (run.grid.nx, run.grid.ny);
        let (ax, ay, az) = (at % nx, (at / nx) % ny, at / (nx * ny));
        Ok((
            value,
            global,
            serde_json::json!({
                "kind": kind,
                "value": value,
                "global": global,
                "deltaPct": if global.is_finite() && global.abs() > 1e-12 {
                    (value - global) / global.abs() * 100.0
                } else {
                    f64::NAN
                },
                "bound": band.map(|b| b.bound),
                "band": band.map(|b| b.band),
                "quality": band.map(|b| b.quality.as_str()),
                // §27 dec. 7: a peak inside infill is a homogenized-continuum
                // value at a scale far below the infill's own period — it is not
                // the stress in any printed filament and must not be quoted as
                // one.
                "inWall": run.skin.get(at).copied().unwrap_or(true),
                "at": {
                    "x": run.grid.origin[0] + (ax as f64 + 0.5) * run.grid.h,
                    "y": run.grid.origin[1] + (ay as f64 + 0.5) * run.grid.h,
                    "z": run.grid.origin[2] + (az as f64 + 0.5) * run.grid.h,
                },
            }),
        ))
    }

    /// Is the scored peak sitting within [`PEAK_NEAR_FACE_CELLS`] of the driven
    /// shell? The box centres exactly where the user clicked (§27 dec. 3), so a
    /// click a couple of mm off the fillet root can put the concentration
    /// against a face, where part of it lies outside the box entirely.
    fn refine_peak_near_face(
        &self,
        run: &filasim_core::submodel::RefineRun,
        kind: &str,
    ) -> Result<bool, JsValue> {
        use filasim_core::submodel::PEAK_NEAR_FACE_CELLS as R;
        let is_sf = kind == "sf";
        let v = self.run_cell_values(run, kind, self.surface_recovery);
        let Some((_, at)) = v
            .iter()
            .zip(&run.score)
            .enumerate()
            .filter(|(_, (x, &k))| k && x.is_finite())
            .map(|(i, (x, _))| (*x as f64, i))
            .fold(None, |best: Option<(f64, usize)>, c| match best {
                Some(b) if (is_sf && b.0 <= c.0) || (!is_sf && b.0 >= c.0) => Some(b),
                _ => Some(c),
            })
        else {
            return Ok(false);
        };
        let (nx, ny, nz) = (run.grid.nx, run.grid.ny, run.grid.nz);
        let (cx, cy, cz) = ((at % nx) as i64, ((at / nx) % ny) as i64, (at / (nx * ny)) as i64);
        let r = R as i64;
        for dz in -r..=r {
            for dy in -r..=r {
                for dx in -r..=r {
                    let (x, y, z) = (cx + dx, cy + dy, cz + dz);
                    if x < 0 || y < 0 || z < 0 {
                        continue;
                    }
                    let (x, y, z) = (x as usize, y as usize, z as usize);
                    if x >= nx || y >= ny || z >= nz {
                        continue;
                    }
                    if run.face_shell[run.grid.cell_index(x, y, z)] {
                        return Ok(true);
                    }
                }
            }
        }
        Ok(false)
    }

    /// Per-cell field of ONE refinement run, through the same chain and in the
    /// same order as the shipping display path (`cell_values_opt`): material
    /// stress factor, directional cut decoupling, then surface recovery.
    fn run_cell_values(
        &self,
        run: &filasim_core::submodel::RefineRun,
        kind: &str,
        recover_on: bool,
    ) -> Vec<f32> {
        let g = &run.grid;
        let factor_owned;
        let factor: &[f32] = if self.material_stress {
            factor_owned = material_factor(g, &run.eps);
            &factor_owned
        } else {
            &run.eps
        };
        let ti_owned;
        let ti: Option<(&[f32], &filasim_core::ti::TiRatios)> = match &run.ti {
            Some((i, r)) => {
                let f: &[f32] = if self.material_stress {
                    ti_owned = material_factor(g, i);
                    &ti_owned
                } else {
                    i
                };
                Some((f, r))
            }
            None => None,
        };
        let solid_owned;
        let stress_factor: &[f32] = match ti {
            Some((i, _)) => {
                solid_owned = factor.iter().zip(i).map(|(t, x)| (t - x).max(0.0)).collect::<Vec<f32>>();
                &solid_owned
            }
            None => factor,
        };
        let cut = cut_normals(g);
        let cut_stress: Option<&[[f32; 3]]> = self.material_stress.then_some(&cut[..]);
        let cells = if kind == "sf" {
            let spec = filasim_core::strength::StrengthSpec {
                measure: filasim_core::strength::SfMeasure::Both,
                strength: self.strength,
                strength_z: self.strength_z,
                shear_z: self.shear_strength_z_eff(),
            };
            let mask: Vec<bool> = g.scale.iter().map(|&s| s > 0.0).collect();
            filasim_core::strength::sf_cells_ti(
                g,
                &run.u,
                self.settings.e0,
                self.settings.nu,
                factor,
                ti,
                &mask,
                &spec,
            )
        } else {
            let k = FieldKind::parse(kind).unwrap_or(FieldKind::S1);
            cell_field_cut(
                g,
                &run.u,
                self.settings.e0,
                self.settings.nu,
                stress_factor,
                ti,
                [0.0; 3],
                k,
                cut_stress,
            )
        };
        if recover_on {
            // Same material gate as the global path — a submodel of a printed
            // part carries the same skin/infill step.
            recover_surface_material(g, &cells, Some(&material_factor(g, &run.eps)))
        } else {
            cells
        }
    }

    /// The refined box's own voxel hull + cell edges, for the viewport. Drawn
    /// in place inside the box with the global surface ghosted (§27 dec. 15).
    /// `[positions, edges, displacements, edgeDisplacements]` — the same shape
    /// `voxel_results` returns, so the box deflects with the part instead of
    /// hanging at the rest pose while the surface around it moves.
    pub fn refine_hull(&self) -> Result<js_sys::Array, JsValue> {
        let st = self.refine.as_ref().ok_or_else(|| err("no local refinement"))?;
        let head = st.head.as_ref().ok_or_else(|| {
            err("this refinement has no sub grid — a surface reading has no voxel hull to draw")
        })?;
        let g = &head.grid;
        let (tris, edges) = g.surface_mesh();
        // Hull vertices and cell-edge endpoints lie exactly ON sub-grid nodes.
        let at_nodes = |points: &[f32]| -> Vec<f32> {
            let (mx, my, mz) = (g.nx + 1, g.ny + 1, g.nz + 1);
            let (h, o) = (g.h, g.origin);
            let mut out = Vec::with_capacity(points.len());
            for p in points.chunks_exact(3) {
                let x = (((p[0] as f64 - o[0]) / h).round() as usize).min(mx - 1);
                let y = (((p[1] as f64 - o[1]) / h).round() as usize).min(my - 1);
                let z = (((p[2] as f64 - o[2]) / h).round() as usize).min(mz - 1);
                let n = (z * my + y) * mx + x;
                out.extend_from_slice(&head.u[3 * n..3 * n + 3]);
            }
            out
        };
        let tri_disp = at_nodes(&tris);
        let edge_disp = at_nodes(&edges);
        Ok(js_sys::Array::of4(
            &js_sys::Float32Array::from(tris.as_slice()),
            &js_sys::Float32Array::from(edges.as_slice()),
            &js_sys::Float32Array::from(tri_disp.as_slice()),
            &js_sys::Float32Array::from(edge_disp.as_slice()),
        ))
    }

    /// The PART SURFACE inside the box, carrying the refined field: the CAD
    /// triangles clipped to the box, sampled off the sub grid exactly the way
    /// `result_field` samples the global one.
    ///
    /// Why clip rather than select whole triangles: tessellation has nothing to
    /// do with the box. One flat CAD face can be two triangles spanning the
    /// whole part, and a whole-triangle test would then show an empty box —
    /// or, taking any triangle that touches, paint refined colour far outside
    /// the region that was actually refined.
    ///
    /// `[positions, values, displacements]`, flat f32, 3 vertices per triangle.
    pub fn refine_surface(&self, kind: &str) -> Result<js_sys::Array, JsValue> {
        let st = self.refine.as_ref().ok_or_else(|| err("no local refinement"))?;
        if let Some(sh) = st.shell.as_ref() {
            return self.refine_shell_surface(st, sh, kind);
        }
        if let Some(dp) = st.deep.as_ref() {
            return self.refine_deep_surface(st, dp, kind);
        }
        let run = st
            .head
            .as_ref()
            .ok_or_else(|| err("this refinement produced neither a sub grid nor a surface"))?;
        let g = &run.grid;
        let (lo, hi) = (st.plan.lo, st.plan.hi);
        // Half a sub-cell of slack: a surface vertex exactly on the box face
        // must not be dropped by floating-point noise.
        let eps = 1e-6 * g.h.max(1.0);
        let tris = clip_tris_to_box(&self.mesh.tris, lo, hi, eps);
        if tris.is_empty() {
            return Err(err("no part surface inside the refinement box"));
        }
        let cells = self.run_cell_values(run, normalize_refine_kind(kind), self.surface_recovery);
        // §27 dec. 12: the excluded shell is blanked to NaN (mask grey), exactly
        // as `refine_field` does for the hull and `result_field` does for the
        // criterion fields — the picture must show the cells the number is
        // allowed to come from, and no others.
        let scored = |ci: usize| run.score.get(ci).copied().unwrap_or(false);
        let mut values = if self.smooth_stress {
            let nodal = recover_nodal_where(g, &cells, &|ci| g.scale[ci] > 0.0 && scored(ci));
            sample_nodal_values(&tris, g, &nodal, &cells)
        } else {
            sample_cell_values(&tris, g, &cells)
        };
        let flags: Vec<f32> =
            (0..g.cell_count()).map(|ci| if scored(ci) { 0.0 } else { 1.0 }).collect();
        for (v, f) in values.iter_mut().zip(sample_cell_values(&tris, g, &flags)) {
            if f > 0.5 {
                *v = f32::NAN;
            }
        }
        // Displacement at the true surface point (the vertices are NOT on grid
        // nodes here), through the submodel's own active-node-weighted
        // interpolation — the one the cut-face driver is built on.
        let act = filasim_core::solve::active_nodes(g);
        let mut disp = Vec::with_capacity(tris.len() * 9);
        for t in &tris {
            for v in 0..3 {
                let p = [t[3 * v] as f64, t[3 * v + 1] as f64, t[3 * v + 2] as f64];
                let u = filasim_core::submodel::sample_u(g, &run.u, &act, p).unwrap_or([0.0; 3]);
                disp.extend_from_slice(&[u[0] as f32, u[1] as f32, u[2] as f32]);
            }
        }
        let flat: Vec<f32> = tris.iter().flat_map(|t| t.iter().copied()).collect();
        Ok(js_sys::Array::of3(
            &js_sys::Float32Array::from(flat.as_slice()),
            &js_sys::Float32Array::from(values.as_slice()),
            &js_sys::Float32Array::from(disp.as_slice()),
        ))
    }

    /// `refine_surface` for a §28 deep-probe reading: the box surface clipped
    /// to the deepest box, the scored triangles carrying A1eq's corner values
    /// (linear across each triangle — the recovery is a point reading at the
    /// corners), everything else mask grey. The scored triangles lie wholly
    /// inside the box, so `max(drawn) = reported` exactly.
    fn refine_deep_surface(&self, st: &RefineState, dp: &DeepState, kind: &str) -> Result<js_sys::Array, JsValue> {
        let run = st.head.as_ref().ok_or_else(|| err("no sub grid"))?;
        let mesh = dp.surface.as_ref().map_or(&self.mesh, |s| &s.mesh);
        let (lo, hi) = (st.plan.lo, st.plan.hi);
        let eps = 1e-6 * st.plan.h.max(1.0);
        let (tris, parent) = clip_tris_to_box_parents(&mesh.tris, lo, hi, eps);
        if tris.is_empty() {
            return Err(err("no part surface inside the refinement box"));
        }
        let pk = match normalize_refine_kind(kind) {
            "vm" => filasim_core::deepprobe::PeakKind::VonMises,
            "sf" => filasim_core::deepprobe::PeakKind::Sf(dp.spec),
            _ => filasim_core::deepprobe::PeakKind::S1,
        };
        let mut slot = std::collections::HashMap::with_capacity(dp.tris.len());
        for (j, &t) in dp.tris.iter().enumerate() {
            slot.insert(t, j);
        }
        let mut values = Vec::with_capacity(tris.len() * 3);
        for (frag, &p) in tris.iter().zip(&parent) {
            let corner = slot.get(&p).map(|&j| dp.corners[j]);
            let src = &mesh.tris[p as usize];
            for v in 0..3 {
                let val = match corner {
                    Some(c) => {
                        // Barycentric weights of the fragment vertex in its parent.
                        let q = [frag[3 * v] as f64, frag[3 * v + 1] as f64, frag[3 * v + 2] as f64];
                        let w = barycentric(src, q);
                        let mut acc = 0f64;
                        let mut ok = true;
                        for k in 0..3 {
                            match c[k] {
                                Some(cc) => acc += w[k] * pk.value(cc.sigma),
                                None => ok = false,
                            }
                        }
                        if ok { acc as f32 } else { f32::NAN }
                    }
                    None => f32::NAN,
                };
                values.push(val);
            }
        }
        let act = filasim_core::solve::active_nodes(&run.grid);
        let mut disp = Vec::with_capacity(tris.len() * 9);
        for t in &tris {
            for v in 0..3 {
                let p = [t[3 * v] as f64, t[3 * v + 1] as f64, t[3 * v + 2] as f64];
                let u = filasim_core::submodel::sample_u(&run.grid, &run.u, &act, p).unwrap_or([0.0; 3]);
                disp.extend_from_slice(&[u[0] as f32, u[1] as f32, u[2] as f32]);
            }
        }
        let flat: Vec<f32> = tris.iter().flat_map(|t| t.iter().copied()).collect();
        Ok(js_sys::Array::of3(
            &js_sys::Float32Array::from(flat.as_slice()),
            &js_sys::Float32Array::from(values.as_slice()),
            &js_sys::Float32Array::from(disp.as_slice()),
        ))
    }

    /// `refine_surface` for a SURFACE-SHELL reading: the part's own triangles,
    /// clipped to the box, each fragment carrying its PARENT element's stress.
    ///
    /// Flat by construction — one constant-strain element, one value — and
    /// deliberately not smoothed. The cell path's nodal recovery exists to undo
    /// a piecewise-constant *cell* field; averaging here would blur across the
    /// CAD's own feature edges, where the stress really is discontinuous, and
    /// would put a value on screen that no element ever reported.
    fn refine_shell_surface(
        &self,
        st: &RefineState,
        sh: &ShellState,
        kind: &str,
    ) -> Result<js_sys::Array, JsValue> {
        let (lo, hi) = (st.plan.lo, st.plan.hi);
        let eps = 1e-6 * st.plan.h.max(1.0);
        let src: Vec<[f32; 9]> = sh.sel.iter().map(|&i| self.mesh.tris[i as usize]).collect();
        let (tris, parent) = clip_tris_to_box_parents(&src, lo, hi, eps);
        if tris.is_empty() {
            return Err(err("no part surface inside the refinement box"));
        }
        // Elements the reading may not come from are blanked to NaN — mask grey —
        // so the picture and the number describe the same set (§27 dec. 12).
        let vals = sh.field.values(normalize_refine_kind(kind), &sh.opts);
        let mut values = Vec::with_capacity(tris.len() * 3);
        for &p in &parent {
            let v = if sh.scored.get(p as usize).copied().unwrap_or(false) {
                vals[p as usize]
            } else {
                f32::NAN
            };
            values.extend_from_slice(&[v, v, v]);
        }
        // Deflection comes off whichever grid the shell was read from, through
        // the same weighted interpolation the rest of the overlay uses.
        let (grid, _) = self.grid.as_ref().ok_or_else(|| err("no grid"))?;
        let sol = self.solution.as_ref().ok_or_else(|| err("no solution"))?;
        let (g, u) = match st.head.as_ref() {
            Some(h) => (&h.grid, &h.u),
            None => (grid, &sol.u),
        };
        let act = filasim_core::solve::active_nodes(g);
        let mut disp = Vec::with_capacity(tris.len() * 9);
        for t in &tris {
            for v in 0..3 {
                let p = [t[3 * v] as f64, t[3 * v + 1] as f64, t[3 * v + 2] as f64];
                let d = filasim_core::submodel::sample_u(g, u, &act, p).unwrap_or([0.0; 3]);
                disp.extend_from_slice(&[d[0] as f32, d[1] as f32, d[2] as f32]);
            }
        }
        let flat: Vec<f32> = tris.iter().flat_map(|t| t.iter().copied()).collect();
        Ok(js_sys::Array::of3(
            &js_sys::Float32Array::from(flat.as_slice()),
            &js_sys::Float32Array::from(values.as_slice()),
            &js_sys::Float32Array::from(disp.as_slice()),
        ))
    }

    /// Field on the refined hull: one value per hull vertex (3 per triangle),
    /// same convention as `voxel_result_field` so the box shades like the
    /// global surface it sits in — and, per §27 dec. 15, is coloured on the
    /// GLOBAL legend range by the caller.
    ///
    /// Cells the reading is NOT allowed to come from — the driven-face shell and
    /// the BC singularity zone (§27 dec. 12) — come back NaN, which the renderer
    /// draws in its neutral mask grey. Same idiom as the §20 criterion fields,
    /// and it is what makes the picture and the reported number describe the
    /// same cells: colouring the excluded shell put values on screen that are
    /// above anything the card is willing to report.
    pub fn refine_field(&self, kind: &str) -> Result<Vec<f32>, JsValue> {
        let st = self.refine.as_ref().ok_or_else(|| err("no local refinement"))?;
        let run = st.head.as_ref().ok_or_else(|| {
            err("this refinement has no sub grid — a surface reading has no voxel hull to draw")
        })?;
        let cells = self.run_cell_values(run, normalize_refine_kind(kind), self.surface_recovery);
        let g = &run.grid;
        let (tris, _edges, cell_of_tri) = g.surface_mesh_where(&|_| true);
        let scored = |ci: usize| run.score.get(ci).copied().unwrap_or(false);
        if self.smooth_stress {
            // Excluded cells stay out of the recovery too, so they cannot drag
            // their scored neighbours before being blanked.
            let nodal = recover_nodal_where(g, &cells, &|ci| g.scale[ci] > 0.0 && scored(ci));
            let (mx, my, mz) = (g.nx + 1, g.ny + 1, g.nz + 1);
            let (h, o) = (g.h, g.origin);
            let mut out = Vec::with_capacity(tris.len() / 3);
            for (t, p) in tris.chunks_exact(3).enumerate() {
                if !scored(cell_of_tri[t / 3] as usize) {
                    out.push(f32::NAN);
                    continue;
                }
                let x = (((p[0] as f64 - o[0]) / h).round() as usize).min(mx - 1);
                let y = (((p[1] as f64 - o[1]) / h).round() as usize).min(my - 1);
                let z = (((p[2] as f64 - o[2]) / h).round() as usize).min(mz - 1);
                out.push(nodal[(z * my + y) * mx + x]);
            }
            Ok(out)
        } else {
            let mut out = Vec::with_capacity(cell_of_tri.len() * 3);
            for &ci in &cell_of_tri {
                let v = if scored(ci as usize) { cells[ci as usize] } else { f32::NAN };
                out.extend_from_slice(&[v, v, v]);
            }
            Ok(out)
        }
    }

    /// Drop the refinement. A reading, not a result: the front end calls this
    /// on every input change (§27 dec. 16), and the engine drops it whenever
    /// the grid or the result roster does.
    pub fn clear_refine(&mut self) {
        self.refine = None;
    }

    /// DESIGN §15 — begin an orientation sweep: build the compact per-cell
    /// stress-tensor field (one entry per surviving cell across all folded
    /// results) and the pitch/roll hemisphere grid. `ids` are result-stash ids
    /// to fold worst-case (multi-load-step); an EMPTY list folds the current
    /// solution only. Every folded result must live on the current analysis
    /// grid (structural solves — the build sim is out of scope). The layer
    /// criterion is the §15 tension+shear interaction against `strength_z` /
    /// the effective interlayer shear strength; allowables scale with the
    /// solve's per-cell stiffness factor exactly like the SF plots. A fixed
    /// ring around rigid-constraint nodes (Fixed / Frictionless /
    /// Displacement / Cylindrical — NOT loads, NOT the compliant Elastic
    /// foundation) is
    /// excluded from the scored value but still reported in the all-cells
    /// value (§15 dec. 3). Returns JSON
    /// `{ n, stepDeg, pixels, cellsSeen, cellsKept, scoredCells }`;
    /// pixel index = i_pitch·n + i_roll, both axes −90°..+90°.
    /// Resolve the results an orientation sweep folds: stash ids, or the
    /// current solution for an empty list. Each must live on the current
    /// analysis grid (structural solves — the build sim is out of scope).
    /// Returns (solution, eps-with-scale-fallback) pairs.
    fn sweep_folds(&self, ids: &js_sys::Array) -> Result<Vec<(&Solution, &[f32])>, JsValue> {
        let (grid, _) = self.grid.as_ref().ok_or_else(|| err("no grid — run Solve first"))?;
        let dims_ok = |sol: &Solution| {
            sol.mx == grid.nx + 1 && sol.my == grid.ny + 1 && sol.mz == grid.nz + 1
        };
        let mut folds: Vec<(&Solution, &[f32])> = Vec::new();
        if ids.length() == 0 {
            let sol = self
                .solution
                .as_ref()
                .ok_or_else(|| err("no solution — run Solve or Optimize"))?;
            if !dims_ok(sol) {
                return Err(err("orientation sweep needs a structural result on the analysis grid"));
            }
            folds.push((sol, self.solution_eps.as_deref().unwrap_or(grid.scale.as_slice())));
        } else {
            for id in ids.iter() {
                let id =
                    id.as_string().ok_or_else(|| err("orientation sweep: ids must be strings"))?;
                let r = self
                    .results
                    .get(&id)
                    .ok_or_else(|| err(&format!("unknown result '{id}'")))?;
                if !dims_ok(&r.sol) {
                    return Err(err(&format!("result '{id}' predates the current grid")));
                }
                folds.push((&r.sol, r.eps.as_deref().unwrap_or(grid.scale.as_slice())));
            }
        }
        Ok(folds)
    }

    /// Constraint-ring mask for the current grid + BCs (rigid constraints
    /// only — see `orientation_sweep_begin`).
    fn constraint_ring(&self) -> Result<Vec<bool>, JsValue> {
        use filasim_core::orient;
        let (grid, _) = self.grid.as_ref().ok_or_else(|| err("no grid"))?;
        // Purely geometric — only the per-BC node lists are read, which don't
        // depend on any body load, so skip it entirely.
        let asm = assemble(&self.mesh, grid, &self.bcs, None, &self.settings)
            .map_err(err)?;
        let constraint_nodes: Vec<&[u32]> = self
            .bcs
            .iter()
            .zip(&asm.bc_nodes)
            .filter(|(bc, _)| {
                matches!(
                    bc.kind,
                    BcKind::Fixed
                        | BcKind::Frictionless
                        | BcKind::Displacement(_, _)
                        | BcKind::Cylindrical(_)
                )
            })
            .map(|(_, nodes)| nodes.as_slice())
            .collect();
        Ok(orient::constraint_ring_mask(grid, &constraint_nodes))
    }

    /// **BC singularity exclusion** (DESIGN §20 dec. 5/6) for `bc_sets` — one
    /// entry per included load step, so the criterion mask is the SAME for
    /// every step of an envelope. A BC contributes its attached nodes when it
    /// is an artificial infinite-stiffness interface: fixed / displacement /
    /// cylindrical supports and §16 RIGID mounts. Deliberately NOT included:
    /// - force / pressure / bearing / moment pads and deformable masses — an
    ///   under-sized load introduction is a REAL failure mode the criterion
    ///   must keep seeing (dec. 6);
    /// - elastic (Winkler) supports, whose whole point is a compliant mount
    ///   that spreads the interface stress physically;
    /// - **frictionless supports**. Listed here until 2026-08-01 on the
    ///   grounds that a penalty-enforced kinematic constraint is a penalty-
    ///   enforced kinematic constraint. It is not the same animal: Fixed bonds
    ///   all three DOFs, and it is that tangential bond — material that cannot
    ///   slide or contract against a rigid face — which produces the
    ///   non-convergent corner stress the exclusion exists for. Frictionless
    ///   holds ONE direction and leaves the surface free to deform in plane;
    ///   it is a roller, and on a half/quarter model it is a SYMMETRY PLANE,
    ///   an exact boundary condition with no artifact to exclude. Excluding it
    ///   deleted the answer: on the Kirsch plate the peak sits on the symmetry
    ///   plane, so the criterion blanked the very cell it exists to find
    ///   (`bin/kirschbench --excl`).
    ///
    /// Each patch gets its own physical radius, so a small tab and a large
    /// clamped face are treated at their own scales.
    fn bc_exclusion(&self, grid: &VoxelGrid, bc_sets: &[&[BcSpec]]) -> Result<Vec<bool>, JsValue> {
        let mut patches: Vec<Vec<u32>> = Vec::new();
        for bcs in bc_sets {
            if bcs.is_empty() {
                continue;
            }
            // Purely geometric — only the per-BC node lists are read, so no
            // body load is needed.
            let asm = assemble(&self.mesh, grid, bcs, None, &self.settings).map_err(err)?;
            for (bc, nodes) in bcs.iter().zip(&asm.bc_nodes) {
                let rigid_iface = match &bc.kind {
                    BcKind::Fixed | BcKind::Displacement(_, _) => true,
                    // A roller / symmetry plane — see the doc comment.
                    BcKind::Frictionless => false,
                    // Same penalty-enforced kinematic constraint; an all-free
                    // cylindrical support constrains nothing, so it excludes
                    // nothing.
                    BcKind::Cylindrical(dofs) => dofs.iter().any(|&d| d),
                    // A rigid mount whose patch is degenerate (< 3 nodes) falls
                    // back to a deformable load in `assemble` — no artificial
                    // stiffness, nothing to exclude.
                    BcKind::Mass { rigid, .. } => *rigid && nodes.len() >= 3,
                    _ => false,
                };
                if rigid_iface && !nodes.is_empty() {
                    patches.push(nodes.clone());
                }
            }
        }
        if patches.is_empty() {
            return Ok(Vec::new()); // no rigid constraints ⇒ the pre-§20 criterion
        }
        let refs: Vec<&[u32]> = patches.iter().map(|p| p.as_slice()).collect();
        Ok(filasim_core::strength::bc_exclusion(grid, &refs))
    }

    /// The exclusion for the CURRENT bcs (the live solution's step) — what the
    /// greyed `sf*x` criterion fields plot.
    fn bc_exclusion_live(&self) -> Vec<bool> {
        let Some((grid, _)) = self.grid.as_ref() else { return Vec::new() };
        self.bc_exclusion(grid, &[&self.bcs]).unwrap_or_default()
    }

    /// The §17/§20 criterion of ONE displacement field on the analysis grid:
    /// `sf_cells → smooth_masked → sf_min` over the BC-excluded mask — i.e.
    /// the MINIMUM of exactly the field `result_field("sfx")` plots.
    /// Returns (SF_crit, smoothed field, mask, exclusion-dropped).
    ///
    /// The last flag is `true` when the support exclusion covered every cell
    /// and had to be dropped to keep the criterion meaningful — see
    /// `strength::criterion_mask_checked`. It travels with the number because
    /// the fallback is a WEAKER criterion than the caller asked for, and
    /// presenting it as a clean result is exactly the silent failure the guard
    /// exists to stop.
    fn criterion_of(
        &self,
        grid: &VoxelGrid,
        u: &[f32],
        eps: &[f32],
        measure: filasim_core::strength::SfMeasure,
        bc_excl: &[bool],
    ) -> (f64, Vec<f32>, Vec<bool>, bool) {
        use filasim_core::strength as sg;
        let spec = sg::StrengthSpec {
            measure,
            strength: self.strength,
            strength_z: self.strength_z,
            shear_z: self.shear_strength_z_eff(),
        };
        let (mask, dropped) = sg::criterion_mask_checked(grid, &[], &[], false, bc_excl);
        let cells = sg::sf_cells(grid, u, self.settings.e0, self.settings.nu, eps, &mask, &spec);
        let sm = sg::smooth_masked(grid, &cells, &mask);
        let crit = sg::sf_min(grid, &sm, &mask);
        (crit, sm, mask, dropped)
    }

    /// World position + value of the WORST scored cell of a smoothed criterion
    /// field — where the part is closest to failing, once the support
    /// singularity is out of the way. This is what the Settings Optimizer pins
    /// so "SF 1.84" always comes with a "…right here".
    fn worst_scored_cell(
        grid: &VoxelGrid,
        smoothed: &[f32],
        mask: &[bool],
    ) -> Option<([f64; 3], f64)> {
        let mut best: Option<(usize, f32)> = None;
        for (ci, &m) in mask.iter().enumerate() {
            if !m || grid.scale[ci] <= 0.0 {
                continue;
            }
            let v = smoothed[ci];
            if best.map_or(true, |(_, b)| v < b) {
                best = Some((ci, v));
            }
        }
        let (ci, v) = best?;
        let (cx, cy, cz) =
            (ci % grid.nx, (ci / grid.nx) % grid.ny, ci / (grid.nx * grid.ny));
        Some((
            [
                grid.origin[0] + (cx as f64 + 0.5) * grid.h,
                grid.origin[1] + (cy as f64 + 0.5) * grid.h,
                grid.origin[2] + (cz as f64 + 0.5) * grid.h,
            ],
            v as f64,
        ))
    }

    /// **Criterion of the LIVE solution** (DESIGN §17 dec. 4 + §20 dec. 5):
    /// SF_crit and where it binds, computed from whatever result is currently
    /// active — no solve, no re-assembly, nothing invalidated. This is how the
    /// Settings Optimizer verifies its delivery after the standard As-Printed
    /// run: the number comes from the SAME field the user is looking at.
    /// JSON `{ sf, excludedCells, scoredCells, worst: {x, y, z, sf} | null }`.
    pub fn criterion_sf(&self, measure: &str) -> Result<String, JsValue> {
        let sol =
            self.solution.as_ref().ok_or_else(|| err("no solution — run Solve or Optimize"))?;
        let (grid, _) = self.grid.as_ref().ok_or_else(|| err("no grid"))?;
        if sol.mx != grid.nx + 1 || sol.my != grid.ny + 1 || sol.mz != grid.nz + 1 {
            return Err(err("the active result predates the current analysis grid"));
        }
        let scale_eps;
        let eps: &[f32] = match self.solution_eps.as_deref() {
            Some(e) if e.len() == grid.cell_count() => e,
            _ => {
                scale_eps = grid.scale.clone();
                &scale_eps
            }
        };
        let excl = self.bc_exclusion_live();
        let m = filasim_core::strength::SfMeasure::parse(measure)
            .unwrap_or(filasim_core::strength::SfMeasure::Both);
        let (crit, sm, mask, excl_dropped) = self.criterion_of(grid, &sol.u, eps, m, &excl);
        let worst = Self::worst_scored_cell(grid, &sm, &mask);
        // How peaked the field is at the binding cell (§17 dec. 4, 2026-07-25):
        // ~1 = a broad weak region, SF_crit is a converged property of the
        // part; well above 1 = a notch tip, where SF_crit keeps falling as the
        // mesh is refined. Reported so the UI can say so instead of the old
        // trim silently papering over it.
        let riser = filasim_core::strength::riser_ratio(grid, &sm, &mask).map(|(_, r)| r);
        // Discretization band of the VERDICT, same idea as `field_uncertainty`:
        // `sf` above is scored on the raw per-cell field (the conservative
        // figure, unchanged), `sfStable` on the surface-recovered one. Their
        // gap is how much of the safety factor is staircase. Purely additive —
        // `sf` itself is untouched, so no result moves.
        let sf_stable = {
            let rec = filasim_core::stress::recover_surface_material(
                grid,
                &sm,
                Some(&material_factor(grid, eps)),
            );
            filasim_core::strength::sf_min(grid, &rec, &mask)
        };
        let sf_band = if sf_stable > 0.0 { ((sf_stable - crit) / sf_stable).max(0.0) } else { 0.0 };
        let quality = if sf_band < filasim_core::stress::BAND_RESOLVED {
            filasim_core::stress::MeshQuality::Resolved
        } else if sf_band < filasim_core::stress::BAND_MARGINAL {
            filasim_core::stress::MeshQuality::Marginal
        } else {
            filasim_core::stress::MeshQuality::Unresolved
        };
        Ok(serde_json::json!({
            "sf": crit,
            // Identical to `sf` since the trim was retired — kept so callers
            // written against the old two-number contract keep working.
            "rawMin": worst.map(|(_, v)| v).unwrap_or(crit),
            "riserRatio": riser,
            // The mesh-stable companion to `sf` and how far apart they are;
            // `sf` stays the number a verdict is taken from.
            "sfStable": sf_stable,
            "sfBand": sf_band,
            "meshQuality": quality.as_str(),
            "excludedCells": excl.iter().filter(|&&e| e).count(),
            "scoredCells": mask.iter().filter(|&&m| m).count(),
            // The support exclusion covered the whole part and was dropped:
            // this SF is scored on every cell, support artifacts included.
            "exclusionDropped": excl_dropped,
            "worst": worst.map(|(p, v)| serde_json::json!({
                "x": p[0], "y": p[1], "z": p[2], "sf": v,
            })),
        })
        .to_string())
    }

    /// Per-CELL layer-adhesion SF for build direction `(a, b, c)`, min-folded
    /// across the `ids` result set (see `sweep_folds`).
    fn layer_sf_cells_folded(
        &self,
        a: f64,
        b: f64,
        c: f64,
        ids: &js_sys::Array,
    ) -> Result<Vec<f32>, JsValue> {
        use filasim_core::orient;
        let folds = self.sweep_folds(ids)?;
        let (grid, _) = self.grid.as_ref().ok_or_else(|| err("no grid"))?;
        let len = (a * a + b * b + c * c).sqrt().max(1e-12);
        let n_dir = [a / len, b / len, c / len];
        let strength_s = self.shear_strength_z_eff();
        let mut cells: Option<Vec<f32>> = None;
        for (sol, eps) in folds {
            let f = orient::layer_sf_cells(
                grid,
                &sol.u,
                self.settings.e0,
                self.settings.nu,
                eps,
                [0.0; 3],
                self.strength_z,
                strength_s,
                n_dir,
                SF_CAP,
            );
            cells = Some(match cells {
                None => f,
                Some(mut acc) => {
                    for (av, fv) in acc.iter_mut().zip(&f) {
                        *av = av.min(*fv);
                    }
                    acc
                }
            });
        }
        Ok(cells.unwrap())
    }

    /// Per-vertex layer-adhesion SF for ONE build direction `n = (a, b, c)` —
    /// the preview recolor when a heatmap pixel is clicked. Folds the same
    /// result set as `orientation_sweep_begin` (elementwise min across load
    /// steps), sampled to the display surface exactly like `result_field`
    /// (smooth or per-cell). NOT ring-masked — the smoothed STL surface
    /// hides nothing (greying happens on the per-cell voxel hull, below).
    pub fn layer_sf_field(
        &self,
        a: f64,
        b: f64,
        c: f64,
        ids: js_sys::Array,
    ) -> Result<Vec<f32>, JsValue> {
        let cells = self.layer_sf_cells_folded(a, b, c, &ids)?;
        let (grid, _) = self.grid.as_ref().ok_or_else(|| err("no grid"))?;
        if self.smooth_stress {
            let nodal = recover_nodal(grid, &cells);
            Ok(sample_nodal_values(&self.mesh.tris, grid, &nodal, &cells))
        } else {
            Ok(sample_cell_values(&self.mesh.tris, grid, &cells))
        }
    }

    /// Voxel-hull variant of `layer_sf_field`: one value per hull vertex
    /// (the owning cell's — crisp per-cell, like `voxel_result_field`).
    /// Constraint-ring cells (excluded from the sweep SCORE, §15 dec. 3)
    /// return NaN — the viewer paints them flat GREY, so the voxel view
    /// shows exactly which cells the score ignores.
    pub fn layer_sf_voxel_field(
        &self,
        a: f64,
        b: f64,
        c: f64,
        ids: js_sys::Array,
    ) -> Result<Vec<f32>, JsValue> {
        let mut cells = self.layer_sf_cells_folded(a, b, c, &ids)?;
        let ring = self.constraint_ring()?;
        for (v, &m) in cells.iter_mut().zip(&ring) {
            if m {
                *v = f32::NAN;
            }
        }
        let (grid, _) = self.grid.as_ref().ok_or_else(|| err("no grid"))?;
        let (_tris, _edges, cell_of_tri) = grid.surface_mesh_where(&|_| true);
        let mut out = Vec::with_capacity(cell_of_tri.len() * 3);
        for &ci in &cell_of_tri {
            let v = cells[ci as usize];
            out.extend_from_slice(&[v, v, v]);
        }
        Ok(out)
    }

    pub fn orientation_sweep_begin(
        &mut self,
        ids: js_sys::Array,
        step_deg: f64,
    ) -> Result<String, JsValue> {
        use filasim_core::orient;
        self.sweep = None;
        let step = step_deg.clamp(1.0, 45.0);
        // Constraint-ring mask from the CURRENT BCs (per-BC node lists).
        let ring = self.constraint_ring()?;
        let folds = self.sweep_folds(&ids)?;
        let (grid, _) = self.grid.as_ref().ok_or_else(|| err("no grid — run Solve first"))?;

        let strength_s = self.shear_strength_z_eff();
        let mut builder = orient::SweepBuilder::new(SF_CAP);
        // Orientation-independent MATERIAL SF floor across the same folds —
        // the readout's "orientation won't save this part" number (§15 dec. 5).
        let mut sfm_min = SF_CAP;
        for (sol, eps) in &folds {
            builder.add_result(
                grid,
                &sol.u,
                self.settings.e0,
                self.settings.nu,
                eps,
                [0.0; 3],
                self.strength_z,
                strength_s,
                &ring,
            );
            let vm = cell_field_eigen(
                grid, &sol.u, self.settings.e0, self.settings.nu, eps, [0.0; 3],
                FieldKind::VonMises,
            );
            for (i, v) in vm.iter().enumerate() {
                if eps[i] > 0.0 && *v > 1e-9 {
                    sfm_min = sfm_min.min((self.strength as f32 * eps[i] / v).min(SF_CAP));
                }
            }
        }
        let field = builder.finish();
        let (n, dirs) = orient::hemisphere_grid(step);
        let meta = serde_json::json!({
            "n": n,
            "stepDeg": step,
            "pixels": n * n,
            "cellsSeen": field.cells_seen,
            "cellsKept": field.cells_kept(),
            "scoredCells": field.scored_cells(),
            "materialSfMin": sfm_min,
        });
        self.sweep = Some(SweepCtx { field, dirs });
        Ok(meta.to_string())
    }

    /// Sweep pixels `[start, start+count)` of the flattened grid started by
    /// `orientation_sweep_begin`. Returns `[scored, all]` — two Float32Arrays
    /// of min layer-adhesion SF per pixel: `scored` excludes the constraint
    /// ring, `all` hides nothing; both capped at SF_CAP. Chunk the calls so
    /// the worker can post progress between them.
    pub fn orientation_sweep_rows(&self, start: u32, count: u32) -> Result<js_sys::Array, JsValue> {
        let ctx = self
            .sweep
            .as_ref()
            .ok_or_else(|| err("no active sweep — call orientation_sweep_begin"))?;
        let a = (start as usize).min(ctx.dirs.len());
        let b = (a + count as usize).min(ctx.dirs.len());
        let out = ctx.field.sweep(&ctx.dirs[a..b]);
        let scored: Vec<f32> = out.iter().map(|v| v.0).collect();
        let all: Vec<f32> = out.iter().map(|v| v.1).collect();
        Ok(js_sys::Array::of2(
            &js_sys::Float32Array::from(scored.as_slice()),
            &js_sys::Float32Array::from(all.as_slice()),
        ))
    }

    /// Drop the sweep context built by `orientation_sweep_begin`.
    pub fn orientation_sweep_end(&mut self) {
        self.sweep = None;
    }

    /// **Settings Optimizer** (DESIGN §20): search uniform print settings —
    /// perimeters × infill % — for the LIGHTEST print whose safety factor still
    /// clears `sfTarget`.
    ///
    /// Everything runs on the CURRENT analysis grid (dec. 9): each candidate is
    /// re-classified into skin / composite-wall / infill cells there and solved
    /// under every included load step, then reduced to the §17 criterion with
    /// the §20 BC exclusion applied. Line width, layer height and pattern are
    /// held at the user's values — they are printer choices, not strength knobs
    /// (dec. 4); the shell count follows the walls
    /// (`ceil(perimeters·lineWidth / layerHeight)`).
    ///
    /// `mode: "search"` (default) walks the dec. 8 bisection + weight pruning
    /// (typically 15–30 solves). `mode: "full"` backfills the whole 8 × 13
    /// landscape, skipping the `skip` cells a previous call already solved.
    ///
    /// `progress` receives one JSON push per solved candidate. Returns JSON
    /// `{ walls, densities, candidates, winner, feasible, bestSf, prunedWalls,
    /// solves, excludedCells, scoredCells, … }`.
    pub fn settings_sweep(
        &mut self,
        opts_json: &str,
        progress: &js_sys::Function,
    ) -> Result<String, JsValue> {
        use filasim_core::settings as st;
        let opts: SettingsSweepOpts = serde_json::from_str(opts_json).map_err(err)?;
        self.ensure_grid()?;
        let (grid, levels) = self.grid.as_ref().unwrap();
        let (levels, grid) = (*levels, grid);

        // Load steps, exactly as the optimizer registers them (§13/§16): the
        // first case is primary, the rest weighted extras; each assembles
        // MASS-ONLY so the candidate's own self-weight rides the RHS.
        let primary_bcs: &[BcSpec] =
            if self.load_cases.is_empty() { &self.bcs } else { &self.load_cases[0].0 };
        let primary_accel =
            if self.load_cases.is_empty() { self.accel } else { self.load_cases[0].2 };
        let asm = assemble(
            &self.mesh,
            grid,
            primary_bcs,
            Self::mass_only_body(primary_accel, self.density),
            &self.settings,
        )
        .map_err(err)?;
        if !check_problem(grid, &asm).ok {
            return Err(err("model is under-constrained — fix the setup first (run Check)"));
        }
        let mut load_set = filasim_core::simp::LoadSet {
            primary_body: Self::opt_body_accel(primary_accel, self.density),
            ..Default::default()
        };
        if !self.load_cases.is_empty() {
            load_set.primary_weight = self.load_cases[0].1;
            for (case_bcs, w, case_accel) in &self.load_cases[1..] {
                let a = assemble(
                    &self.mesh,
                    grid,
                    case_bcs,
                    Self::mass_only_body(*case_accel, self.density),
                    &self.settings,
                )
                .map_err(err)?;
                if !check_problem(grid, &a).ok {
                    return Err(err("a load case is under-constrained — fix the setup first (run Check)"));
                }
                load_set.extra.push((a.problem, *w));
                load_set.extra_body.push(Self::opt_body_accel(*case_accel, self.density));
            }
        }
        let bc_sets: Vec<&[BcSpec]> = if self.load_cases.is_empty() {
            vec![&self.bcs]
        } else {
            self.load_cases.iter().map(|(b, _, _)| b.as_slice()).collect()
        };
        let bc_excl = self.bc_exclusion(grid, &bc_sets)?;
        let excluded_cells = bc_excl.iter().filter(|&&e| e).count();

        let walls: Vec<u32> = match &opts.walls {
            Some(w) if !w.is_empty() => {
                let mut w: Vec<u32> =
                    w.iter().map(|&v| v.clamp(st::WALLS_MIN, st::WALLS_MAX)).collect();
                w.sort_unstable();
                w.dedup();
                w
            }
            _ => st::wall_grid(),
        };
        let densities: Vec<f64> = match &opts.densities {
            Some(d) if !d.is_empty() => {
                let mut d: Vec<f64> =
                    d.iter().map(|&v| v.clamp(st::DENSITY_MIN, st::DENSITY_MAX)).collect();
                d.sort_by(f64::total_cmp);
                d.dedup_by(|a, b| (*a - *b).abs() < 1e-9);
                d
            }
            _ => st::density_grid(),
        };
        let cfg = st::SweepCfg {
            walls: &walls,
            densities: &densities,
            line_width: opts.line_width.clamp(LINE_WIDTH_MM.0, LINE_WIDTH_MM.1),
            layer_height: opts.layer_height.clamp(0.04, 0.6),
            composite_skin: self.composite_skin,
            eval: filasim_core::pipeline::EvalLaw {
                exp: opts.exponent.clamp(1.0, 3.5),
                coeff: opts.coeff.clamp(0.05, 2.0),
            },
            // ≥ SF_CAP would be infeasible by construction (the per-cell factor
            // is capped there), so the band matches the §17 goal's.
            target: opts.sf_target.clamp(1.0, 9.5),
            spec: filasim_core::strength::StrengthSpec {
                measure: filasim_core::strength::SfMeasure::parse(&opts.sf_measure)
                    .unwrap_or(filasim_core::strength::SfMeasure::Both),
                strength: self.strength,
                strength_z: self.strength_z,
                shear_z: self.shear_strength_z_eff(),
            },
            bc_excl: &bc_excl,
            material_density: self.density,
        };
        let full_map = opts.mode.as_deref() == Some("full");
        let total = if full_map {
            walls.len() * densities.len()
        } else {
            // dec. 8's budget: the ceiling probe + one probe at the top density
            // + ≤ 3 bisection steps per wall count. Only a progress denominator.
            walls.len() * 4 + 1
        };
        let measure = filasim_core::strength::SfMeasure::parse(&opts.sf_measure)
            .unwrap_or(filasim_core::strength::SfMeasure::Both);
        let mut sweep =
            st::Sweep::new(grid, levels, &asm.problem, &self.settings, &load_set, cfg);
        let target = opts.sf_target.clamp(1.0, 9.5);
        // The landscape's axes go out FIRST, so the panel can draw the empty
        // grid and fill it in as candidates land instead of showing nothing
        // until the search ends.
        let _ = progress.call1(
            &JsValue::NULL,
            &JsValue::from_str(
                &serde_json::json!({
                    "phase": "begin", "done": 0, "total": total,
                    "walls": walls, "densities": densities, "target": target,
                })
                .to_string(),
            ),
        );
        // Each solved candidate carries its own SAFETY-FACTOR field to the UI —
        // the live preview: you watch the part recolor as the search walks the
        // settings, instead of staring at a spinner. Sampling is the same path
        // `result_field` takes, on this candidate's own displacement + eps.
        let mesh_tris = &self.mesh.tris;
        let smooth = self.smooth_stress;
        let push = |c: &st::Candidate, u: &[f64], eps: &[f32], done: usize| {
            let json = serde_json::json!({
                "phase": "candidate", "done": done, "total": total,
                "wall": c.wall, "wallIndex": c.wall_index,
                "density": c.density, "densityIndex": c.density_index,
                "topBottomLayers": c.top_bottom_layers,
                "sf": c.sf, "massGrams": c.mass_g,
                "feasible": c.feasible(target),
            })
            .to_string();
            let u32f: Vec<f32> = u.iter().map(|&v| v as f32).collect();
            let (_, sm, _, _) = self.criterion_of(grid, &u32f, eps, measure, &bc_excl);
            let field = if smooth {
                let nodal = recover_nodal(grid, &sm);
                sample_nodal_values(mesh_tris, grid, &nodal, &sm)
            } else {
                sample_cell_values(mesh_tris, grid, &sm)
            };
            let _ = progress.call2(
                &JsValue::NULL,
                &JsValue::from_str(&json),
                &js_sys::Float32Array::from(field.as_slice()),
            );
        };

        #[allow(clippy::type_complexity)]
        let (candidates, winner, feasible, best_sf, pruned, ceiling_stop): (
            Vec<st::Candidate>,
            Option<st::Candidate>,
            bool,
            f64,
            Vec<u32>,
            bool,
        ) = if full_map {
            let skip: std::collections::HashSet<(u32, u32)> =
                opts.skip.unwrap_or_default().into_iter().map(|p| (p[0], p[1])).collect();
            let mut out: Vec<st::Candidate> = Vec::new();
            let mut prog = |c: &st::Candidate, u: &[f64], e: &[f32], n: usize| push(c, u, e, n);
            for wi in 0..walls.len() {
                for di in 0..densities.len() {
                    if skip.contains(&(wi as u32, di as u32)) {
                        continue;
                    }
                    st::eval_cell(&mut sweep, &mut out, wi, di, &mut prog).map_err(err)?;
                }
            }
            let best = out
                .iter()
                .filter(|c| c.feasible(target))
                .min_by(|a, b| a.mass_g.total_cmp(&b.mass_g).then(b.sf.total_cmp(&a.sf)))
                .cloned();
            let best_sf = out.iter().map(|c| c.sf).fold(f64::NEG_INFINITY, f64::max);
            let feasible = best.is_some();
            (out, best, feasible, best_sf, Vec::new(), false)
        } else {
            let mut prog = |c: &st::Candidate, u: &[f64], e: &[f32], n: usize| push(c, u, e, n);
            let out = st::search(&mut sweep, &mut prog).map_err(err)?;
            (
                out.evaluated,
                Some(out.winner),
                out.feasible,
                out.best_sf,
                out.pruned_walls,
                out.ceiling_stop,
            )
        };

        let cell_json = |c: &st::Candidate| {
            serde_json::json!({
                "wall": c.wall,
                "wallIndex": c.wall_index,
                "density": c.density,
                "densityIndex": c.density_index,
                "topBottomLayers": c.top_bottom_layers,
                "massGrams": c.mass_g,
                "sf": c.sf,
                "sfPerStep": c.sf_steps,
                "maxDisplacement": c.max_disp,
                "converged": c.converged,
                "feasible": c.feasible(target),
            })
        };
        // Solid mass reference (the 100 % print at the winner's wall count) —
        // what the panel quotes the saving against.
        let solid_mass = winner.as_ref().map(|w| {
            let g = sweep.geometry(w.wall_index);
            g.mass_g(grid, self.density, 1.0)
        });
        // Promote the winner to the LIVE solution: one extra solve buys the
        // user a real result they can select, plot and section — instead of a
        // number they have to take on faith. (The winner is rarely the last
        // candidate the bisection touched, so re-solving is the honest way to
        // get its field back without holding every candidate's ndof vector.)
        let mut worst_json = serde_json::Value::Null;
        let mut raw_min = 0f64;
        let mut riser = serde_json::Value::Null;
        if let Some(w) = winner.as_ref() {
            let (_c, u, eps) = sweep.evaluate_keep(w.wall_index, w.density_index).map_err(err)?;
            let u32f: Vec<f32> = u.iter().map(|&v| v as f32).collect();
            let (_, sm, mask, _) = self.criterion_of(grid, &u32f, &eps, measure, &bc_excl);
            if let Some((p, v)) = Self::worst_scored_cell(grid, &sm, &mask) {
                worst_json = serde_json::json!({"x": p[0], "y": p[1], "z": p[2], "sf": v});
                raw_min = v;
            }
            if let Some((_, r)) = filasim_core::strength::riser_ratio(grid, &sm, &mask) {
                riser = serde_json::json!(r);
            }
            let sol = filasim_core::solve::Solution {
                u: u32f,
                mx: grid.nx + 1,
                my: grid.ny + 1,
                mz: grid.nz + 1,
                h: grid.h,
                origin: grid.origin,
                active: active_nodes(grid),
                iterations: 0,
                rel_residual: 0.0,
                converged: w.converged,
                residuals: Vec::new(),
            };
            self.solution = Some(sol);
            self.solution_eps = Some(eps);
        self.solution_ti = None;
        }
        Ok(serde_json::json!({
            "worst": worst_json,
            "rawMin": raw_min,
            "riserRatio": riser,
            "walls": walls,
            "densities": densities,
            "candidates": candidates.iter().map(cell_json).collect::<Vec<_>>(),
            "winner": winner.as_ref().map(cell_json),
            "feasible": feasible,
            "bestSf": if best_sf.is_finite() { best_sf } else { 0.0 },
            "target": target,
            "sfMeasure": opts.sf_measure,
            "prunedWalls": pruned,
            "ceilingStop": ceiling_stop,
            "solves": sweep.solves(),
            "loadSteps": 1 + load_set.extra.len(),
            "excludedCells": excluded_cells,
            "scoredCells": sweep.scored_cells(),
            "lineWidth": opts.line_width,
            "layerHeight": opts.layer_height,
            "massSolidGrams": solid_mass,
            "fullMap": full_map,
        })
        .to_string())
    }

    /// Volumetric section payload for the CAD-style capped section view: the
    /// recovered NODAL scalar field over the FULL solution grid (void-adjacent
    /// nodes back-filled from valid neighbors so the cap can interpolate right
    /// up to the skin), the padded nodal displacement field (3/node, straight
    /// from the solve — the cap un-deforms its sample point with it in the
    /// exaggerated view), the grid layout, and the interior (solid-cell)
    /// min/max with their cell-center locations — the true field extremes,
    /// which for a skin+infill part often sit INSIDE (perimeter/infill
    /// interface), not on the surface. Kinds as in `result_field`;
    /// displacement kinds ("u"|"ux"|"uy"|"uz") return an EMPTY values array
    /// (the cap shader derives them from `disp` directly) and NaN range.
    /// Returns [values f32 (N|0), disp f32 (3N), meta f64
    /// [mx,my,mz, ox,oy,oz, h, min,max, minx,miny,minz, maxx,maxy,maxz]].
    pub fn section_volume(&self, kind: &str) -> Result<js_sys::Array, JsValue> {
        let sol =
            self.solution.as_ref().ok_or_else(|| err("no solution — run Solve or Optimize"))?;
        let (grid, _, _) = self.solution_grid()?;
        let (mx, my, mz) = (grid.nx + 1, grid.ny + 1, grid.nz + 1);
        let mut meta = [f64::NAN; 15];
        meta[0] = mx as f64;
        meta[1] = my as f64;
        meta[2] = mz as f64;
        meta[3] = grid.origin[0];
        meta[4] = grid.origin[1];
        meta[5] = grid.origin[2];
        meta[6] = grid.h;
        let disp_kind = matches!(kind, "u" | "ux" | "uy" | "uz");
        let values: Vec<f32> = if disp_kind {
            Vec::new()
        } else {
            let cells = self.cell_values(kind)?;
            let (nx, ny) = (grid.nx, grid.ny);
            // Interior extremes over FULL cells only (occupancy ≈ 1, i.e.
            // entirely inside the part). Boundary cut cells are excluded on
            // purpose: their centers can lie OUTSIDE the mesh (the marker
            // would float in air) and with material-stress decoupling their
            // values are the SURFACE story, which the surface plot already
            // tells. The interior story is the full cells — perimeter/infill
            // interface and inward.
            let mut vmin = f32::INFINITY;
            let mut vmax = f32::NEG_INFINITY;
            let (mut cmin, mut cmax) = (0usize, 0usize);
            for (ci, (&v, &s)) in cells.iter().zip(&grid.scale).enumerate() {
                if s < 0.999 {
                    continue;
                }
                if v < vmin {
                    vmin = v;
                    cmin = ci;
                }
                if v > vmax {
                    vmax = v;
                    cmax = ci;
                }
            }
            if vmin.is_finite() {
                let center = |ci: usize| {
                    let (cx, cy, cz) = (ci % nx, (ci / nx) % ny, ci / (nx * ny));
                    [
                        grid.origin[0] + (cx as f64 + 0.5) * grid.h,
                        grid.origin[1] + (cy as f64 + 0.5) * grid.h,
                        grid.origin[2] + (cz as f64 + 0.5) * grid.h,
                    ]
                };
                meta[7] = vmin as f64;
                meta[8] = vmax as f64;
                meta[9..12].copy_from_slice(&center(cmin));
                meta[12..15].copy_from_slice(&center(cmax));
            }
            let mut nodal = recover_nodal(grid, &cells);
            fill_nodal_gaps(&mut nodal, mx, my, mz);
            nodal
        };
        Ok(js_sys::Array::of3(
            &js_sys::Float32Array::from(values.as_slice()),
            &js_sys::Float32Array::from(sol.u.as_slice()),
            &js_sys::Float64Array::from(meta.as_slice()),
        ))
    }

    /// Project 3MF with part + modifiers for the chosen slicer flavor:
    /// "orca" (default), "bambu", or "prusa". The part mesh is the ORIGINAL
    /// import tessellation (display subdivision stays internal); the part
    /// carries the perimeter count the optimization assumed. Bambu Studio
    /// (>= 2.06) renamed the "rectilinear" pattern value to "zig-zag"
    /// (still displayed as Rectilinear), so the bambu flavor maps it —
    /// otherwise every project load pops a "values replaced" dialog.
    /// `thumbnail` are PNG bytes for the plate preview (empty = embedded
    /// placeholder). Only the Orca/Bambu flavor carries a plate thumbnail.
    pub fn export_3mf(&self, slicer: &str, thumbnail: &[u8]) -> Result<Vec<u8>, JsValue> {
        let opt = self.opt.as_ref().ok_or_else(|| err("no optimization result — run optimize first"))?;
        let part = weld(&self.mesh_orig);
        let name = if self.name.is_empty() { "part" } else { &self.name };
        let pattern = opt.solid_pattern.as_deref();
        let thumb = if thumbnail.is_empty() { None } else { Some(thumbnail) };
        // A graded level pinned at 100% slices as solid, and gyroid & friends
        // fill poorly at full density — that modifier alone gets rectilinear
        // (the other levels keep the profile's own sparse pattern).
        Ok(match slicer {
            "prusa" => filasim_core::threemf::export_prusa_3mf(
                name,
                &part,
                &opt.regions,
                opt.base_density,
                opt.perimeters,
                opt.top_bottom_layers,
                pattern,
                Some("rectilinear"),
            ),
            s => export_orca_3mf(
                name,
                &part,
                &opt.regions,
                opt.base_density,
                opt.perimeters,
                opt.top_bottom_layers,
                pattern.map(|p| if s == "bambu" && p == "rectilinear" { "zig-zag" } else { p }),
                Some(if s == "bambu" { "zig-zag" } else { "rectilinear" }),
                thumb,
            ),
        })
    }

    /// Standalone colored 3MF of the active result field, painted into
    /// `steps` discrete bands on the ORIGINAL undeformed surface. The field
    /// `kind` matches `result_field` (the on-screen field); `lo`/`hi` are the
    /// active contour min/max; `colors_json` is a JSON array of `#RRGGBB`
    /// strings (one per band, low value first) the caller sampled from the
    /// contour ramp. Each display triangle is CUT along the field's iso-lines at
    /// the band boundaries (`isoband_cut`), so every emitted sub-triangle lies
    /// wholly inside one band — razor-sharp, watertight transitions instead of
    /// the streaky whole-triangle banding. Each piece is painted with its band's
    /// filament (Bambu/Orca `paint_color`); N filaments in the embedded
    /// `project_settings.config` carry the colors. No infill modifiers.
    pub fn export_color_3mf(
        &self,
        kind: &str,
        lo: f32,
        hi: f32,
        steps: u32,
        colors_json: &str,
        thumbnail: &[u8],
    ) -> Result<Vec<u8>, JsValue> {
        let steps = steps.max(1);
        let colors: Vec<String> =
            serde_json::from_str(colors_json).map_err(|e| err(&e.to_string()))?;
        if colors.len() != steps as usize {
            return Err(err("colors length must equal steps"));
        }
        // Paint the ORIGINAL CAD tessellation (the display mesh is non-watertight
        // — T-junctions from render subdivision — so iso-cutting it cracks). But
        // mesh_orig's CCW soup has huge CAD slivers; iso-cutting those gives crude
        // straight band edges across each big triangle. So first weld it and
        // CONFORMINGLY refine to a fine edge length: watertight AND fine, so the
        // band lines follow the field smoothly. Then sample the field at the
        // refined corners and cut along the iso-lines.
        let welded = weld(&self.mesh_orig);
        let diag = {
            let (mut lo3, mut hi3) = ([f32::INFINITY; 3], [f32::NEG_INFINITY; 3]);
            for v in &welded.vertices {
                for d in 0..3 {
                    lo3[d] = lo3[d].min(v[d]);
                    hi3[d] = hi3[d].max(v[d]);
                }
            }
            ((hi3[0] - lo3[0]).powi(2) + (hi3[1] - lo3[1]).powi(2) + (hi3[2] - lo3[2]).powi(2)).sqrt()
        };
        // Phase 1: conformingly refine everywhere to a coarse-ish edge so the
        // field is well sampled and there are no big triangles. Phase 2:
        // FIELD-ADAPTIVE — refine only edges whose endpoints fall in different
        // bands (i.e. a band seam runs near them) down to a much finer edge, so
        // the iso-cut band lines are smooth exactly where the eye looks, while
        // flat-field interiors stay coarse. Both phases use the SAME conforming
        // red-green machinery (shared edge midpoints) → still watertight.
        let coarse = (diag / 120.0).max(1e-4);
        let fine_edge = (diag / 240.0).max(1e-4);
        let fine2 = fine_edge * fine_edge;
        const MAX_TRIS: usize = 700_000;
        let (mut mesh, met) =
            filasim_core::threemf::subdivide_to_edge_checked(&welded, coarse, MAX_TRIS);
        if !met {
            console_warn("color-3MF: surface too large to refine fully; band edges may coarsen");
        }
        for _ in 0..7 {
            if mesh.triangles.len().saturating_mul(4) >= MAX_TRIS {
                break;
            }
            // Band index of each refined vertex (re-sampled every round so new
            // midpoints get their band; reuses the tested per-corner sampler).
            let mut pts: Vec<f32> = Vec::with_capacity(mesh.vertices.len() * 3);
            for v in &mesh.vertices {
                pts.extend_from_slice(v);
            }
            let vfield = self.field_at_points(kind, &pts)?;
            let band: Vec<u32> = vfield
                .iter()
                .map(|&s| filasim_core::threemf::band_index(lo, hi, steps, s))
                .collect();
            let (next, split) = filasim_core::threemf::subdivide_pass(&mesh, |v, a, b| {
                if band[a as usize] == band[b as usize] {
                    return false; // not on a band seam
                }
                let (p, q) = (v[a as usize], v[b as usize]);
                (p[0] - q[0]).powi(2) + (p[1] - q[1]).powi(2) + (p[2] - q[2]).powi(2) > fine2
            });
            if !split {
                break;
            }
            mesh = next;
        }
        // Per-vertex field on the refined indexed mesh (one value per shared
        // vertex → consistent across edges). Cut along the band iso-lines with
        // shared per-edge crossings: sharp AND exactly watertight bands.
        let mut pts: Vec<f32> = Vec::with_capacity(mesh.vertices.len() * 3);
        for v in &mesh.vertices {
            pts.extend_from_slice(v);
        }
        let vscalars = self.field_at_points(kind, &pts)?;
        let (cut_pos, cut_band) = filasim_core::threemf::isoband_cut_indexed(
            &mesh.vertices,
            &mesh.triangles,
            &vscalars,
            lo,
            hi,
            steps,
        );
        let name = if self.name.is_empty() { "part" } else { &self.name };
        let thumb = if thumbnail.is_empty() { None } else { Some(thumbnail) };
        Ok(filasim_core::threemf::export_color_3mf(name, &cut_pos, &cut_band, &colors, thumb))
    }

    /// Per-corner scalar field (3 values/triangle) sampled at an arbitrary
    /// surface `tris` (9 floats/tri). Mirrors `result_field` but on a supplied
    /// mesh: displacement kinds come from the nodal displacement (the viewer
    /// colors these client-side), all others from the per-cell engine field
    /// (recovered to nodes + interpolated when `smooth_stress` is on).
    fn field_on_tris(&self, kind: &str, tris: &[[f32; 9]]) -> Result<Vec<f32>, JsValue> {
        let disp_comp = match kind {
            "u" => Some(-1i32),
            "ux" => Some(0),
            "uy" => Some(1),
            "uz" => Some(2),
            _ => None,
        };
        if let Some(comp) = disp_comp {
            let sol =
                self.solution.as_ref().ok_or_else(|| err("no solution — run Solve or Optimize"))?;
            let mut f = Vec::with_capacity(tris.len() * 3);
            for t in tris {
                for v in 0..3 {
                    let p = [t[3 * v] as f64, t[3 * v + 1] as f64, t[3 * v + 2] as f64];
                    let u = sol.sample_displacement(p);
                    let val = if comp < 0 {
                        (u[0] * u[0] + u[1] * u[1] + u[2] * u[2]).sqrt() as f32
                    } else {
                        u[comp as usize] as f32
                    };
                    f.push(val);
                }
            }
            return Ok(f);
        }
        let cells = self.cell_values(kind)?;
        let (grid, _) = self.grid.as_ref().ok_or_else(|| err("no grid"))?;
        if self.smooth_stress {
            let nodal = recover_nodal(grid, &cells);
            Ok(sample_nodal_values(tris, grid, &nodal, &cells))
        } else {
            Ok(sample_cell_values(tris, grid, &cells))
        }
    }

    /// The field scalar at each xyz point (3 floats/point). Reuses the tested
    /// per-corner sampler (`field_on_tris`) by packing points into dummy
    /// triangles — each corner is sampled independently, so the grouping is
    /// irrelevant. Used by the color-3MF field-adaptive refinement to band each
    /// refined vertex.
    fn field_at_points(&self, kind: &str, points: &[f32]) -> Result<Vec<f32>, JsValue> {
        let n = points.len() / 3;
        if n == 0 {
            return Ok(Vec::new());
        }
        let mut padded = points.to_vec();
        // Pad to a whole number of 3-corner triangles.
        while (padded.len() / 3) % 3 != 0 {
            padded.extend_from_slice(&[0.0, 0.0, 0.0]);
        }
        let tris: Vec<[f32; 9]> = padded
            .chunks_exact(9)
            .map(|c| {
                let mut t = [0.0f32; 9];
                t.copy_from_slice(c);
                t
            })
            .collect();
        let mut vals = self.field_on_tris(kind, &tris)?;
        vals.truncate(n);
        Ok(vals)
    }

    /// Voxel mesh for the Mesh view, optionally cut by a plane: cells whose
    /// CENTER satisfies n·c + constant < 0 are dropped entirely, exposing the
    /// interior cells (voxel-true section — skin thickness inspectable)
    /// instead of a planar cut. Returns [positions f32 (9/tri),
    /// density f32 (3/tri, the cell's relative material density in [0,1]:
    /// skin = 1, interior = its infill ratio — the OPTIMIZED per-cell
    /// density when an optimization result exists, else `infill_pct` —
    /// composite surface cells blend the two by their wall fraction),
    /// edges f32].
    pub fn voxel_mesh_cut(
        &mut self,
        cut: bool,
        nx: f64,
        ny: f64,
        nz: f64,
        constant: f64,
        wall_mm: f64,
        top_bottom_mm: f64,
        infill_pct: f64,
    ) -> Result<js_sys::Array, JsValue> {
        self.ensure_grid()?;
        let (grid, _) = self.grid.as_ref().unwrap();
        let tb = top_bottom_mm.clamp(0.0, 5.0);
        let split = filasim_core::simp::classify_cells(
            grid,
            wall_mm.clamp(WALL_MM.0, WALL_MM.1),
            tb,
            tb,
            self.composite_skin,
        );
        let uniform = (infill_pct / 100.0).clamp(0.0, 1.0);
        let opt_density = self.opt.as_ref().map(|o| &o.cell_density);
        // Element density = occupancy × (wall fraction + infill share): a
        // cut boundary cell shows its actual inside share, not 100%.
        let mut density_of_cell = vec![0f32; grid.cell_count()];
        for &c in &split.skin {
            density_of_cell[c as usize] = grid.scale[c as usize];
        }
        for (k, &c) in split.design.iter().enumerate() {
            let x = opt_density
                .and_then(|m| m.get(&c).copied())
                .unwrap_or(uniform);
            let f = split.skin_frac[k] as f64;
            density_of_cell[c as usize] =
                (grid.scale[c as usize] as f64 * (f + (1.0 - f) * x)) as f32;
        }
        let (gnx, gny) = (grid.nx, grid.ny);
        let (h, o) = (grid.h, grid.origin);
        let keep = move |ci: usize| -> bool {
            if !cut {
                return true;
            }
            let cx = ci % gnx;
            let cy = (ci / gnx) % gny;
            let cz = ci / (gnx * gny);
            // Match three.js clipping: keep where distance = n·p + c ≥ 0.
            let d = nx * (o[0] + (cx as f64 + 0.5) * h)
                + ny * (o[1] + (cy as f64 + 0.5) * h)
                + nz * (o[2] + (cz as f64 + 0.5) * h)
                + constant;
            d >= 0.0
        };
        let (tris, edges, cell_of_tri) = grid.surface_mesh_where(&keep);
        let mut density = Vec::with_capacity(cell_of_tri.len() * 3);
        for &c in &cell_of_tri {
            let d = density_of_cell[c as usize];
            density.extend_from_slice(&[d, d, d]);
        }
        Ok(js_sys::Array::of3(
            &js_sys::Float32Array::from(tris.as_slice()),
            &js_sys::Float32Array::from(density.as_slice()),
            &js_sys::Float32Array::from(edges.as_slice()),
        ))
    }

    /// Inherent-strain preview on the analysis grid: the voxel hull of solid
    /// cells UP TO build layer `layer_max` (exclusive in Z), with a per-vertex
    /// scalar = the per-element inherent-strain SOURCE strength,
    /// `eps_cell · |σ₀_in-plane|` (MPa) where σ₀ = D:ε₀ is the eigenstress of the
    /// uniform shrink `[εxy, εxy, εz]`. Because the eigenstrain is uniform, the
    /// per-cell variation is the density (skin = full, infill = its ratio) — so
    /// this doubles as a layer-by-layer view of WHERE and HOW STRONGLY the build
    /// sim pulls. Returns `[hull f32 (9/tri), normValue f32 (3/tri, 0..1 for the
    /// ramp), edges f32, maxValueMPa f64, nz u32]`.
    pub fn inherent_strain_voxels(
        &mut self,
        layer_max: u32,
        shrink_xy: f64,
        shrink_z: f64,
    ) -> Result<js_sys::Array, JsValue> {
        self.ensure_grid()?;
        let (grid, _) = self.grid.as_ref().unwrap();
        let (gnx, gny, gnz) = (grid.nx, grid.ny, grid.nz);
        // Unit in-plane eigenstress |λ·tr(ε₀) + 2μ·εxy| at full modulus (E=e0);
        // density then scales it per cell. exy/ez are negative (shrink) — sign
        // doesn't matter for the magnitude shown.
        let (e0, nu) = (self.settings.e0, self.settings.nu);
        let lam = e0 * nu / ((1.0 + nu) * (1.0 - 2.0 * nu));
        let mu = e0 / (2.0 * (1.0 + nu));
        let tr = 2.0 * shrink_xy + shrink_z;
        let s0_unit = (lam * tr + 2.0 * mu * shrink_xy).abs() as f32;
        // Per-cell density (occupancy × infill): the optimized field when present,
        // else full (a solid part has a uniform source).
        let opt_density = self.opt.as_ref().map(|o| &o.cell_density);
        let mut value = vec![0f32; grid.cell_count()];
        let mut maxv = 0f32;
        for c in 0..grid.cell_count() {
            let occ = grid.scale[c];
            if occ <= 0.0 {
                continue;
            }
            let infill = opt_density.and_then(|m| m.get(&(c as u32)).copied()).unwrap_or(1.0) as f32;
            let v = occ * infill * s0_unit;
            value[c] = v;
            maxv = maxv.max(v);
        }
        let lmax = layer_max.min(gnz as u32) as usize;
        let keep = move |ci: usize| -> bool {
            let cz = ci / (gnx * gny);
            cz < lmax
        };
        let (tris, edges, cell_of_tri) = grid.surface_mesh_where(&keep);
        let inv = if maxv > 0.0 { 1.0 / maxv } else { 0.0 };
        let mut norm = Vec::with_capacity(cell_of_tri.len() * 3);
        for &c in &cell_of_tri {
            let v = value[c as usize] * inv;
            norm.extend_from_slice(&[v, v, v]);
        }
        let arr = js_sys::Array::new();
        arr.push(&js_sys::Float32Array::from(tris.as_slice()));
        arr.push(&js_sys::Float32Array::from(norm.as_slice()));
        arr.push(&js_sys::Float32Array::from(edges.as_slice()));
        arr.push(&JsValue::from_f64(maxv as f64));
        arr.push(&JsValue::from_f64(gnz as f64));
        Ok(arr)
    }

    /// Exposed-face hull of the analysis voxel grid (triangle soup, xyz f32).
    pub fn voxel_hull(&mut self) -> Result<Vec<f32>, JsValue> {
        self.ensure_grid()?;
        let (grid, _) = self.grid.as_ref().unwrap();
        Ok(grid.surface_mesh().0)
    }

    /// Deduplicated cell-edge segments of the hull (pairs of xyz f32 points).
    pub fn voxel_edges(&mut self) -> Result<Vec<f32>, JsValue> {
        self.ensure_grid()?;
        let (grid, _) = self.grid.as_ref().unwrap();
        Ok(grid.surface_mesh().1)
    }

    /// Zip of one binary STL per modifier region.
    pub fn export_stls(&self) -> Result<Vec<u8>, JsValue> {
        let opt = self.opt.as_ref().ok_or_else(|| err("no optimization result — run optimize first"))?;
        Ok(export_stl_zip(&opt.regions))
    }

    /// SOLID topology mode: the single optimized body as one binary STL (the
    /// regions hold exactly one kept-material mesh). Re-sliceable / re-CAD-able.
    pub fn export_solid_stl(&self) -> Result<Vec<u8>, JsValue> {
        Ok(self.solid_body_mesh()?.to_stl_binary())
    }

    /// Slicer project 3MF with NO modifier volumes — just the part, placed on
    /// the plate in the orientation the analysis ran in and carrying the walls,
    /// shells and infill the analysis assumed. This is the hand-off for the runs
    /// that have no modifier geometry to ship: a plain as-printed analysis, and
    /// Part Topo (`optimized` swaps the imported part for the kept-material
    /// body). Same flavors as `export_3mf`; `base_density` is a fraction.
    pub fn export_positioned_3mf(
        &self,
        slicer: &str,
        thumbnail: &[u8],
        base_density: f64,
        wall_loops: u32,
        top_bottom_layers: u32,
        optimized: bool,
    ) -> Result<Vec<u8>, JsValue> {
        let part = if optimized { weld(&self.solid_body_mesh()?) } else { weld(&self.mesh_orig) };
        let name = if self.name.is_empty() { "part" } else { &self.name };
        let thumb = if thumbnail.is_empty() { None } else { Some(thumbnail) };
        // A body meant to print solid must not slice as gyroid & friends (they
        // fill poorly at 100%); below that the user's own profile pattern stays
        // in charge. Bambu Studio renamed the value — see `export_3mf`.
        let pattern = (base_density >= 0.999)
            .then(|| if slicer == "bambu" { "zig-zag" } else { "rectilinear" });
        Ok(match slicer {
            "prusa" => filasim_core::threemf::export_prusa_3mf(
                name,
                &part,
                &[],
                base_density,
                wall_loops,
                top_bottom_layers,
                pattern.map(|_| "rectilinear"),
                None,
            ),
            _ => export_orca_3mf(
                name,
                &part,
                &[],
                base_density,
                wall_loops,
                top_bottom_layers,
                pattern,
                None,
                thumb,
            ),
        })
    }

    /// The single kept-material body of a SOLID (Part Topo) optimization.
    fn solid_body_mesh(&self) -> Result<TriMesh, JsValue> {
        let opt = self.opt.as_ref().ok_or_else(|| err("no optimization result — run optimize first"))?;
        let r = opt.regions.first().ok_or_else(|| err("no optimized shape"))?;
        let mut tris: Vec<[f32; 9]> = Vec::with_capacity(r.indices.len() / 3);
        for f in r.indices.chunks_exact(3) {
            let v = |i: u32| {
                let o = (i as usize) * 3;
                [r.positions[o], r.positions[o + 1], r.positions[o + 2]]
            };
            let (a, b, c) = (v(f[0]), v(f[1]), v(f[2]));
            tris.push([a[0], a[1], a[2], b[0], b[1], b[2], c[0], c[1], c[2]]);
        }
        Ok(TriMesh::from_triangles(tris))
    }
}

/// Sample a per-cell density field at arbitrary points (xyz triples),
/// searching outward for the nearest design cell; skin counts as solid.
fn sample_points_static(
    points: &[f32],
    grid: &VoxelGrid,
    field: &std::collections::HashMap<u32, f64>,
) -> Vec<f32> {
    let (nx, ny, nz) = (grid.nx, grid.ny, grid.nz);
    let h = grid.h;
    let cell_at = |p: [f64; 3]| -> Option<usize> {
        let cx = ((p[0] - grid.origin[0]) / h).floor() as i64;
        let cy = ((p[1] - grid.origin[1]) / h).floor() as i64;
        let cz = ((p[2] - grid.origin[2]) / h).floor() as i64;
        if cx < 0 || cy < 0 || cz < 0 || cx >= nx as i64 || cy >= ny as i64 || cz >= nz as i64 {
            return None;
        }
        Some(((cz as usize) * ny + cy as usize) * nx + cx as usize)
    };
    let mut out = Vec::with_capacity(points.len() / 3);
    for v in points.chunks_exact(3) {
        let p = [v[0] as f64, v[1] as f64, v[2] as f64];
        let mut val = 1.0f64;
        let mut found = false;
        'search: for r in 0..3i64 {
            for dz in -r..=r {
                for dy in -r..=r {
                    for dx in -r..=r {
                        let q = [p[0] + dx as f64 * h, p[1] + dy as f64 * h, p[2] + dz as f64 * h];
                        if let Some(ci) = cell_at(q) {
                            if let Some(&x) = field.get(&(ci as u32)) {
                                val = x;
                                found = true;
                                break 'search;
                            }
                            if !found && grid.scale[ci] > 0.0 {
                                found = true;
                                val = 1.0; // skin
                            }
                        }
                    }
                }
            }
            if found {
                break;
            }
        }
        out.push(val as f32);
    }
    out
}

/// Sample a per-cell scalar (dense Vec over the padded grid; valid where
/// grid.scale > 0) at every soup vertex — nearest solid cell wins.
fn sample_cell_values(tris: &[[f32; 9]], grid: &VoxelGrid, values: &[f32]) -> Vec<f32> {
    let (nx, ny, nz) = (grid.nx, grid.ny, grid.nz);
    let h = grid.h;
    let cell_at = |p: [f64; 3]| -> Option<usize> {
        let cx = ((p[0] - grid.origin[0]) / h).floor() as i64;
        let cy = ((p[1] - grid.origin[1]) / h).floor() as i64;
        let cz = ((p[2] - grid.origin[2]) / h).floor() as i64;
        if cx < 0 || cy < 0 || cz < 0 || cx >= nx as i64 || cy >= ny as i64 || cz >= nz as i64 {
            return None;
        }
        Some(((cz as usize) * ny + cy as usize) * nx + cx as usize)
    };
    let mut out = Vec::with_capacity(tris.len() * 3);
    for t in tris {
        for v in 0..3 {
            let p = [t[3 * v] as f64, t[3 * v + 1] as f64, t[3 * v + 2] as f64];
            let mut val = 0.0f32;
            'search: for r in 0..3i64 {
                for dz in -r..=r {
                    for dy in -r..=r {
                        for dx in -r..=r {
                            let q = [
                                p[0] + dx as f64 * h,
                                p[1] + dy as f64 * h,
                                p[2] + dz as f64 * h,
                            ];
                            if let Some(ci) = cell_at(q) {
                                if grid.scale[ci] > 0.0 {
                                    val = values[ci];
                                    break 'search;
                                }
                            }
                        }
                    }
                }
            }
            out.push(val);
        }
    }
    out
}

/// Sample a recovered NODAL field (NaN = no adjacent solid cell) at every
/// soup vertex by trilinear interpolation in the containing cell, weights
/// renormalized over the valid nodes — this evaluates the field AT the true
/// surface point instead of copying the nearest boundary cell. Falls back to
/// nearest-cell sampling for the rare vertex whose cell corners are all void.
fn sample_nodal_values(
    tris: &[[f32; 9]],
    grid: &VoxelGrid,
    nodal: &[f32],
    cells: &[f32],
) -> Vec<f32> {
    let (nx, ny, nz) = (grid.nx, grid.ny, grid.nz);
    let (mx, my) = (nx + 1, ny + 1);
    let h = grid.h;
    let o = grid.origin;
    let mut out = Vec::with_capacity(tris.len() * 3);
    let mut fallback: Vec<usize> = Vec::new();
    for (ti, t) in tris.iter().enumerate() {
        for v in 0..3 {
            let p = [t[3 * v] as f64, t[3 * v + 1] as f64, t[3 * v + 2] as f64];
            // Containing cell, clamped into the grid.
            let f = |d: usize| ((p[d] - o[d]) / h).clamp(0.0, [nx, ny, nz][d] as f64 - 1e-9);
            let (fx, fy, fz) = (f(0), f(1), f(2));
            let (cx, cy, cz) = (fx.floor() as usize, fy.floor() as usize, fz.floor() as usize);
            let (tx, ty, tz) = (fx - cx as f64, fy - cy as f64, fz - cz as f64);
            let mut val = 0f64;
            let mut wsum = 0f64;
            for oz in 0..2 {
                for oy in 0..2 {
                    for ox in 0..2 {
                        let nv =
                            nodal[((cz + oz) * my + (cy + oy)) * mx + (cx + ox)];
                        if nv.is_nan() {
                            continue;
                        }
                        let w = (if ox == 1 { tx } else { 1.0 - tx })
                            * (if oy == 1 { ty } else { 1.0 - ty })
                            * (if oz == 1 { tz } else { 1.0 - tz });
                        val += w * nv as f64;
                        wsum += w;
                    }
                }
            }
            if wsum > 1e-9 {
                out.push((val / wsum) as f32);
            } else {
                out.push(0.0);
                fallback.push(ti * 3 + v);
            }
        }
    }
    if !fallback.is_empty() {
        let near = sample_cell_values(tris, grid, cells);
        for i in fallback {
            out[i] = near[i];
        }
    }
    out
}

/// Back-fill NaN nodes (no adjacent solid cell — see `recover_nodal`) with
/// the mean of their valid 6-neighbors, two passes: the section cap samples
/// the field wherever the SMOOTH surface is solid, which can overhang the
/// voxelization by a node or two. Remaining deep-void NaNs become 0 (never
/// sampled — no cross-section pixel is that far from a solid cell).
fn fill_nodal_gaps(nodal: &mut [f32], mx: usize, my: usize, mz: usize) {
    for _ in 0..2 {
        let src = nodal.to_vec();
        let mut changed = false;
        for z in 0..mz {
            for y in 0..my {
                for x in 0..mx {
                    let i = (z * my + y) * mx + x;
                    if !src[i].is_nan() {
                        continue;
                    }
                    let mut s = 0f32;
                    let mut n = 0u32;
                    let mut add = |j: usize| {
                        if !src[j].is_nan() {
                            s += src[j];
                            n += 1;
                        }
                    };
                    if x > 0 {
                        add(i - 1);
                    }
                    if x + 1 < mx {
                        add(i + 1);
                    }
                    if y > 0 {
                        add(i - mx);
                    }
                    if y + 1 < my {
                        add(i + mx);
                    }
                    if z > 0 {
                        add(i - mx * my);
                    }
                    if z + 1 < mz {
                        add(i + mx * my);
                    }
                    drop(add);
                    if n > 0 {
                        nodal[i] = s / n as f32;
                        changed = true;
                    }
                }
            }
        }
        if !changed {
            break;
        }
    }
    for v in nodal.iter_mut() {
        if v.is_nan() {
            *v = 0.0;
        }
    }
}

/// Clip a triangle soup to an axis-aligned box, returning the pieces still
/// inside as triangles (DESIGN §27 — the part surface a refinement covers).
///
/// Sutherland–Hodgman against the six half-spaces, then a triangle fan over the
/// surviving convex polygon. Every output vertex is either an original vertex or
/// a point on an original edge, so the clipped surface lies exactly on the CAD
/// surface — no shrinking, no gaps against the geometry it is drawn over.
fn clip_tris_to_box(tris: &[[f32; 9]], lo: [f64; 3], hi: [f64; 3], eps: f64) -> Vec<[f32; 9]> {
    clip_tris_to_box_parents(tris, lo, hi, eps).0
}

/// [`clip_tris_to_box`] that also reports, per output triangle, which INPUT
/// triangle it came from.
///
/// The surface-shell read-back needs both halves: the stress is computed on the
/// whole original triangles (clipping a good CAD mesh against a box makes
/// slivers, and a sliver's constant-strain gradient is noise — `surfshell`
/// drops them outright), while the picture has to stop at the box face. The
/// parent map is what lets one triangle's reading paint its own fragments.
/// Barycentric weights of `q` (on or near the plane of `t`) in triangle `t`,
/// clamped to the triangle — exact for a vertex of `t`.
fn barycentric(t: &[f32; 9], q: [f64; 3]) -> [f64; 3] {
    let v = |k: usize| [t[3 * k] as f64, t[3 * k + 1] as f64, t[3 * k + 2] as f64];
    let (a, b, c) = (v(0), v(1), v(2));
    let sub = |x: [f64; 3], y: [f64; 3]| [x[0] - y[0], x[1] - y[1], x[2] - y[2]];
    let dot = |x: [f64; 3], y: [f64; 3]| x[0] * y[0] + x[1] * y[1] + x[2] * y[2];
    let (e0, e1, e2) = (sub(b, a), sub(c, a), sub(q, a));
    let (d00, d01, d11, d20, d21) = (dot(e0, e0), dot(e0, e1), dot(e1, e1), dot(e2, e0), dot(e2, e1));
    let den = d00 * d11 - d01 * d01;
    if den.abs() < 1e-30 {
        return [1.0 / 3.0; 3];
    }
    let wv = ((d11 * d20 - d01 * d21) / den).clamp(0.0, 1.0);
    let ww = ((d00 * d21 - d01 * d20) / den).clamp(0.0, 1.0 - wv);
    [1.0 - wv - ww, wv, ww]
}

fn clip_tris_to_box_parents(
    tris: &[[f32; 9]],
    lo: [f64; 3],
    hi: [f64; 3],
    eps: f64,
) -> (Vec<[f32; 9]>, Vec<u32>) {
    let (lo, hi) = ([lo[0] - eps, lo[1] - eps, lo[2] - eps], [hi[0] + eps, hi[1] + eps, hi[2] + eps]);
    let mut out = Vec::new();
    let mut parent: Vec<u32> = Vec::new();
    let mut poly: Vec<[f64; 3]> = Vec::with_capacity(16);
    let mut next: Vec<[f64; 3]> = Vec::with_capacity(16);
    for (ti, t) in tris.iter().enumerate() {
        // Reject on the bounding box first — the overwhelming majority of a
        // part's triangles are nowhere near the box.
        let mut tlo = [f64::MAX; 3];
        let mut thi = [f64::MIN; 3];
        for v in 0..3 {
            for d in 0..3 {
                let c = t[3 * v + d] as f64;
                tlo[d] = tlo[d].min(c);
                thi[d] = thi[d].max(c);
            }
        }
        if (0..3).any(|d| thi[d] < lo[d] || tlo[d] > hi[d]) {
            continue;
        }
        // Wholly inside: keep it verbatim (the common case, and exact).
        if (0..3).all(|d| tlo[d] >= lo[d] && thi[d] <= hi[d]) {
            out.push(*t);
            parent.push(ti as u32);
            continue;
        }
        poly.clear();
        for v in 0..3 {
            poly.push([t[3 * v] as f64, t[3 * v + 1] as f64, t[3 * v + 2] as f64]);
        }
        for d in 0..3 {
            for upper in [false, true] {
                // Signed distance, positive inside the half-space.
                let side = |p: &[f64; 3]| if upper { hi[d] - p[d] } else { p[d] - lo[d] };
                next.clear();
                for i in 0..poly.len() {
                    let (a, b) = (poly[i], poly[(i + 1) % poly.len()]);
                    let (sa, sb) = (side(&a), side(&b));
                    if sa >= 0.0 {
                        next.push(a);
                    }
                    if (sa >= 0.0) != (sb >= 0.0) {
                        let f = sa / (sa - sb);
                        next.push([
                            a[0] + f * (b[0] - a[0]),
                            a[1] + f * (b[1] - a[1]),
                            a[2] + f * (b[2] - a[2]),
                        ]);
                    }
                }
                std::mem::swap(&mut poly, &mut next);
                if poly.len() < 3 {
                    break;
                }
            }
            if poly.len() < 3 {
                break;
            }
        }
        for i in 1..poly.len().saturating_sub(1) {
            let (a, b, c) = (poly[0], poly[i], poly[i + 1]);
            out.push([
                a[0] as f32, a[1] as f32, a[2] as f32,
                b[0] as f32, b[1] as f32, b[2] as f32,
                c[0] as f32, c[1] as f32, c[2] as f32,
            ]);
            parent.push(ti as u32);
        }
    }
    (out, parent)
}

/// Nodal displacement for xyz points that lie ON grid nodes (voxel hull
/// vertices and cell-edge endpoints) — exact lookup, no interpolation.
fn node_displacements(points: &[f32], grid: &VoxelGrid, sol: &Solution) -> Vec<f32> {
    let h = grid.h;
    let o = grid.origin;
    let mut out = Vec::with_capacity(points.len());
    for p in points.chunks_exact(3) {
        let x = (((p[0] as f64 - o[0]) / h).round() as usize).min(sol.mx - 1);
        let y = (((p[1] as f64 - o[1]) / h).round() as usize).min(sol.my - 1);
        let z = (((p[2] as f64 - o[2]) / h).round() as usize).min(sol.mz - 1);
        let n = (z * sol.my + y) * sol.mx + x;
        out.extend_from_slice(&sol.u[3 * n..3 * n + 3]);
    }
    out
}

/// Free-function clone of sample_cell_field for use inside the progress
/// closure (no &self available there).
fn sample_field_static(
    tris: &[[f32; 9]],
    grid: &VoxelGrid,
    field: &std::collections::HashMap<u32, f64>,
) -> Vec<f32> {
    let (nx, ny, nz) = (grid.nx, grid.ny, grid.nz);
    let h = grid.h;
    let cell_at = |p: [f64; 3]| -> Option<usize> {
        let cx = ((p[0] - grid.origin[0]) / h).floor() as i64;
        let cy = ((p[1] - grid.origin[1]) / h).floor() as i64;
        let cz = ((p[2] - grid.origin[2]) / h).floor() as i64;
        if cx < 0 || cy < 0 || cz < 0 || cx >= nx as i64 || cy >= ny as i64 || cz >= nz as i64 {
            return None;
        }
        Some(((cz as usize) * ny + cy as usize) * nx + cx as usize)
    };
    let mut out = Vec::with_capacity(tris.len() * 3);
    for t in tris {
        for v in 0..3 {
            let p = [t[3 * v] as f64, t[3 * v + 1] as f64, t[3 * v + 2] as f64];
            let mut val = 1.0f64;
            let mut found = false;
            'search: for r in 0..3i64 {
                for dz in -r..=r {
                    for dy in -r..=r {
                        for dx in -r..=r {
                            let q =
                                [p[0] + dx as f64 * h, p[1] + dy as f64 * h, p[2] + dz as f64 * h];
                            if let Some(ci) = cell_at(q) {
                                if let Some(&x) = field.get(&(ci as u32)) {
                                    val = x;
                                    found = true;
                                    break 'search;
                                }
                                if !found && grid.scale[ci] > 0.0 {
                                    found = true;
                                    val = 1.0;
                                }
                            }
                        }
                    }
                }
                if found {
                    break;
                }
            }
            out.push(val as f32);
        }
    }
    out
}

// ---- Phase-1 raw benchmark exports (used by wasm-bench.js via raw cargo build) ----

use filasim_core::mesh::primitives;
use filasim_core::{solve_static, BoxRegion, StaticProblem};

#[no_mangle]
pub extern "C" fn bench_voxelize(h: f64) -> u32 {
    let sph = primitives::sphere([0.0; 3], 25.0, 128, 64);
    let grid = VoxelGrid::voxelize(&sph, h);
    grid.solid_count() as u32
}

/// SPARSE THIN-SHELL solve — the real-part worst case, and the only benchmark
/// shape that exercises what a solid box cannot: a mostly-DEAD node grid (a
/// hollow box is ~20 % live, like a 3DBenchy) and a wall too thin for the
/// hierarchy to coarsen through. Returns the max nodal displacement (mm), which
/// pins the result while the timing is taken outside.
#[no_mangle]
pub extern "C" fn bench_solve_shell(nx: u32, ny: u32, nz: u32, wall: u32, h: f64) -> f64 {
    let (nx, ny, nz, wall) = (nx as usize, ny as usize, nz as usize, wall as usize);
    let (e0, nu) = (2000.0f64, 0.3f64);
    let mut grid = VoxelGrid::solid_box(nx, ny, nz, h);
    for cz in 0..nz {
        for cy in 0..ny {
            for cx in 0..nx {
                let inside = cx >= wall
                    && cy >= wall
                    && cz >= wall
                    && cx + wall < nx
                    && cy + wall < ny
                    && cz + wall < nz;
                if inside {
                    grid.scale[(cz * ny + cy) * nx + cx] = 0.0;
                }
            }
        }
    }
    let (bdim, hdim) = (ny as f64 * h, nz as f64 * h);
    let problem = StaticProblem {
        grid,
        fixed: vec![BoxRegion::new([-0.1, -1.0, -1.0], [0.1, bdim + 1.0, hdim + 1.0])],
        loads: vec![(
            BoxRegion::new(
                [nx as f64 * h - 0.1 * h, -1.0, -1.0],
                [nx as f64 * h + h, bdim + 1.0, hdim + 1.0],
            ),
            [0.0, 0.0, -10.0],
        )],
        settings: SolveSettings { e0, nu, tol: 1e-5, max_iter: 3000, ..Default::default() },
    };
    match solve_static(&problem) {
        Ok(s) => s.max_displacement(),
        Err(_) => -1.0,
    }
}

#[no_mangle]
pub extern "C" fn bench_solve(nx: u32, ny: u32, nz: u32, h: f64) -> f64 {
    let (nx, ny, nz) = (nx as usize, ny as usize, nz as usize);
    let (e0, nu, f) = (2000.0f64, 0.3f64, -10.0f64);
    let (l, bdim, hdim) = (nx as f64 * h, ny as f64 * h, nz as f64 * h);
    let grid = VoxelGrid::solid_box(nx, ny, nz, h);
    let problem = StaticProblem {
        grid,
        fixed: vec![BoxRegion::new([-0.1, -1.0, -1.0], [0.1, bdim + 1.0, hdim + 1.0])],
        loads: vec![(
            BoxRegion::new([l - 0.1 * h, -1.0, -1.0], [l + h, bdim + 1.0, hdim + 1.0]),
            [0.0, 0.0, f],
        )],
        settings: SolveSettings { e0, nu, tol: 1e-5, max_iter: 300, ..Default::default() },
    };
    let sol = match solve_static(&problem) {
        Ok(s) => s,
        Err(_) => return -1.0,
    };
    let tip = match sol.mean_displacement(&BoxRegion::new(
        [l - 0.1 * h, -1.0, -1.0],
        [l + h, bdim + 1.0, hdim + 1.0],
    )) {
        Some(t) => t,
        None => return -2.0,
    };
    let inertia = bdim * hdim.powi(3) / 12.0;
    let area = bdim * hdim;
    let g = e0 / (2.0 * (1.0 + nu));
    let kappa = 10.0 * (1.0 + nu) / (12.0 + 11.0 * nu);
    let exact = f * l.powi(3) / (3.0 * e0 * inertia) + f * l / (kappa * g * area);
    tip[2] / exact
}

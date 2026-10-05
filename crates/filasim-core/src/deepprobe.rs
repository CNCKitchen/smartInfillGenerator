// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 Stefan Hermann (CNC Kitchen) <stefan@cnckitchen.com>

//! **Deep probe** — the §27 box read by A1eq surface recovery, with a
//! resolution gate and one nested box (DESIGN §28).
//!
//! The §27 box's raw scored-cell max reads −1 … +47 % against Ansys and exact
//! references (stressbench §11–§13). A1eq ([`crate::surfrecover`]) reads the
//! same box within −4.4 … +5.9 % on shafts, hook and T12, but under-reads a
//! tight notch until the feature radius spans about 10 box cells (−9.8 % at
//! 4 cells on a 0.5 mm groove). So:
//!
//! 1. solve today's box ([`submodel::refine`]);
//! 2. read A1eq at every corner of the box's scored surface triangles; the
//!    headline is their extreme;
//! 3. **gate**: A1eq's own edge-aware curvature radius at the headline corner,
//!    in box cells. Under [`GATE_CELLS`] → one nested refine-4 box around that
//!    corner, fitted inside the first box's artificial cuts and driven by the
//!    first box's solution; read it the same way.
//!
//! Solid results only (§28 dec. 1): A1eq assumes one homogeneous isotropic
//! material inside its fitting patch.
//!
//! The box can be voxelized and read on a DIFFERENT tessellation of the same
//! part than the global solve used (§28 dec. 8–9: faces re-tessellated so the
//! facets are no longer than a box cell). [`retess_request`] prices that
//! re-tessellation before anything is solved; [`map_bcs_by_face`] carries the
//! BCs over to it.

use crate::attach::BcSpec;
use crate::mesh::TriMesh;
use crate::solve::active_nodes;
use crate::strength::{sf_from_stress, StrengthSpec};
use crate::submodel::{self, BoxPlan, RefineError, RefineRequest, RefineRun, DRIVEN_EXCL_CELLS};
use crate::surfrecover::{self, Corner, Lattice, Params, Recovery, Surface};

/// §28 dec. 4: refine again below this many box cells per feature radius.
/// Pre-registered before validation (stressbench §10: A1u ±2 % at 10 c/r,
/// −4 … −9 % at 5).
pub const GATE_CELLS: f64 = 10.0;

/// §28 dec. 5: the nested box — refine factor, half-width in FIRST-box cells,
/// and its clearance from the first box's artificial cut faces.
pub const NEST_REFINE: usize = 4;
pub const NEST_HALF: usize = 8;
pub const NEST_CLEAR: usize = DRIVEN_EXCL_CELLS + 1;

/// Scored triangles keep this many DRIVER cells clear of every artificial
/// cut face (the bench's rule; the shell mode's too).
pub const SCORE_MARGIN_DRIVER_CELLS: f64 = 2.0;

/// §28 dec. 8: the finest normal deviation a re-tessellation asks for.
pub const RETESS_MIN_DEG: f64 = 2.0;

/// §28 dec. 3 (amended 2026-10-05, before any validation run): A1eq is read
/// only where the box's own raw cell field is within this fraction of its
/// scored extreme (SF: within 1/HOT_FRAC of its minimum). Cost, not accuracy:
/// on a re-tessellated box the full corner set is ~10⁵ fits. The raw box
/// cells read −1 … +25 % at every measured peak (stressbench §13.5), so the
/// true peak's cells are always well above half of the box's cell extreme.
pub const HOT_FRAC: f64 = 0.5;

/// How much of a level is read (§28 dec. 3–4, amended).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ReadDepth {
    /// One corner per cell of the level's grid, in the hot zone: enough to
    /// place the peak and read the gate (A1eq varies over 2.5–4.5 cells).
    Coarse,
    /// Every corner of the hot triangles: the headline.
    Full,
}

/// The scalar the headline is the extreme of.
#[derive(Clone, Copy, Debug)]
pub enum PeakKind {
    S1,
    VonMises,
    /// Safety factor — the MINIMUM is the headline.
    Sf(StrengthSpec),
}

impl PeakKind {
    pub fn value(&self, s: [f64; 6]) -> f64 {
        match self {
            Self::S1 => crate::stress::principals(s)[0],
            Self::VonMises => {
                (0.5 * ((s[0] - s[1]).powi(2) + (s[1] - s[2]).powi(2) + (s[2] - s[0]).powi(2))
                    + 3.0 * (s[3] * s[3] + s[4] * s[4] + s[5] * s[5]))
                    .sqrt()
            }
            Self::Sf(spec) => sf_from_stress(s, spec, 1.0),
        }
    }

    /// Larger = worse.
    fn badness(&self, v: f64) -> f64 {
        match self {
            Self::Sf(_) => -v,
            _ => v,
        }
    }
}

/// The surface the box voxelizes and reads: a whole, watertight tessellation
/// of the part, a CAD face (or segmentation patch) per triangle, and the BCs
/// as triangle sets on THIS mesh.
#[derive(Clone, Copy)]
pub struct BoxSurface<'a> {
    pub mesh: &'a TriMesh,
    pub face: &'a [u32],
    pub bcs: &'a [BcSpec],
}

/// One level's A1eq reading.
pub struct Reading {
    /// The triangles read: the hot scored ones (indices into the box surface
    /// mesh).
    pub tris: Vec<u32>,
    /// Scored triangles before the hot-zone restriction.
    pub scored: usize,
    pub depth: ReadDepth,
    /// A1eq per corner of `tris` (`None` where the fit had too little data).
    pub corners: Vec<[Option<Corner>; 3]>,
    /// The headline corner: (index into `tris`, corner 0..3, value, point).
    pub peak: Option<(usize, usize, f64, [f64; 3])>,
    /// Edge-aware curvature radius at the headline corner, in cells of this
    /// level's grid (the gate signal); NaN without a peak.
    pub rho_cells: f64,
    /// Was the headline corner a crease (quadratic refit)?
    pub peak_crease: bool,
}

/// One solved box and its reading.
pub struct Level {
    pub plan: BoxPlan,
    pub run: RefineRun,
    pub reading: Reading,
    /// The driver's cell size (global h for the first box, the first box's h
    /// for the nested one).
    pub driver_h: f64,
}

pub struct DeepResult {
    pub first: Level,
    pub nested: Option<Level>,
    /// The gate asked for a nested box but it could not run.
    pub nest_error: Option<RefineError>,
    /// Did the gate fire on the first box?
    pub gate_fired: bool,
}

impl DeepResult {
    /// The level the headline comes from.
    pub fn deepest(&self) -> &Level {
        self.nested.as_ref().unwrap_or(&self.first)
    }

    /// Resolved: the deepest reading has a peak at ≥ [`GATE_CELLS`] cells per
    /// radius (§28 dec. 6 — otherwise the card shows an interval).
    pub fn resolved(&self) -> bool {
        // ∞ (a flat face) is resolved; NaN (no reading) is not.
        self.deepest().reading.rho_cells >= GATE_CELLS
    }
}

/// Scored surface triangles of a solved box (§28 dec. 3): centroid inside the
/// box, no BC on them, every corner ≥ [`SCORE_MARGIN_DRIVER_CELLS`] driver
/// cells from every artificial cut face, centroid outside the run's excluded
/// solid cells.
pub fn scored_tris(surf: &BoxSurface, plan: &BoxPlan, run: &RefineRun, driver_h: f64) -> Vec<u32> {
    let mut bc = vec![false; surf.mesh.tris.len()];
    for b in surf.bcs {
        for &t in &b.tris {
            if let Some(x) = bc.get_mut(t as usize) {
                *x = true;
            }
        }
    }
    let g = &run.grid;
    let margin = SCORE_MARGIN_DRIVER_CELLS * driver_h;
    let mut out = Vec::new();
    for (i, t) in surf.mesh.tris.iter().enumerate() {
        if bc[i] {
            continue;
        }
        let c: [f64; 3] = std::array::from_fn(|d| (t[d] as f64 + t[3 + d] as f64 + t[6 + d] as f64) / 3.0);
        if (0..3).any(|d| c[d] < plan.lo[d] || c[d] > plan.hi[d]) {
            continue;
        }
        let clear = (0..3).all(|v| {
            (0..3).all(|d| {
                let x = t[3 * v + d] as f64;
                !(plan.open[2 * d] && x <= plan.lo[d] + margin) && !(plan.open[2 * d + 1] && x >= plan.hi[d] - margin)
            })
        });
        if !clear {
            continue;
        }
        // Excluded SOLID cells only (the BC singularity zone, the driven
        // shell): a centroid in a void cell is just the surface.
        let idx = |d: usize, n: usize| -> Option<usize> {
            let f = ((c[d] - g.origin[d]) / g.h).floor();
            (f >= 0.0 && (f as usize) < n).then_some(f as usize)
        };
        if let (Some(x), Some(y), Some(z)) = (idx(0, g.nx), idx(1, g.ny), idx(2, g.nz)) {
            let ci = g.cell_index(x, y, z);
            if g.scale[ci] > 0.0 && !run.score[ci] {
                continue;
            }
        }
        out.push(i as u32);
    }
    out
}

/// The hot zone of a solved box (§28 dec. 3, amended): the scored triangles
/// with a scored solid cell within one cell of their centroid whose raw cell
/// value is within [`HOT_FRAC`] of the box's scored extreme.
pub fn hot_tris(surf: &BoxSurface, run: &RefineRun, scored: &[u32], e: f64, nu: f64, kind: PeakKind) -> Vec<u32> {
    use crate::stress::{cell_field_cut, cut_normals, FieldKind};
    let g = &run.grid;
    let mat = crate::eps::material_factor(g, &run.eps);
    let cells: Vec<f32> = match kind {
        PeakKind::Sf(spec) => {
            let mask: Vec<bool> = g.scale.iter().map(|&x| x > 0.0).collect();
            crate::strength::sf_cells_ti(g, &run.u, e, nu, &mat, None, &mask, &spec)
        }
        PeakKind::S1 | PeakKind::VonMises => {
            let fk = if matches!(kind, PeakKind::S1) { FieldKind::S1 } else { FieldKind::VonMises };
            cell_field_cut(g, &run.u, e, nu, &mat, None, [0.0; 3], fk, Some(&cut_normals(g)))
        }
    };
    let mut ext: Option<f64> = None;
    for (ci, &v) in cells.iter().enumerate() {
        if !run.score.get(ci).copied().unwrap_or(false) || !v.is_finite() {
            continue;
        }
        let v = v as f64;
        if ext.map_or(true, |x| kind.badness(v) > kind.badness(x)) {
            ext = Some(v);
        }
    }
    let Some(ext) = ext else { return scored.to_vec() };
    let hot = |v: f64| -> bool {
        match kind {
            PeakKind::Sf(_) => v <= ext / HOT_FRAC,
            _ => ext <= 0.0 || v >= HOT_FRAC * ext,
        }
    };
    let mut out = Vec::with_capacity(scored.len());
    for &t in scored {
        let tri = &surf.mesh.tris[t as usize];
        let c: [f64; 3] = std::array::from_fn(|d| (tri[d] as f64 + tri[3 + d] as f64 + tri[6 + d] as f64) / 3.0);
        let base: [i64; 3] = std::array::from_fn(|d| ((c[d] - g.origin[d]) / g.h).floor() as i64);
        let mut keep = false;
        'n: for dz in -1..=1i64 {
            for dy in -1..=1i64 {
                for dx in -1..=1i64 {
                    let (x, y, z) = (base[0] + dx, base[1] + dy, base[2] + dz);
                    if x < 0 || y < 0 || z < 0 || x >= g.nx as i64 || y >= g.ny as i64 || z >= g.nz as i64 {
                        continue;
                    }
                    let ci = g.cell_index(x as usize, y as usize, z as usize);
                    if run.score.get(ci).copied().unwrap_or(false) && cells[ci].is_finite() && hot(cells[ci] as f64) {
                        keep = true;
                        break 'n;
                    }
                }
            }
        }
        if keep {
            out.push(t);
        }
    }
    out
}

/// A1eq over one solved box: the context (samples, normals, creases) is built
/// once over the hot zone and read coarse (the gate) and/or full (the
/// headline).
pub struct LevelReader<'a> {
    tris: Vec<u32>,
    scored: usize,
    rec: Option<Recovery<'a>>,
    kind: PeakKind,
    lat: Lattice,
}

impl<'a> LevelReader<'a> {
    #[allow(clippy::too_many_arguments)]
    pub fn new(surf: &BoxSurface, plan: &BoxPlan, run: &'a RefineRun, driver_h: f64, e: f64, nu: f64, kind: PeakKind) -> Self {
        let scored = scored_tris(surf, plan, run, driver_h);
        let n_scored = scored.len();
        let tris = hot_tris(surf, run, &scored, e, nu, kind);
        let lat = Lattice::of(&run.grid);
        if tris.is_empty() {
            return Self { tris, scored: n_scored, rec: None, kind, lat };
        }
        let mut free = vec![true; surf.mesh.tris.len()];
        for b in surf.bcs {
            for &t in &b.tris {
                if let Some(x) = free.get_mut(t as usize) {
                    *x = false;
                }
            }
        }
        let eval: Vec<usize> = tris.iter().map(|&t| t as usize).collect();
        let active = active_nodes(&run.grid);
        let s = Surface { tris: &surf.mesh.tris, face: surf.face, free: &free };
        let rec = Recovery::new(&run.grid, &run.u, &active, e, nu, s, &eval, Params::default());
        Self { tris, scored: n_scored, rec: Some(rec), kind, lat }
    }

    pub fn read(&self, depth: ReadDepth) -> Reading {
        let kind = self.kind;
        let Some(rec) = &self.rec else {
            return Reading { tris: self.tris.clone(), scored: self.scored, depth, corners: Vec::new(), peak: None, rho_cells: f64::NAN, peak_crease: false };
        };
        let corners = match depth {
            ReadDepth::Full => rec.read(),
            ReadDepth::Coarse => {
                // One corner per lattice cell: the one nearest the cell centre
                // (ties: the first in triangle order) — deterministic.
                let lat = self.lat;
                let mut pick: std::collections::HashMap<u64, (f64, usize, usize)> = Default::default();
                for j in 0..self.tris.len() {
                    for k in 0..3 {
                        let (p, _, _, _) = rec.corner(j, k);
                        let f: [f64; 3] = std::array::from_fn(|d| (p[d] - lat.origin[d]) / lat.h);
                        let cell: [i64; 3] = std::array::from_fn(|d| f[d].floor() as i64);
                        let key = ((cell[2].max(0) as u64) * (lat.n[1] as u64 + 1) + cell[1].max(0) as u64) * (lat.n[0] as u64 + 1) + cell[0].max(0) as u64;
                        let d2: f64 = (0..3).map(|d| (f[d] - cell[d] as f64 - 0.5).powi(2)).sum();
                        let e = pick.entry(key).or_insert((f64::INFINITY, j, k));
                        if d2 < e.0 {
                            *e = (d2, j, k);
                        }
                    }
                }
                let mut sel = vec![[false; 3]; self.tris.len()];
                for (_, (_, j, k)) in pick {
                    sel[j][k] = true;
                }
                rec.read_where(|j, k| sel[j][k])
            }
        };
        let mut peak: Option<(usize, usize, f64, [f64; 3])> = None;
        for (j, c) in corners.iter().enumerate() {
            for k in 0..3 {
                let Some(cc) = c[k] else { continue };
                let v = kind.value(cc.sigma);
                if !v.is_finite() {
                    continue;
                }
                if peak.map_or(true, |p| kind.badness(v) > kind.badness(p.2)) {
                    peak = Some((j, k, v, rec.corner(j, k).0));
                }
            }
        }
        let (rho_cells, peak_crease) = match peak {
            Some((j, k, _, _)) => {
                let (p, n, f, crease) = rec.corner(j, k);
                (rec.rho_cells(p, n, f), crease)
            }
            None => (f64::NAN, false),
        };
        Reading { tris: self.tris.clone(), scored: self.scored, depth, corners, peak, rho_cells, peak_crease }
    }
}

/// Read one solved box fully (the headline reading of a box that is not
/// refined further).
pub fn read_level(surf: &BoxSurface, plan: &BoxPlan, run: &RefineRun, driver_h: f64, e: f64, nu: f64, kind: PeakKind) -> Reading {
    LevelReader::new(surf, plan, run, driver_h, e, nu, kind).read(ReadDepth::Full)
}

/// §28 dec. 5: the nested box — refine 4 of the first box's cells, ±8 of
/// them, centred on `center`, SHIFTED (never shrunk unless the first box is
/// too small to hold it) so every face stays ≥ [`NEST_CLEAR`] first-box cells
/// inside the first box's artificial cuts. A nested face reaching such a cut
/// would read it as the part's own surface (stressbench §14's one ⚠ run).
/// A face the first box shares with the analysis-grid boundary stays closed.
pub fn plan_nested(first: &BoxPlan, center: [f64; 3]) -> Result<BoxPlan, RefineError> {
    let h1 = first.h;
    let n1 = [first.nx, first.ny, first.nz];
    let mut lo = [0f64; 3];
    let mut hi = [0f64; 3];
    let mut open = [false; 6];
    let mut n = [0usize; 3];
    for d in 0..3 {
        let x = (center[d] - first.lo[d]) / h1;
        if x < -1e-6 || x > n1[d] as f64 + 1e-6 {
            return Err(RefineError::OutsideGrid);
        }
        let c = (x.floor() as i64).clamp(0, n1[d] as i64 - 1);
        let (amin, amax) = (
            if first.open[2 * d] { NEST_CLEAR as i64 } else { 0 },
            n1[d] as i64 - if first.open[2 * d + 1] { NEST_CLEAR as i64 } else { 0 },
        );
        if amax <= amin {
            return Err(RefineError::Empty);
        }
        let w = (2 * NEST_HALF + 1) as i64;
        let (mut a, mut b) = (c - NEST_HALF as i64, c + NEST_HALF as i64 + 1);
        if b - a > amax - amin {
            a = amin;
            b = amax;
        } else if a < amin {
            a = amin;
            b = amin + w;
        } else if b > amax {
            b = amax;
            a = amax - w;
        }
        lo[d] = first.lo[d] + a as f64 * h1;
        hi[d] = first.lo[d] + b as f64 * h1;
        n[d] = (b - a) as usize * NEST_REFINE;
        // Open unless it coincides with a closed (grid-boundary) face of the
        // first box; an open first-box face is never reached (NEST_CLEAR).
        open[2 * d] = !(a == 0 && !first.open[2 * d]);
        open[2 * d + 1] = !(b == n1[d] as i64 && !first.open[2 * d + 1]);
    }
    Ok(BoxPlan { lo, hi, h: h1 / NEST_REFINE as f64, cells: n[0] * n[1] * n[2], nx: n[0], ny: n[1], nz: n[2], open })
}

/// What the deep probe needs beyond a §27 request.
pub struct DeepRequest<'a> {
    /// The §27 request; `mesh` and `bcs` must be the box surface's.
    pub refine: RefineRequest<'a>,
    pub face: &'a [u32],
    pub kind: PeakKind,
    /// The gate threshold (cells per radius); `None` = never nest.
    pub gate: Option<f64>,
}

/// The whole §28 reading: first box, A1eq, gate, nested box, A1eq.
pub fn deep_probe(req: &DeepRequest) -> Result<DeepResult, RefineError> {
    if req.refine.printed.is_some() {
        // §28 dec. 1: A1eq is not validated on printed walls; the caller keeps
        // the §27 reading there.
        return Err(RefineError::Attach("the deep probe reads Solid results only".into()));
    }
    let surf = BoxSurface { mesh: req.refine.mesh, face: req.face, bcs: req.refine.bcs };
    let (e, nu) = (req.refine.settings.e0, req.refine.settings.nu);
    let (plan, run, _) = submodel::refine(&req.refine)?;
    let driver_h = req.refine.global.h;
    // The gate reads a COARSE pass (one corner per box cell); only the level
    // that ends up as the headline is read in full (§28 dec. 3–4, amended).
    let (reading, gate_fired) = {
        let rd = LevelReader::new(&surf, &plan, &run, driver_h, e, nu, req.kind);
        let coarse = rd.read(ReadDepth::Coarse);
        let fire = match (req.gate, coarse.peak) {
            (Some(n), Some(_)) => coarse.rho_cells.is_finite() && coarse.rho_cells < n,
            _ => false,
        };
        if fire { (coarse, true) } else { (rd.read(ReadDepth::Full), false) }
    };
    let first = Level { plan, run, reading, driver_h };
    if !gate_fired {
        return Ok(DeepResult { first, nested: None, nest_error: None, gate_fired });
    }
    let center = first.reading.peak.expect("gate needs a peak").3;
    let nested = plan_nested(&first.plan, center).and_then(|np| {
        if np.cells > req.refine.cell_cap {
            return Err(RefineError::TooBig(np.cells, req.refine.cell_cap));
        }
        let nreq = RefineRequest {
            mesh: req.refine.mesh,
            global: &first.run.grid,
            u_global: &first.run.u,
            eps_global: Some(&first.run.eps),
            bcs: req.refine.bcs,
            settings: req.refine.settings,
            accel: req.refine.accel,
            density: req.refine.density,
            printed: None,
            center,
            half_cells: NEST_HALF,
            refine: NEST_REFINE,
            cell_cap: req.refine.cell_cap,
        };
        let (run, _) = submodel::refine_planned(&nreq, &np)?;
        let reading = read_level(&surf, &np, &run, first.plan.h, e, nu, req.kind);
        Ok(Level { plan: np, run, reading, driver_h: first.plan.h })
    });
    Ok(match nested {
        Ok(l) => DeepResult { first, nested: Some(l), nest_error: None, gate_fired },
        Err(err) => DeepResult { first, nested: None, nest_error: Some(err), gate_fired },
    })
}

/// One per-face tessellation override (§28 dec. 8).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FaceOverride {
    /// The face id of the working mesh (dense CAD face id).
    pub face: u32,
    /// The face's smallest curvature radius in the box (mm).
    pub rho_mm: f64,
    /// The cell its facets must not exceed (mm).
    pub h_target: f64,
    /// meshStep `normalDeviation` for this face (degrees).
    pub normal_dev_deg: f64,
    /// meshStep `maxEdge` for this face (mm), so meshStep's `maxEdge / 40`
    /// floor admits facets of `h_target`.
    pub max_edge: f64,
}

/// §28 dec. 8: which CAD faces the planned box touches need finer facets, and
/// how fine — priced from the surface alone, before anything is solved.
///
/// A curved face's facets turn by `θ` over `ρ·θ`; a deep box resolves the
/// kinks once a facet spans several of its cells, and over-reads a concave
/// face (+5 … +12 % on the groove at 15°, stressbench §14). So each curved face
/// gets `θ_f = clamp(h_f / ρ_f, 2°, θ_global)` with `h_f` the box cell, or a
/// quarter of it where `ρ_f < gate·h` (the faces that can trip the gate, so
/// one re-tessellation serves both levels). A face whose global tessellation
/// already kinks by no more than that (`min(θ_global, maxEdge/ρ)`) is left
/// alone, and so is every flat face.
pub fn retess_request(mesh: &TriMesh, face: &[u32], plan: &BoxPlan, gate: f64, global_ndev_deg: f64, global_max_edge: f64) -> Vec<FaceOverride> {
    let sel: Vec<usize> = (0..mesh.tris.len())
        .filter(|&i| {
            let t = &mesh.tris[i];
            (0..3).all(|d| {
                let (a, b, c) = (t[d] as f64, t[3 + d] as f64, t[6 + d] as f64);
                a.max(b).max(c) >= plan.lo[d] && a.min(b).min(c) <= plan.hi[d]
            })
        })
        .collect();
    let lat = Lattice { origin: plan.lo, h: plan.h, n: [plan.nx, plan.ny, plan.nz] };
    let radii = surfrecover::face_radii(&mesh.tris, face, &sel, lat);
    let mut out = Vec::new();
    for (f, rho) in radii {
        if !rho.is_finite() || rho <= 0.0 {
            continue;
        }
        let h_f = if rho < gate * plan.h { plan.h / NEST_REFINE as f64 } else { plan.h };
        let want = (h_f / rho).to_degrees().clamp(RETESS_MIN_DEG, global_ndev_deg);
        let now = global_ndev_deg.min((global_max_edge / rho).to_degrees());
        if now <= want * (1.0 + 1e-9) {
            continue;
        }
        out.push(FaceOverride { face: f, rho_mm: rho, h_target: h_f, normal_dev_deg: want, max_edge: global_max_edge.min(40.0 * h_f) });
    }
    out
}

/// §28 dec. 9: carry BCs from the working mesh to a re-tessellation of the
/// same part, by CAD face. A BC covering whole faces maps exactly (the new
/// tessellation of those faces); a BC that covers only part of a face cannot
/// be carried — refused when it reaches into `box_lo..box_hi`, dropped when it
/// does not (the box never sees it: §27's `clip_bcs` keeps in-box triangles
/// only, and a partial BC outside cannot scale anything inside).
pub fn map_bcs_by_face(bcs: &[BcSpec], work: &TriMesh, work_face: &[u32], new_face: &[u32], box_lo: [f64; 3], box_hi: [f64; 3]) -> Result<Vec<BcSpec>, String> {
    let nf = work_face.iter().chain(new_face).copied().max().map_or(0, |m| m as usize + 1);
    let mut face_tris = vec![0usize; nf];
    for &f in work_face {
        face_tris[f as usize] += 1;
    }
    let mut new_of: Vec<Vec<u32>> = vec![Vec::new(); nf];
    for (t, &f) in new_face.iter().enumerate() {
        new_of[f as usize].push(t as u32);
    }
    let in_box = |t: u32| -> bool {
        let tri = &work.tris[t as usize];
        let c: [f64; 3] = std::array::from_fn(|d| (tri[d] as f64 + tri[3 + d] as f64 + tri[6 + d] as f64) / 3.0);
        (0..3).all(|d| c[d] >= box_lo[d] && c[d] <= box_hi[d])
    };
    let mut out = Vec::with_capacity(bcs.len());
    for bc in bcs {
        let mut count = std::collections::BTreeMap::<u32, usize>::new();
        for &t in &bc.tris {
            *count.entry(work_face[t as usize]).or_insert(0) += 1;
        }
        let whole = count.iter().all(|(&f, &c)| c == face_tris[f as usize]);
        if whole {
            let mut tris: Vec<u32> = count.keys().flat_map(|&f| new_of[f as usize].iter().copied()).collect();
            tris.sort_unstable();
            out.push(BcSpec { kind: bc.kind.clone(), tris });
        } else if bc.tris.iter().any(|&t| in_box(t)) {
            return Err("a load or support inside the box covers only part of a CAD face; it cannot be carried to the re-tessellated faces".into());
        } else {
            out.push(BcSpec { kind: bc.kind.clone(), tris: Vec::new() });
        }
    }
    Ok(out)
}

/// A1eq corner values of one level as a flat per-corner array (`3·tris.len()`,
/// NaN where unread), for the overlay.
pub fn corner_values(reading: &Reading, kind: PeakKind) -> Vec<f32> {
    let mut out = Vec::with_capacity(3 * reading.corners.len());
    for c in &reading.corners {
        for k in 0..3 {
            out.push(c[k].map_or(f32::NAN, |cc| kind.value(cc.sigma) as f32));
        }
    }
    out
}

/// The nested box's cells, for pricing: always well under the cap (±8 first
/// cells × 4 → at most 68³).
pub fn nested_cells_max() -> usize {
    let n = (2 * NEST_HALF + 1) * NEST_REFINE;
    n * n * n
}

#[cfg(test)]
mod tests {
    use super::*;

    fn plan_of(n: usize, open: [bool; 6]) -> BoxPlan {
        BoxPlan { lo: [0.0; 3], hi: [n as f64 * 0.125; 3], h: 0.125, cells: n * n * n, nx: n, ny: n, nz: n, open }
    }

    /// The nested box stays NEST_CLEAR cells inside every open face, keeps its
    /// width by shifting, and closes only where the first box was closed.
    #[test]
    fn nested_box_fits_inside_the_cuts() {
        let first = plan_of(68, [true, true, true, true, false, true]);
        // Peak 1 cell from the −x cut and on the closed −z face.
        let np = plan_nested(&first, [0.15, 4.0, 0.01]).unwrap();
        let h1 = first.h;
        assert!((np.lo[0] - NEST_CLEAR as f64 * h1).abs() < 1e-12, "lo x {}", np.lo[0]);
        assert!(((np.hi[0] - np.lo[0]) / h1 - (2 * NEST_HALF + 1) as f64).abs() < 1e-9, "shifted, not shrunk");
        assert!(np.open[0], "an interior face is a cut");
        assert!(!np.open[4], "the first box's grid-boundary face stays closed");
        assert!(np.lo[2].abs() < 1e-12);
        assert!((np.h - h1 / 4.0).abs() < 1e-15);
        assert_eq!(np.nx, (2 * NEST_HALF + 1) * NEST_REFINE);
        // Near the +y cut.
        let np = plan_nested(&first, [4.0, 68.0 * h1 - 0.01, 4.0]).unwrap();
        assert!((np.hi[1] - (68 - NEST_CLEAR) as f64 * h1).abs() < 1e-12);
        assert!(np.open[3]);
        // Outside the first box.
        assert!(plan_nested(&first, [-1.0, 4.0, 4.0]).is_err());
    }

    /// SF picks the minimum, stresses the maximum.
    #[test]
    fn badness_orders_sf_the_other_way() {
        let spec = StrengthSpec { measure: crate::strength::SfMeasure::Both, strength: 50.0, strength_z: 35.0, shear_z: 21.0 };
        let k = PeakKind::Sf(spec);
        assert!(k.badness(1.0) > k.badness(2.0));
        assert!(PeakKind::S1.badness(2.0) > PeakKind::S1.badness(1.0));
        let s = [100.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        assert!((PeakKind::VonMises.value(s) - 100.0).abs() < 1e-12);
        assert!((k.value(s) - 0.5).abs() < 1e-12);
    }
}

// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 Stefan Hermann (CNC Kitchen) <stefan@cnckitchen.com>

//! One solve, many readers (the `surfstress.rs` idiom): every read-back method
//! under test reads the SAME displacement field, so two methods differ only in
//! how they read, never in what they read.
//!
//! The status-quo readers, with the app path each reproduces:
//!
//! | method      | what it is                                                             |
//! |-------------|------------------------------------------------------------------------|
//! | `cells`     | raw cell-centre σ₁ (F1 cut-decoupled, material stress), max over the   |
//! |             | cells under the feature face — the "~1–3 % raw" number of V&V §10      |
//! | `cellsF3`   | the same after F3 surface recovery (what `localrefine.rs` scores)      |
//! | `nearest`   | the app's UNSMOOTHED surface display: nearest-cell value at vertices   |
//! | `painted`   | the app's DEFAULT display: cell σ₁ scalar → `recover_nodal` →          |
//! |             | `sample_nodal_values` at the working-mesh vertices (verbatim copies of |
//! |             | the wasm samplers, as in `kirschbench`)                                |
//! | `mapT`      | `VoxelRead::shipping`: six components nodal-recovered, THEN principals |
//! | `mapF3`     | `mapT` with F3 surface recovery                                        |
//! | `shell`     | §27.6 `shell_stress` on the working-mesh feature triangles (flat)      |
//! | `shellS`    | the shell AS THE APP DRAWS IT BY DEFAULT (web `smoothStress: true`):   |
//! |             | shell on the whole working mesh → `smooth_to_corners` (30° crease) →   |
//! |             | `corner_values`, read at the feature-face vertices                     |

use crate::geom::{centroid, Part};
use filasim_core::eps::material_factor;
use filasim_core::solve::active_nodes;
use filasim_core::stress::{cell_field_cut, cut_normals, principals, recover_nodal, recover_surface, FieldKind};
use filasim_core::surfshell::{shell_stress, ShellOpts};
use filasim_core::VoxelGrid;

pub const METHODS: [&str; 12] = ["cells", "cellsF3", "nearest", "painted", "mapT", "mapF3", "shell", "shellS", "A1", "A1u", "A1h", "A3"];

/// A1h switch: A1u needs the feature radius resolved by this many cells; the
/// threshold sits between the 2.5 and 5 c/r rungs of the T8 r/d 0.2 tuning
/// case, where A1u stops / starts beating the default surface chip.
pub const A1H_RHO: f64 = 3.5;

/// The status-quo readers only (runners that cannot say which triangles are
/// traction-free, which A1 needs).
pub const STATUS_QUO: [&str; 8] = ["cells", "cellsF3", "nearest", "painted", "mapT", "mapF3", "shell", "shellS"];

/// The app's working mesh for a STEP-like import (face ids known):
/// longest-edge cap at diag/60, 160 k budget (`Model::from_import`).
pub fn working_mesh(part: &Part) -> Part {
    let (lo, hi) = part.mesh.bounds().expect("empty");
    let diag = ((hi[0] - lo[0]).powi(2) + (hi[1] - lo[1]).powi(2) + (hi[2] - lo[2]).powi(2)).sqrt();
    let (mesh, parents) = part.mesh.capped_edges(diag / 60.0, 160_000);
    let face = parents.iter().map(|&p| part.face[p as usize]).collect();
    Part { mesh, face }
}

/// A value read at a point (vertex, cell centre or triangle centroid).
#[derive(Clone, Copy, Debug)]
pub struct Sample {
    pub p: [f64; 3],
    pub v: f64,
    /// Full tensor where the reader has one (traction residual), else zeros.
    pub s: [f64; 6],
}

/// Everything computed once per solve and shared by the readers.
pub struct Fields {
    pub grid: VoxelGrid,
    pub u: Vec<f32>,
    pub e0: f64,
    pub nu: f64,
    pub s1_cells: Vec<f32>,
    pub s1_cells_f3: Vec<f32>,
    pub s1_nodal: Vec<f32>,
    /// Six nodal components (mean recovery) without and with F3.
    pub nodal6: Vec<[f32; 6]>,
    pub nodal6_f3: Vec<[f32; 6]>,
    pub active: Vec<bool>,
    /// Per-cell material stress tensors (F1 cut-decoupled), A1's data.
    pub cells6: Vec<[f32; 6]>,
    /// Per-cell stiffness share (`material_factor`).
    pub mat: Vec<f32>,
    /// Traction-free mask over the WORKING-mesh triangles (A1's collocation
    /// set); `None` until the runner declares it from its BCs.
    pub free: Option<Vec<bool>>,
    pub a1: crate::a1::A1Params,
    pub a1u: crate::a1u::A1uParams,
    /// Scalar every reader reports: σ₁ (default) or von Mises (`new_vm`, the
    /// Ansys "Equivalent Stress" comparison). The `s1_*` arrays hold this
    /// scalar.
    pub vm: bool,
}

impl Fields {
    pub fn new(grid: &VoxelGrid, u: &[f32], eps: &[f32], e0: f64, nu: f64) -> Self {
        Self::new_kind(grid, u, eps, e0, nu, false)
    }

    /// Every reader reports von Mises instead of σ₁.
    pub fn new_vm(grid: &VoxelGrid, u: &[f32], eps: &[f32], e0: f64, nu: f64) -> Self {
        Self::new_kind(grid, u, eps, e0, nu, true)
    }

    fn new_kind(grid: &VoxelGrid, u: &[f32], eps: &[f32], e0: f64, nu: f64, vm: bool) -> Self {
        let mat = material_factor(grid, eps);
        let cut = cut_normals(grid);
        let cf = |k: FieldKind| cell_field_cut(grid, u, e0, nu, &mat, None, [0.0; 3], k, Some(&cut));
        let s1_cells = cf(if vm { FieldKind::VonMises } else { FieldKind::S1 });
        let s1_cells_f3 = recover_surface(grid, &s1_cells);
        let s1_nodal = recover_nodal(grid, &s1_cells);
        let kinds = [FieldKind::Sxx, FieldKind::Syy, FieldKind::Szz, FieldKind::Sxy, FieldKind::Syz, FieldKind::Szx];
        let raw6: Vec<Vec<f32>> = kinds.iter().map(|&k| cf(k)).collect();
        let pack = |per: &[Vec<f32>]| -> Vec<[f32; 6]> {
            let nn = per[0].len();
            (0..nn).map(|n| std::array::from_fn(|c| per[c][n])).collect()
        };
        let n6: Vec<Vec<f32>> = raw6.iter().map(|f| recover_nodal(grid, f)).collect();
        let n6f3: Vec<Vec<f32>> = raw6.iter().map(|f| recover_nodal(grid, &recover_surface(grid, f))).collect();
        Self {
            grid: grid.clone(),
            u: u.to_vec(),
            e0,
            nu,
            s1_cells,
            s1_cells_f3,
            s1_nodal,
            nodal6: pack(&n6),
            nodal6_f3: pack(&n6f3),
            active: active_nodes(grid),
            cells6: pack(&raw6),
            mat,
            free: None,
            a1: crate::a1::A1Params::default(),
            a1u: crate::a1u::A1uParams::default(),
            vm,
        }
    }

    /// The reported scalar of a full tensor (σ₁ or von Mises).
    pub fn sc(&self, s: [f64; 6]) -> f64 {
        if self.vm {
            (0.5 * ((s[0] - s[1]).powi(2) + (s[1] - s[2]).powi(2) + (s[2] - s[0]).powi(2)) + 3.0 * (s[3] * s[3] + s[4] * s[4] + s[5] * s[5])).sqrt()
        } else {
            principals(s)[0]
        }
    }

    /// The scalar's `surfshell::corner_values` kind.
    pub fn kind(&self) -> &'static str {
        if self.vm {
            "vm"
        } else {
            "s1"
        }
    }

    /// Declare the traction-free working-mesh triangles: every triangle whose
    /// parent (in `part`) carries no BC. Builder must be the same as
    /// [`working_mesh`] (it recomputes the deterministic `capped_edges`).
    pub fn set_free(&mut self, part: &Part, bcs: &[filasim_core::attach::BcSpec]) {
        let mut bc = vec![false; part.mesh.tris.len()];
        for b in bcs {
            for &t in &b.tris {
                bc[t as usize] = true;
            }
        }
        let (lo, hi) = part.mesh.bounds().expect("empty");
        let diag = ((hi[0] - lo[0]).powi(2) + (hi[1] - lo[1]).powi(2) + (hi[2] - lo[2]).powi(2)).sqrt();
        let (_, parents) = part.mesh.capped_edges(diag / 60.0, 160_000);
        self.free = Some(parents.iter().map(|&p| !bc[p as usize]).collect());
    }

    /// σ₁ per corner for A1h: A1u where ρ ≥ [`A1H_RHO`] cells, shellS otherwise.
    pub fn a1h_corners(&self, work: &Part, tris: &[usize], opts: &ShellOpts) -> Vec<[f64; 3]> {
        let au = self.corner_eval_rho(work, tris, true);
        let sh = shell_smoothed(self, work, opts);
        tris.iter()
            .zip(&au)
            .map(|(&i, c)| {
                std::array::from_fn(|k| match c[k] {
                    Some((s, rho)) if rho >= A1H_RHO => self.sc(s),
                    _ => sh[3 * i + k] as f64,
                })
            })
            .collect()
    }

    /// A1 over the given working-mesh triangles: one (point, normal, free)
    /// per corner, evaluated once per distinct corner position+face.
    pub fn a1_corners(&self, work: &Part, tris: &[usize]) -> Vec<[Option<[f64; 6]>; 3]> {
        self.corner_eval(work, tris, false)
    }

    /// A1 (`disp = false`) or A1u (`disp = true`) at every corner of `tris`.
    pub fn corner_eval(&self, work: &Part, tris: &[usize], disp: bool) -> Vec<[Option<[f64; 6]>; 3]> {
        self.corner_eval_rho(work, tris, disp).into_iter().map(|c| c.map(|x| x.map(|y| y.0))).collect()
    }

    /// [`corner_eval`] plus, for A1u, the local radius of curvature in cells.
    pub fn corner_eval_rho(&self, work: &Part, tris: &[usize], disp: bool) -> Vec<[Option<([f64; 6], f64)>; 3]> {
        let free = self.free.as_ref().expect("A1 needs the traction-free mask: call Fields::set_free");
        assert_eq!(free.len(), work.mesh.tris.len(), "free mask is not over this working mesh");
        let cn = crate::a1::corner_normals(&work.mesh.tris, &work.face);
        let (mut lo, mut hi) = ([f64::MAX; 3], [f64::MIN; 3]);
        for &i in tris {
            let t = &work.mesh.tris[i];
            for k in 0..3 {
                for d in 0..3 {
                    lo[d] = lo[d].min(t[3 * k + d] as f64);
                    hi[d] = hi[d].max(t[3 * k + d] as f64);
                }
            }
        }
        if tris.is_empty() {
            return Vec::new();
        }
        let ctx = crate::a1::A1::new(&self.grid, &self.cells6, &self.mat, self.nu, self.a1, &work.mesh.tris, free, &cn, Some((lo, hi)));
        let pts: Vec<([f64; 3], [f64; 3], bool)> = tris
            .iter()
            .flat_map(|&i| {
                let t = work.mesh.tris[i];
                let cn = &cn;
                (0..3).map(move |k| ([t[3 * k] as f64, t[3 * k + 1] as f64, t[3 * k + 2] as f64], cn[3 * i + k], free[i]))
            })
            .collect();
        // One evaluation per distinct (position, normal, free) corner.
        let key = |q: &([f64; 3], [f64; 3], bool)| -> ([u64; 3], [u64; 3], bool) {
            (q.0.map(|x| x.to_bits()), q.1.map(|x| x.to_bits()), q.2)
        };
        let mut order: Vec<usize> = (0..pts.len()).collect();
        order.sort_by(|&a, &b| key(&pts[a]).cmp(&key(&pts[b])).then(a.cmp(&b)));
        let mut uniq: Vec<([f64; 3], [f64; 3], bool)> = Vec::new();
        let mut slot = vec![0usize; pts.len()];
        for (j, &i) in order.iter().enumerate() {
            if j == 0 || key(&pts[i]) != key(&pts[order[j - 1]]) {
                uniq.push(pts[i]);
            }
            slot[i] = uniq.len() - 1;
        }
        let res: Vec<Option<([f64; 6], f64)>> = if disp {
            let mref = 1.0; // solid parts; A1u is solid-only for now
            let au = crate::a1u::A1u::new(&ctx, &self.grid, &self.u, &self.active, self.e0 * mref, self.nu, self.a1u);
            let s = crate::a1u::eval_many(&au, &uniq);
            s.into_iter().zip(&uniq).map(|(r, q)| r.map(|x| (x, au.rho_cells(q.0, q.1)))).collect()
        } else {
            crate::a1::eval_many(&ctx, &uniq).into_iter().map(|r| r.map(|x| (x.0, f64::NAN))).collect()
        };
        let val = |i: usize| res[slot[i]];
        (0..tris.len()).map(|j| [val(3 * j), val(3 * j + 1), val(3 * j + 2)]).collect()
    }

    /// Stage 1.5 edge-aware A1u over `tris`, one scalar per corner (NaN where
    /// unread). Every mode uses the edge-aware curvature estimate (samples
    /// across a sharp edge are not curvature); the modes differ only at
    /// CREASE corners (a vertex where two CAD faces' normals differ > 20°):
    /// `Rho` reads them with the same cubic fit, `Shell` takes the shellS
    /// corner value, `Quad` refits them with a quadratic.
    /// The edge-aware curvature radius A1eq uses (in cells of THIS field's
    /// grid) at the given corners `(working-mesh triangle, corner)`: the
    /// signal a resolution gate would read at the hot spot. `tris` sets the
    /// collocation window, as for the readers.
    pub fn rho_edges(&self, work: &Part, tris: &[usize], corners: &[(usize, usize)]) -> Vec<f64> {
        let free = self.free.as_ref().expect("A1 needs the traction-free mask: call Fields::set_free");
        if tris.is_empty() {
            return vec![f64::NAN; corners.len()];
        }
        let cn = crate::a1::corner_normals(&work.mesh.tris, &work.face);
        let (sharp, _) = sharp_edges(work, &cn);
        let (mut lo, mut hi) = ([f64::MAX; 3], [f64::MIN; 3]);
        for &i in tris {
            let t = &work.mesh.tris[i];
            for k in 0..3 {
                for d in 0..3 {
                    lo[d] = lo[d].min(t[3 * k + d] as f64);
                    hi[d] = hi[d].max(t[3 * k + d] as f64);
                }
            }
        }
        let ctx = crate::a1::A1::new(&self.grid, &self.cells6, &self.mat, self.nu, self.a1, &work.mesh.tris, free, &cn, Some((lo, hi)));
        let mut au = crate::a1u::A1u::new(&ctx, &self.grid, &self.u, &self.active, self.e0, self.nu, self.a1u);
        au.edges = Some(crate::a1u::EdgeInfo { sample_face: (0..ctx.n_samples()).map(|s| work.face[ctx.sample_tri(s) as usize]).collect(), sharp });
        corners
            .iter()
            .map(|&(i, k)| {
                let t = &work.mesh.tris[i];
                au.rho_cells_face([t[3 * k] as f64, t[3 * k + 1] as f64, t[3 * k + 2] as f64], cn[3 * i + k], Some(work.face[i]))
            })
            .collect()
    }

    pub fn corner_eval_edges(&self, work: &Part, tris: &[usize], opts: &ShellOpts, mode: EdgeMode) -> Vec<[f64; 3]> {
        let free = self.free.as_ref().expect("A1 needs the traction-free mask: call Fields::set_free");
        assert_eq!(free.len(), work.mesh.tris.len(), "free mask is not over this working mesh");
        if tris.is_empty() {
            return Vec::new();
        }
        let cn = crate::a1::corner_normals(&work.mesh.tris, &work.face);
        let (sharp, crease) = sharp_edges(work, &cn);
        let (mut lo, mut hi) = ([f64::MAX; 3], [f64::MIN; 3]);
        for &i in tris {
            let t = &work.mesh.tris[i];
            for k in 0..3 {
                for d in 0..3 {
                    lo[d] = lo[d].min(t[3 * k + d] as f64);
                    hi[d] = hi[d].max(t[3 * k + d] as f64);
                }
            }
        }
        let ctx = crate::a1::A1::new(&self.grid, &self.cells6, &self.mat, self.nu, self.a1, &work.mesh.tris, free, &cn, Some((lo, hi)));
        let edge_info = || crate::a1u::EdgeInfo {
            sample_face: (0..ctx.n_samples()).map(|s| work.face[ctx.sample_tri(s) as usize]).collect(),
            sharp: sharp.clone(),
        };
        let mut au = crate::a1u::A1u::new(&ctx, &self.grid, &self.u, &self.active, self.e0, self.nu, self.a1u);
        au.edges = Some(edge_info());
        let aq = (mode == EdgeMode::Quad).then(|| {
            let mut q = crate::a1u::A1u::new(&ctx, &self.grid, &self.u, &self.active, self.e0, self.nu, crate::a1u::A1uParams { deg: 2, ..self.a1u });
            q.edges = Some(edge_info());
            q
        });
        let sh = (mode == EdgeMode::Shell).then(|| shell_smoothed(self, work, opts));
        // One evaluation per distinct (position, normal, free, face).
        type Key = ([u64; 3], [u64; 3], bool, u32);
        let mut pts: Vec<(Key, [f64; 3], [f64; 3], bool, u32, bool)> = Vec::with_capacity(3 * tris.len());
        for &i in tris {
            let t = work.mesh.tris[i];
            for k in 0..3 {
                let p = [t[3 * k] as f64, t[3 * k + 1] as f64, t[3 * k + 2] as f64];
                let n = cn[3 * i + k];
                let key = (p.map(|x| x.to_bits()), n.map(|x| x.to_bits()), free[i], work.face[i]);
                pts.push((key, p, n, free[i], work.face[i], crease[3 * i + k]));
            }
        }
        let mut order: Vec<usize> = (0..pts.len()).collect();
        order.sort_by(|&a, &b| pts[a].0.cmp(&pts[b].0).then(a.cmp(&b)));
        let mut slot = vec![0usize; pts.len()];
        let (mut main_p, mut main_f, mut main_of) = (Vec::new(), Vec::new(), Vec::new());
        let (mut cr_p, mut cr_f, mut cr_of) = (Vec::new(), Vec::new(), Vec::new());
        let mut nuniq = 0usize;
        for (j, &i) in order.iter().enumerate() {
            if j == 0 || pts[i].0 != pts[order[j - 1]].0 {
                let q = &pts[i];
                if q.5 && mode == EdgeMode::Quad {
                    cr_p.push((q.1, q.2, q.3));
                    cr_f.push(q.4);
                    cr_of.push(nuniq);
                } else if !(q.5 && mode == EdgeMode::Shell) {
                    main_p.push((q.1, q.2, q.3));
                    main_f.push(q.4);
                    main_of.push(nuniq);
                }
                nuniq += 1;
            }
            slot[i] = nuniq - 1;
        }
        let mut val: Vec<f64> = vec![f64::NAN; nuniq];
        for (r, &u) in crate::a1u::eval_many_face(&au, &main_p, &main_f).into_iter().zip(&main_of) {
            val[u] = r.map(|x| self.sc(x)).unwrap_or(f64::NAN);
        }
        if let Some(q) = &aq {
            for (r, &u) in crate::a1u::eval_many_face(q, &cr_p, &cr_f).into_iter().zip(&cr_of) {
                val[u] = r.map(|x| self.sc(x)).unwrap_or(f64::NAN);
            }
        }
        (0..tris.len())
            .map(|j| {
                std::array::from_fn(|k| {
                    let c = 3 * j + k;
                    match &sh {
                        Some(sv) if pts[c].5 => sv[3 * tris[j] + k] as f64,
                        _ => val[slot[c]],
                    }
                })
            })
            .collect()
    }

    /// A1eq through the PRODUCTION port (`filasim_core::surfrecover`), one
    /// scalar per corner of `tris` (NaN where unread) — the §28.3 port-fidelity
    /// twin of `corner_eval_edges(.., EdgeMode::Quad)`.
    pub fn corner_eval_core(&self, work: &Part, tris: &[usize]) -> Vec<[f64; 3]> {
        use filasim_core::surfrecover::{Params, Recovery, Surface};
        let free = self.free.as_ref().expect("A1 needs the traction-free mask: call Fields::set_free");
        if tris.is_empty() {
            return Vec::new();
        }
        let surf = Surface { tris: &work.mesh.tris, face: &work.face, free };
        let rec = Recovery::new(&self.grid, &self.u, &self.active, self.e0, self.nu, surf, tris, Params::default());
        rec.read()
            .into_iter()
            .map(|c| std::array::from_fn(|k| c[k].map(|x| self.sc(x.sigma)).unwrap_or(f64::NAN)))
            .collect()
    }

    fn cell_at(&self, p: [f64; 3]) -> Option<usize> {
        let g = &self.grid;
        let c = |d: usize, n: usize| -> Option<usize> {
            let f = ((p[d] - g.origin[d]) / g.h).floor();
            (f >= 0.0 && (f as usize) < n).then_some(f as usize)
        };
        Some(g.cell_index(c(0, g.nx)?, c(1, g.ny)?, c(2, g.nz)?))
    }

    /// The app's nearest-cell 3-ring search (`sample_cell_values`, verbatim
    /// logic): first solid cell found scanning shells r = 0, 1, 2.
    pub fn nearest_cell(&self, p: [f64; 3]) -> Option<usize> {
        let h = self.grid.h;
        for r in 0..3i64 {
            for dz in -r..=r {
                for dy in -r..=r {
                    for dx in -r..=r {
                        let q = [p[0] + dx as f64 * h, p[1] + dy as f64 * h, p[2] + dz as f64 * h];
                        if let Some(ci) = self.cell_at(q) {
                            if self.grid.scale[ci] > 0.0 {
                                return Some(ci);
                            }
                        }
                    }
                }
            }
        }
        None
    }

    /// The app's `sample_nodal_values` for one point: trilinear over the
    /// non-NaN nodal values, nearest-cell fallback.
    pub fn painted_at(&self, p: [f64; 3]) -> f64 {
        let g = &self.grid;
        let (mx, my) = (g.nx + 1, g.ny + 1);
        let f = |d: usize| ((p[d] - g.origin[d]) / g.h).clamp(0.0, [g.nx, g.ny, g.nz][d] as f64 - 1e-9);
        let (fx, fy, fz) = (f(0), f(1), f(2));
        let (cx, cy, cz) = (fx.floor() as usize, fy.floor() as usize, fz.floor() as usize);
        let (tx, ty, tz) = (fx - cx as f64, fy - cy as f64, fz - cz as f64);
        let (mut val, mut wsum) = (0f64, 0f64);
        for oz in 0..2 {
            for oy in 0..2 {
                for ox in 0..2 {
                    let nv = self.s1_nodal[((cz + oz) * my + (cy + oy)) * mx + (cx + ox)];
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
            val / wsum
        } else {
            self.nearest_cell(p).map(|c| self.s1_cells[c] as f64).unwrap_or(0.0)
        }
    }

    /// `VoxelRead::sigma` (surfshell_validate): active-aware trilinear of the
    /// six nodal components.
    pub fn tensor_at(&self, p: [f64; 3], f3: bool) -> Option<[f64; 6]> {
        let g = &self.grid;
        let nodal = if f3 { &self.nodal6_f3 } else { &self.nodal6 };
        let (mx, my, mz) = (g.nx + 1, g.ny + 1, g.nz + 1);
        let f = [(p[0] - g.origin[0]) / g.h, (p[1] - g.origin[1]) / g.h, (p[2] - g.origin[2]) / g.h];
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
                    if w <= 0.0 || !self.active[n] || !nodal[n][0].is_finite() {
                        continue;
                    }
                    for c in 0..6 {
                        acc[c] += w * nodal[n][c] as f64;
                    }
                    wsum += w;
                }
            }
        }
        (wsum > 1e-12).then(|| std::array::from_fn(|c| acc[c] / wsum))
    }

    /// Cell centre of cell `ci`.
    pub fn centre(&self, ci: usize) -> [f64; 3] {
        let g = &self.grid;
        let (cx, cy, cz) = (ci % g.nx, (ci / g.nx) % g.ny, ci / (g.nx * g.ny));
        [
            g.origin[0] + (cx as f64 + 0.5) * g.h,
            g.origin[1] + (cy as f64 + 0.5) * g.h,
            g.origin[2] + (cz as f64 + 0.5) * g.h,
        ]
    }

    /// Solid cells "under" a set of triangles: the cell holding each of a
    /// dense set of surface points (spacing ≤ h/4), or the nearest solid one.
    /// Sorted, deduplicated (deterministic).
    pub fn cells_under(&self, tris: &[[f32; 9]]) -> Vec<usize> {
        let h = self.grid.h;
        let mut out = Vec::new();
        for t in tris {
            let a = [t[0] as f64, t[1] as f64, t[2] as f64];
            let b = [t[3] as f64, t[4] as f64, t[5] as f64];
            let c = [t[6] as f64, t[7] as f64, t[8] as f64];
            let len = |p: [f64; 3], q: [f64; 3]| ((p[0] - q[0]).powi(2) + (p[1] - q[1]).powi(2) + (p[2] - q[2]).powi(2)).sqrt();
            let n = ((len(a, b).max(len(b, c)).max(len(c, a)) / (0.25 * h)).ceil() as usize).max(1);
            for i in 0..=n {
                for j in 0..=(n - i) {
                    let (u, v) = (i as f64 / n as f64, j as f64 / n as f64);
                    let w = 1.0 - u - v;
                    let p = [
                        w * a[0] + u * b[0] + v * c[0],
                        w * a[1] + u * b[1] + v * c[1],
                        w * a[2] + u * b[2] + v * c[2],
                    ];
                    if let Some(ci) = self.nearest_cell(p) {
                        out.push(ci);
                    }
                }
            }
        }
        out.sort_unstable();
        out.dedup();
        out
    }
}

/// Stage 1.5 crease handling at sharp CAD edges, see
/// [`Fields::corner_eval_edges`].
#[derive(Clone, Copy, PartialEq, Debug)]
pub enum EdgeMode {
    Rho,
    Shell,
    Quad,
}

/// Sharp edges of the working mesh: the CAD face pairs whose corner normals
/// differ by more than 20° at a shared vertex (a tangent fillet joint is not
/// one), sorted, and per corner whether it sits on such an edge.
/// Deterministic: vertices welded by sorting quantized positions.
pub fn sharp_edges(work: &Part, cn: &[[f64; 3]]) -> (Vec<(u32, u32)>, Vec<bool>) {
    let tris = &work.mesh.tris;
    let (mut lo, mut hi) = ([f64::MAX; 3], [f64::MIN; 3]);
    for t in tris {
        for k in 0..3 {
            for d in 0..3 {
                lo[d] = lo[d].min(t[3 * k + d] as f64);
                hi[d] = hi[d].max(t[3 * k + d] as f64);
            }
        }
    }
    let diag = ((hi[0] - lo[0]).powi(2) + (hi[1] - lo[1]).powi(2) + (hi[2] - lo[2]).powi(2)).sqrt().max(1e-12);
    let q = diag * 1e-7;
    let mut ent: Vec<([i64; 3], usize)> = Vec::with_capacity(3 * tris.len());
    for (ti, t) in tris.iter().enumerate() {
        for k in 0..3 {
            let key = std::array::from_fn(|d| ((t[3 * k + d] as f64 - lo[d]) / q).round() as i64);
            ent.push((key, 3 * ti + k));
        }
    }
    ent.sort_unstable();
    let cos20 = 20f64.to_radians().cos();
    let mut pairs = Vec::new();
    let mut crease = vec![false; 3 * tris.len()];
    let mut i = 0;
    while i < ent.len() {
        let mut j = i;
        while j < ent.len() && ent[j].0 == ent[i].0 {
            j += 1;
        }
        for a in i..j {
            for b in (a + 1)..j {
                let (ca, cb) = (ent[a].1, ent[b].1);
                let (fa, fb) = (work.face[ca / 3], work.face[cb / 3]);
                let (na, nb) = (cn[ca], cn[cb]);
                if fa != fb && na[0] * nb[0] + na[1] * nb[1] + na[2] * nb[2] < cos20 {
                    pairs.push((fa.min(fb), fa.max(fb)));
                    crease[ca] = true;
                    crease[cb] = true;
                }
            }
        }
        i = j;
    }
    pairs.sort_unstable();
    pairs.dedup();
    (pairs, crease)
}

/// Read one method over the feature triangles of the working mesh. Point
/// readers sample every vertex of every feature triangle; `cells*` sample
/// the cells under them; `shell` reads one value per triangle (centroid).
pub fn read(method: &str, f: &Fields, work: &Part, feature: &[usize], opts: &ShellOpts) -> Vec<Sample> {
    let ftris: Vec<[f32; 9]> = feature.iter().map(|&i| work.mesh.tris[i]).collect();
    let verts = || -> Vec<[f64; 3]> {
        let mut v = Vec::with_capacity(ftris.len() * 3);
        for t in &ftris {
            for k in 0..3 {
                v.push([t[3 * k] as f64, t[3 * k + 1] as f64, t[3 * k + 2] as f64]);
            }
        }
        v
    };
    match method {
        "cells" | "cellsF3" => {
            let src = if method == "cells" { &f.s1_cells } else { &f.s1_cells_f3 };
            f.cells_under(&ftris)
                .into_iter()
                .filter(|&c| src[c].is_finite())
                .map(|c| Sample { p: f.centre(c), v: src[c] as f64, s: [0.0; 6] })
                .collect()
        }
        // Point readers return EXACTLY one sample per vertex (NaN where the
        // reader has no value) so callers can index samples by vertex.
        "nearest" => verts()
            .into_iter()
            .map(|p| Sample { p, v: f.nearest_cell(p).map(|c| f.s1_cells[c] as f64).unwrap_or(f64::NAN), s: [0.0; 6] })
            .collect(),
        "painted" => verts().into_iter().map(|p| Sample { p, v: f.painted_at(p), s: [0.0; 6] }).collect(),
        "mapT" | "mapF3" => verts()
            .into_iter()
            .map(|p| match f.tensor_at(p, method == "mapF3") {
                Some(s) => Sample { p, v: f.sc(s), s },
                None => Sample { p, v: f64::NAN, s: [f64::NAN; 6] },
            })
            .collect(),
        "shell" => {
            let sf = shell_stress(&f.grid, &f.u, &f.active, &ftris, opts);
            ftris
                .iter()
                .zip(&sf.tris)
                .filter(|(_, st)| st.ok)
                .map(|(t, st)| {
                    let s: [f64; 6] = std::array::from_fn(|c| st.sigma[c] as f64);
                    Sample { p: centroid(t), v: f.sc(s), s }
                })
                .collect()
        }
        "A1" | "A1u" => {
            let res = f.corner_eval(work, feature, method == "A1u");
            let mut out = Vec::with_capacity(feature.len() * 3);
            for (j, &i) in feature.iter().enumerate() {
                let t = &work.mesh.tris[i];
                for k in 0..3 {
                    let p = [t[3 * k] as f64, t[3 * k + 1] as f64, t[3 * k + 2] as f64];
                    out.push(match res[j][k] {
                        Some(s) => Sample { p, v: f.sc(s), s },
                        None => Sample { p, v: f64::NAN, s: [f64::NAN; 6] },
                    });
                }
            }
            out
        }
        "A1e" | "A1es" | "A1eq" | "A1eqc" => {
            let v = if method == "A1eqc" { f.corner_eval_core(work, feature) } else { f.corner_eval_edges(work, feature, opts, edge_mode(method)) };
            let mut out = Vec::with_capacity(feature.len() * 3);
            for (j, &i) in feature.iter().enumerate() {
                let t = &work.mesh.tris[i];
                for k in 0..3 {
                    out.push(Sample { p: [t[3 * k] as f64, t[3 * k + 1] as f64, t[3 * k + 2] as f64], v: v[j][k], s: [0.0; 6] });
                }
            }
            out
        }
        // A1h: A1u where the local curvature radius is resolved (ρ ≥ A1H_RHO
        // cells), the default surface chip (shellS) below that.
        "A1h" => {
            let v = f.a1h_corners(work, feature, opts);
            let mut out = Vec::with_capacity(feature.len() * 3);
            for (j, &i) in feature.iter().enumerate() {
                let t = &work.mesh.tris[i];
                for k in 0..3 {
                    out.push(Sample { p: [t[3 * k] as f64, t[3 * k + 1] as f64, t[3 * k + 2] as f64], v: v[j][k], s: [0.0; 6] });
                }
            }
            out
        }
        // A3: value only (Sankar rank extrapolation over the cells under the
        // feature); reported at the raw maximum's cell, location meaningless.
        "A3" => {
            let cells = f.cells_under(&ftris);
            let vals: Vec<f64> = cells.iter().map(|&c| f.s1_cells[c] as f64).filter(|v| v.is_finite()).collect();
            let at = cells.iter().copied().filter(|&c| f.s1_cells[c].is_finite()).max_by(|&a, &b| f.s1_cells[a].partial_cmp(&f.s1_cells[b]).unwrap());
            match (crate::a1::a3_extrapolate(&vals, 8.0), at) {
                (Some(v), Some(c)) => vec![Sample { p: f.centre(c), v, s: [0.0; 6] }],
                _ => Vec::new(),
            }
        }
        "shellS" => {
            let corner = shell_smoothed(f, work, opts);
            let mut out = Vec::with_capacity(feature.len() * 3);
            for &i in feature {
                let t = &work.mesh.tris[i];
                for k in 0..3 {
                    out.push(Sample { p: [t[3 * k] as f64, t[3 * k + 1] as f64, t[3 * k + 2] as f64], v: corner[3 * i + k] as f64, s: [0.0; 6] });
                }
            }
            out
        }
        other => panic!("unknown method {other}"),
    }
}

fn edge_mode(method: &str) -> EdgeMode {
    match method {
        "A1es" => EdgeMode::Shell,
        "A1eq" => EdgeMode::Quad,
        _ => EdgeMode::Rho,
    }
}

/// The app's default surface reading: shell on every working-mesh triangle,
/// tensors averaged to the corners (area-weighted, 30° crease), σ₁ per corner.
pub fn shell_smoothed(f: &Fields, work: &Part, opts: &ShellOpts) -> Vec<f32> {
    use filasim_core::surfshell::{corner_values, smooth_to_corners, CREASE_COS};
    let sf = shell_stress(&f.grid, &f.u, &f.active, &work.mesh.tris, opts);
    let corners = smooth_to_corners(&work.mesh.tris, &sf, CREASE_COS);
    corner_values(&corners, f.kind(), opts)
}

/// Per-vertex (or per-triangle for the shell) values over ALL working-mesh
/// triangles in `tris`, for the surface images. Returns 3 values per triangle.
pub fn surface_values(method: &str, f: &Fields, work: &Part, tris: &[usize], feature_mask: &[bool], opts: &ShellOpts) -> Vec<[f64; 3]> {
    let mesh = &work.mesh;
    match method {
        "shell" => {
            let sel: Vec<[f32; 9]> = tris.iter().map(|&i| mesh.tris[i]).collect();
            let sf = shell_stress(&f.grid, &f.u, &f.active, &sel, opts);
            sf.tris
                .iter()
                .zip(tris)
                .map(|(st, &i)| {
                    if st.ok && feature_mask[i] {
                        let s: [f64; 6] = std::array::from_fn(|c| st.sigma[c] as f64);
                        let v = f.sc(s);
                        [v; 3]
                    } else if st.ok {
                        let s: [f64; 6] = std::array::from_fn(|c| st.sigma[c] as f64);
                        let v = f.sc(s);
                        [v; 3]
                    } else {
                        [f64::NAN; 3]
                    }
                })
                .collect()
        }
        "A1h" => f.a1h_corners(work, tris, opts),
        "A1e" | "A1es" | "A1eq" => f.corner_eval_edges(work, tris, opts, edge_mode(method)),
        "A1eqc" => f.corner_eval_core(work, tris),
        "A1" | "A1u" => f
            .corner_eval(work, tris, method == "A1u")
            .into_iter()
            .map(|c| std::array::from_fn(|k| c[k].map(|s| f.sc(s)).unwrap_or(f64::NAN)))
            .collect(),
        "shellS" => {
            let corner = shell_smoothed(f, work, opts);
            tris.iter().map(|&i| [corner[3 * i] as f64, corner[3 * i + 1] as f64, corner[3 * i + 2] as f64]).collect()
        }
        _ => tris
            .iter()
            .map(|&i| {
                let t = &mesh.tris[i];
                std::array::from_fn(|k| {
                    let p = [t[3 * k] as f64, t[3 * k + 1] as f64, t[3 * k + 2] as f64];
                    match method {
                        "cells" | "nearest" => f.nearest_cell(p).map(|c| f.s1_cells[c] as f64).unwrap_or(f64::NAN),
                        "cellsF3" => f.nearest_cell(p).map(|c| f.s1_cells_f3[c] as f64).unwrap_or(f64::NAN),
                        "painted" => f.painted_at(p),
                        "mapT" => f.tensor_at(p, false).map(|s| f.sc(s)).unwrap_or(f64::NAN),
                        "mapF3" => f.tensor_at(p, true).map(|s| f.sc(s)).unwrap_or(f64::NAN),
                        _ => f64::NAN,
                    }
                })
            })
            .collect(),
    }
}

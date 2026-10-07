// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 Stefan Hermann (CNC Kitchen) <stefan@cnckitchen.com>

//! SURFACE-SHELL stress (DESIGN §27.6) — read the stress on the exact CAD
//! surface instead of on the voxel staircase.
//!
//! The idea, and its honest limits. A constant-strain triangle laid on the part
//! surface has three vertices; sampling the hex solve's displacement field at
//! them gives the two in-plane derivatives of `u` — and *only* those two. The
//! third, `∂u/∂n`, is exactly the derivative the voxel read-back computes worst:
//! it is one-sided at a boundary cell, taken across a cut whose occupancy is a
//! smeared fraction, and it is what the staircase corrupts. This module throws
//! it away and replaces it with the one thing that is known exactly on an outer
//! surface — that it carries no traction:
//!
//! ```text
//!   σ·n = 0   ⇒   σ_nn = σ_nt = σ_ns = 0
//! ```
//!
//! For an isotropic material that closes the state with the textbook PLANE
//! STRESS law in the tangent frame; no 3×3 solve, no through-thickness unknown.
//! Note it is plane STRESS, not plane strain: plane strain sets ε_nn = 0, which
//! manufactures σ_nn = λ(ε_tt + ε_ss) on a face that by definition carries none,
//! and inflates σ₁ by ~ν/(1−ν) of the in-plane sum.
//!
//! **What this does and does not buy.** It does NOT add resolution — the
//! displacement field is the driver's, and differentiating its trilinear
//! interpolant on finer triangles resamples it rather than refining it. A
//! feature the hex mesh cannot see stays invisible. What it buys is
//! (a) evaluation on the true surface rather than on the staircase, and
//! (b) an exactly traction-free stress state there, which the voxel field can
//! only enforce for normals quantized to ±x/±y/±z (`tests/surfstress.rs`
//! measures the residual this leaves). Pair it with a `submodel` run and both
//! corrections apply at once.
//!
//! **Why solid isotropic material even on an as-printed result.** The surface
//! of a printed part is wall — solid extrusion. In-plane, the wall and the
//! infill beneath it are in PARALLEL and share the tangential strain, so the
//! wall carries `E_solid · ε_tangential` while the homogenized cell carries
//! `E_eff · ε_tangential`. Feeding the homogenized strain through the solid law
//! is therefore the stress in the actual wall filament, not a smeared fiction —
//! which is the number a user comparing against a tensile datasheet wants. The
//! consequence, stated plainly on the card: this reads HIGHER than the cell
//! field on an as-printed result by roughly `E_solid / E_eff`, and the two are
//! not interchangeable.

use crate::strength::{sf_from_stress, StrengthSpec};
use crate::stress::principals;
use crate::VoxelGrid;

/// Solid-material constants the shell elements use. Deliberately NOT the cell's
/// effective modulus — see the module note on wall/infill iso-strain.
#[derive(Clone, Copy, Debug)]
pub struct ShellOpts {
    /// Solid Young's modulus (MPa).
    pub e0: f64,
    pub nu: f64,
    /// Allowables for the safety-factor field; `None` skips it.
    pub strength: Option<StrengthSpec>,
    /// The two sampling depths below the surface, in units of the grid's `h`.
    /// See [`DEPTH`] for why this is not simply `(0.0, _)`.
    pub depth: (f64, f64),
    /// Largest sideways nudge, in units of `h`, allowed when an element on a
    /// RIM cannot be read where it stands. See [`RIM_SHIFT`]. Zero disables it
    /// and those elements stay blank.
    pub rim_shift: f64,
}

/// Where the tangential strain is actually sampled, in cells below the surface,
/// and the single most important number in this module.
///
/// **Sampling ON the surface does not work**, and the failure is not subtle: it
/// reads the Ansys fillet 25 % HIGH off a mesh that cannot resolve the fillet at
/// all. Two reasons, both structural:
///
/// * A surface vertex sits in a CUT cell. Its trilinear support includes nodes
///   that touch nothing but void, so the sampler has to renormalize over the
///   active ones — and the active set *changes from vertex to vertex*. Two
///   corners of one triangle then read two differently-extrapolated fields, and
///   the difference lands in the gradient as pure fiction.
/// * A cut cell is an ERSATZ soft continuum, not the material. Its strain is not
///   the material's strain even after `material_factor` divides the occupancy
///   back out — which is precisely why the cell read-back runs F3
///   (`stress::recover_surface`: throw the boundary cells away, fit from the
///   clean interior).
///
/// So this does the same thing one derivative earlier. The triangle is sampled
/// at two depths where the trilinear support is FULLY active, and the tangential
/// strain — which varies linearly through the thickness in bending, the case
/// that matters — is linearly extrapolated back to the surface:
///
/// ```text
///   ε(0) = ε(d₁)·d₂/(d₂−d₁) − ε(d₂)·d₁/(d₂−d₁)
/// ```
///
/// The extrapolation is EXACT for any field whose tangential strain is linear in
/// depth, so both the constant-strain patch tests and beam bending come back
/// exact; sampling at one depth instead would shave a bending peak by `d/R`.
pub const DEPTH: (f64, f64) = (0.5, 1.5);

/// How far an unreadable element may be nudged SIDEWAYS, in units of `h`.
///
/// The elements that read nothing are not scattered — they sit on RIMS, where
/// one CAD face meets another. An end-cap triangle at the outer rim of a round
/// bar is the clean example: its normal is the cap's, so [`DEPTH`] carries the
/// probe along the axis, away from the cap and straight down the cylinder it is
/// touching. The staircase refusing it belongs to the NEIGHBOURING face, and no
/// amount of depth escapes a boundary the probe is running parallel to.
/// Measured on the real STEP tessellation: going from (0.5, 1.5) to (2.5, 3.5)
/// recovers **zero** of them at every h, while dragging the referenced fillet
/// peak from −11 % to −55 %. Depth is the wrong axis.
///
/// So the element is instead translated RIGIDLY within its own tangent plane —
/// eight directions, growing radius, nearest hit wins — until both depth probes
/// have full support. What comes back is the surface stress a fraction of a
/// cell away along the same face, which for a field that is smooth over one
/// element is the element's own value.
///
/// Two properties make this safe rather than a fudge:
///
/// * The shift is the SAME for both depth samples, so their difference is still
///   purely normal and the depth extrapolation is untouched.
/// * The shift is the same for all three vertices — a rigid translation. A
///   per-vertex shift would deform the triangle and manufacture strain out of
///   nothing, which is the same trap [`sample_full`] exists to avoid.
///
/// It does NOT invent a value where the solve has no material: if no shift in
/// range finds support, the element stays blank. And on a sharp convex rim the
/// shifted read is the value just off the edge, so a genuine edge concentration
/// is under-reported — the reason this is capped at a fraction of a cell rather
/// than allowed to wander.
pub const RIM_SHIFT: f64 = 1.0;

impl ShellOpts {
    /// The shipping configuration: solid material, default sampling depths.
    pub fn new(e0: f64, nu: f64, strength: Option<StrengthSpec>) -> Self {
        Self { e0, nu, strength, depth: DEPTH, rim_shift: RIM_SHIFT }
    }
}

/// A triangle whose shape makes its constant-strain gradient untrustworthy is
/// dropped rather than reported. The measure is the ratio of the longest edge
/// squared to (4/√3)·area — 1.0 for an equilateral triangle, growing without
/// bound as a triangle degenerates into a sliver. Clipping a good CAD mesh to a
/// box necessarily makes slivers along the box faces; those are display
/// geometry, not measurement geometry.
pub const MAX_ASPECT: f64 = 20.0;

/// One surface element's reading.
#[derive(Clone, Copy, Debug)]
pub struct ShellTri {
    /// Stress in the GLOBAL frame, Voigt order [xx, yy, zz, xy, yz, zx].
    /// All-NaN when the element was skipped.
    pub sigma: [f32; 6],
    pub area: f32,
    /// Outward normal as wound (CCW = outward, the mesh convention).
    pub normal: [f32; 3],
    /// Did this element produce a reading?
    pub ok: bool,
}

impl ShellTri {
    fn skipped() -> Self {
        Self { sigma: [f32::NAN; 6], area: 0.0, normal: [0.0; 3], ok: false }
    }
}

/// Why elements were dropped, and how the mesh sits against the grid — the
/// numbers that say whether the reading may be believed. A surface shell has no
/// solve and therefore no residual to report; THIS is its diagnostic.
#[derive(Clone, Copy, Debug, Default)]
pub struct ShellQuality {
    pub tris_total: usize,
    pub tris_ok: usize,
    /// Dropped: no active node supported the displacement sample (the triangle
    /// sits outside the grid's material — a voxelization that lost the feature).
    pub skipped_unsupported: usize,
    /// Dropped: sliver or zero area (see [`MAX_ASPECT`]).
    pub skipped_sliver: usize,
    /// Read only after a sideways nudge (see [`RIM_SHIFT`]) — rim elements
    /// reporting their neighbour-a-fraction-of-a-cell-away value. Worth
    /// disclosing: these are the ones that under-report a sharp edge.
    pub shifted: usize,
    /// Largest nudge actually used, in units of `h`.
    pub shift_max: f64,
    /// Edge length in units of the grid's `h`, over the elements that reported.
    /// Well under 1 means the element differentiates INSIDE one hex cell and
    /// the field it sees is the cell's own trilinear one; well over 1 means it
    /// averages across cells and washes the peak out. The honest window is
    /// roughly 0.2 … 1.5.
    pub edge_h_min: f64,
    pub edge_h_mean: f64,
    pub edge_h_max: f64,
    /// Largest |σ·n| / max|σ| left over. Zero BY CONSTRUCTION here (that is the
    /// point), kept so a caller can assert it and catch a frame-rotation bug.
    pub traction_residual: f64,
}

/// The field over a triangle set.
#[derive(Clone, Debug)]
pub struct ShellField {
    pub tris: Vec<ShellTri>,
    pub quality: ShellQuality,
}

impl ShellField {
    /// Per-element scalar of the named kind, NaN where the element was skipped.
    /// Kinds mirror [`crate::stress::FieldKind`]'s stress family plus `sf`.
    pub fn values(&self, kind: &str, opts: &ShellOpts) -> Vec<f32> {
        self.tris
            .iter()
            .map(|t| {
                if !t.ok {
                    return f32::NAN;
                }
                let s = [
                    t.sigma[0] as f64,
                    t.sigma[1] as f64,
                    t.sigma[2] as f64,
                    t.sigma[3] as f64,
                    t.sigma[4] as f64,
                    t.sigma[5] as f64,
                ];
                scalar_of(s, kind, opts) as f32
            })
            .collect()
    }

    /// The extreme over the elements that reported — max for a stress, min for
    /// a safety factor — with the element it came from.
    pub fn extreme(&self, kind: &str, opts: &ShellOpts) -> Option<(f64, usize)> {
        let is_sf = kind == "sf";
        self.values(kind, opts)
            .into_iter()
            .enumerate()
            .filter(|(_, v)| v.is_finite())
            .fold(None, |best: Option<(f64, usize)>, (i, v)| match best {
                Some(b) if (is_sf && b.0 <= v as f64) || (!is_sf && b.0 >= v as f64) => Some(b),
                _ => Some((v as f64, i)),
            })
    }
}

/// One scalar from a stress tensor. Shares `principals` with the cell path so
/// σ₁ means the same thing in both readings.
pub fn scalar_of(s: [f64; 6], kind: &str, opts: &ShellOpts) -> f64 {
    match kind {
        "sf" => match opts.strength {
            // A shell element is solid wall: material factor 1.
            Some(spec) => sf_from_stress(s, &spec, 1.0),
            None => f64::NAN,
        },
        "vm" | "svm" => {
            let p = 0.5
                * ((s[0] - s[1]).powi(2) + (s[1] - s[2]).powi(2) + (s[2] - s[0]).powi(2))
                + 3.0 * (s[3] * s[3] + s[4] * s[4] + s[5] * s[5]);
            let vm = p.sqrt();
            // `svm` is the SIGNED von Mises the display uses: the magnitude,
            // carrying the sign of the trace.
            if kind == "svm" && s[0] + s[1] + s[2] < 0.0 {
                -vm
            } else {
                vm
            }
        }
        "sxx" => s[0],
        "syy" => s[1],
        "szz" => s[2],
        "sxy" => s[3],
        "syz" => s[4],
        "szx" => s[5],
        "s2" => principals(s)[1],
        "s3" => principals(s)[2],
        // σ₁ (max principal) is the default — the quantity a textbook Kt and a
        // max-normal-stress check are defined on.
        _ => principals(s)[0],
    }
}

/// Compute the surface-shell stress for a triangle soup (9 f32 per triangle,
/// the mesh's own layout) against a nodal displacement field.
///
/// `active` is [`crate::solve::active_nodes`] for `grid` — the same
/// active-aware interpolation the submodel's cut-face driver uses, so a vertex
/// lying a hair outside the voxel hull still reads the material it belongs to
/// instead of being diluted toward zero.
pub fn shell_stress(
    grid: &VoxelGrid,
    u: &[f32],
    active: &[bool],
    tris: &[[f32; 9]],
    opts: &ShellOpts,
) -> ShellField {
    let mut out = Vec::with_capacity(tris.len());
    let mut q = ShellQuality {
        tris_total: tris.len(),
        edge_h_min: f64::INFINITY,
        edge_h_max: 0.0,
        ..Default::default()
    };
    let mut edge_sum = 0.0;
    for t in tris {
        let p = [
            [t[0] as f64, t[1] as f64, t[2] as f64],
            [t[3] as f64, t[4] as f64, t[5] as f64],
            [t[6] as f64, t[7] as f64, t[8] as f64],
        ];
        let a = sub(p[1], p[0]);
        let b = sub(p[2], p[0]);
        let cr = cross(a, b);
        let twice_area = norm(cr);
        let area = 0.5 * twice_area;
        let emax = norm(a).max(norm(b)).max(norm(sub(p[2], p[1])));
        // (4/√3)·area is the area of an equilateral triangle with edge `emax`.
        let aspect = if area > 0.0 { emax * emax / (2.309401076758503 * area) } else { f64::MAX };
        if !(aspect <= MAX_ASPECT) || twice_area <= 0.0 {
            q.skipped_sliver += 1;
            out.push(ShellTri::skipped());
            continue;
        }
        let n = [cr[0] / twice_area, cr[1] / twice_area, cr[2] / twice_area];

        // Tangent frame: e1 along the first edge, e2 completing it right-handed.
        // Translating the element along −n leaves all of this unchanged, which
        // is what makes the two depth samples directly comparable.
        let l1 = norm(a);
        let e1 = [a[0] / l1, a[1] / l1, a[2] / l1];
        let e2 = cross(n, e1);
        // The third vertex in that frame. y2 ≠ 0 is guaranteed by the aspect
        // gate above (a zero would mean three collinear points).
        let x2 = dot(b, e1);
        let y2 = dot(b, e2);

        // In-plane strains at one depth below the surface. ∂u/∂n is never
        // formed: the traction condition stands in for it.
        let strain_at = |depth: f64, shift: [f64; 3]| -> Option<[f64; 3]> {
            let off = depth * grid.h;
            let at = |v: [f64; 3]| {
                sample_full(grid, u, active, [
                    v[0] - off * n[0] + shift[0],
                    v[1] - off * n[1] + shift[1],
                    v[2] - off * n[2] + shift[2],
                ])
            };
            let (u0, u1, u2) = (at(p[0])?, at(p[1])?, at(p[2])?);
            // Constant-strain gradient: u is linear over the element, so
            //   ∂u/∂ξ · l1            = u1 − u0
            //   ∂u/∂ξ · x2 + ∂u/∂η·y2 = u2 − u0
            let d1 = sub(u1, u0);
            let d2 = sub(u2, u0);
            let du_dxi = [d1[0] / l1, d1[1] / l1, d1[2] / l1];
            let du_deta = [
                (d2[0] - x2 * du_dxi[0]) / y2,
                (d2[1] - x2 * du_dxi[1]) / y2,
                (d2[2] - x2 * du_dxi[2]) / y2,
            ];
            Some([
                dot(du_dxi, e1),
                dot(du_deta, e2),
                dot(du_dxi, e2) + dot(du_deta, e1),
            ])
        };
        let (da, db) = opts.depth;
        // Where it stands first; only a rim element pays for the search below.
        // Radii step by a quarter cell — a staircase corner retreats by at most
        // √3/2·h, so `RIM_SHIFT` cells of search covers every rim that has
        // material behind it at all.
        let mut found = strain_at(da, [0.0; 3]).zip(strain_at(db, [0.0; 3])).map(|p| (p, 0.0));
        if found.is_none() && opts.rim_shift > 0.0 {
            let mut r = 0.25;
            'search: while r <= opts.rim_shift + 1e-9 {
                for k in 0..8 {
                    let th = std::f64::consts::PI * 0.25 * k as f64;
                    let (c, s) = (th.cos() * r * grid.h, th.sin() * r * grid.h);
                    let sh = [
                        c * e1[0] + s * e2[0],
                        c * e1[1] + s * e2[1],
                        c * e1[2] + s * e2[2],
                    ];
                    if let (Some(a), Some(b)) = (strain_at(da, sh), strain_at(db, sh)) {
                        found = Some(((a, b), r));
                        break 'search;
                    }
                }
                r += 0.25;
            }
        }
        let ((ea, eb), used) = match found {
            Some(f) => f,
            None => {
                q.skipped_unsupported += 1;
                out.push(ShellTri::skipped());
                continue;
            }
        };
        if used > 0.0 {
            q.shifted += 1;
            q.shift_max = q.shift_max.max(used);
        }
        // Linear extrapolation to depth 0 (see `DEPTH`).
        let (wa, wb) = (db / (db - da), da / (db - da));
        let e_xi = wa * ea[0] - wb * eb[0];
        let e_eta = wa * ea[1] - wb * eb[1];
        let g_xi_eta = wa * ea[2] - wb * eb[2];

        // Plane stress in the tangent frame (σ_nn = σ_nξ = σ_nη = 0).
        let f = opts.e0 / (1.0 - opts.nu * opts.nu);
        let s_xi = f * (e_xi + opts.nu * e_eta);
        let s_eta = f * (e_eta + opts.nu * e_xi);
        let s_xi_eta = 0.5 * opts.e0 / (1.0 + opts.nu) * g_xi_eta;

        // Back to the global frame: σ = σ_ξξ e1⊗e1 + σ_ηη e2⊗e2
        //                             + σ_ξη (e1⊗e2 + e2⊗e1).
        let comp = |i: usize, j: usize| -> f64 {
            s_xi * e1[i] * e1[j]
                + s_eta * e2[i] * e2[j]
                + s_xi_eta * (e1[i] * e2[j] + e2[i] * e1[j])
        };
        let sigma = [
            comp(0, 0) as f32,
            comp(1, 1) as f32,
            comp(2, 2) as f32,
            comp(0, 1) as f32,
            comp(1, 2) as f32,
            comp(2, 0) as f32,
        ];

        let eh = emax / grid.h;
        q.edge_h_min = q.edge_h_min.min(eh);
        q.edge_h_max = q.edge_h_max.max(eh);
        edge_sum += eh;
        q.tris_ok += 1;
        // Free by construction; measured anyway so a frame bug cannot hide.
        let s = [
            sigma[0] as f64,
            sigma[1] as f64,
            sigma[2] as f64,
            sigma[3] as f64,
            sigma[4] as f64,
            sigma[5] as f64,
        ];
        let tn = [
            s[0] * n[0] + s[3] * n[1] + s[5] * n[2],
            s[3] * n[0] + s[1] * n[1] + s[4] * n[2],
            s[5] * n[0] + s[4] * n[1] + s[2] * n[2],
        ];
        let smax = s.iter().fold(0f64, |m, v| m.max(v.abs()));
        if smax > 0.0 {
            q.traction_residual = q.traction_residual.max(norm(tn) / smax);
        }
        out.push(ShellTri {
            sigma,
            area: area as f32,
            normal: [n[0] as f32, n[1] as f32, n[2] as f32],
            ok: true,
        });
    }
    if q.tris_ok > 0 {
        q.edge_h_mean = edge_sum / q.tris_ok as f64;
    } else {
        q.edge_h_min = 0.0;
    }
    ShellField { tris: out, quality: q }
}

/// Smoothing crease: elements whose normals are within this angle of each other
/// average together, elements across a sharper edge do not. 30°.
///
/// A constant-strain field is piecewise constant by construction, so it needs
/// the same nodal averaging the cell path gets from `recover_nodal` — a flat
/// element per triangle is honest but reads as facets, not as a field. What it
/// must NOT do is average across a CAD feature edge: the stress really is
/// discontinuous there, and blurring it would put a value on screen that no
/// element reported. Hence per-CORNER smoothing groups rather than one value per
/// welded vertex.
pub const CREASE_COS: f64 = 0.866_025_403_784_438_6;

/// Position quantum for welding a triangle soup back into shared vertices.
/// meshStep emits an INDEXED mesh, so coincident corners are bit-identical and
/// this only has to defend against the soup round-trip.
const WELD_Q: f64 = 1e-5;

/// Area-weighted smoothing of the element tensors onto shared vertices,
/// evaluated per CORNER so feature edges survive (see [`CREASE_COS`]).
///
/// Returns three tensors per triangle — the layout the renderer wants, and the
/// same one `sample_nodal_values` produces for the cell path. A skipped element
/// contributes nothing and its own corners come back NaN.
///
/// The TENSOR is averaged and the scalar derived afterwards, not the other way
/// round: σ₁ and von Mises are nonlinear in σ, so averaging the scalar would
/// report a value that no stress state produces.
pub fn smooth_to_corners(tris: &[[f32; 9]], f: &ShellField, crease_cos: f64) -> Vec<[f32; 6]> {
    use std::collections::HashMap;
    let key = |x: f32, y: f32, z: f32| -> [i64; 3] {
        [
            (x as f64 / WELD_Q).round() as i64,
            (y as f64 / WELD_Q).round() as i64,
            (z as f64 / WELD_Q).round() as i64,
        ]
    };
    // Welded vertex -> incident element indices.
    let mut at: HashMap<[i64; 3], Vec<u32>> = HashMap::with_capacity(tris.len());
    for (i, t) in tris.iter().enumerate() {
        for v in 0..3 {
            at.entry(key(t[3 * v], t[3 * v + 1], t[3 * v + 2]))
                .or_default()
                .push(i as u32);
        }
    }
    let mut out = vec![[f32::NAN; 6]; tris.len() * 3];
    for (i, t) in tris.iter().enumerate() {
        let me = &f.tris[i];
        if !me.ok {
            continue;
        }
        let n0 = [me.normal[0] as f64, me.normal[1] as f64, me.normal[2] as f64];
        for v in 0..3 {
            let Some(inc) = at.get(&key(t[3 * v], t[3 * v + 1], t[3 * v + 2])) else { continue };
            let (mut acc, mut w) = ([0f64; 6], 0f64);
            for &j in inc {
                let o = &f.tris[j as usize];
                if !o.ok {
                    continue;
                }
                let d = n0[0] * o.normal[0] as f64
                    + n0[1] * o.normal[1] as f64
                    + n0[2] * o.normal[2] as f64;
                if d < crease_cos {
                    continue; // across a feature edge — a different surface
                }
                let a = o.area as f64;
                for c in 0..6 {
                    acc[c] += a * o.sigma[c] as f64;
                }
                w += a;
            }
            if w > 0.0 {
                for c in 0..6 {
                    out[3 * i + v][c] = (acc[c] / w) as f32;
                }
            }
        }
    }
    out
}

/// One scalar per corner from [`smooth_to_corners`]'s tensors.
pub fn corner_values(corners: &[[f32; 6]], kind: &str, opts: &ShellOpts) -> Vec<f32> {
    corners
        .iter()
        .map(|s| {
            if s[0].is_nan() {
                return f32::NAN;
            }
            let v = [
                s[0] as f64, s[1] as f64, s[2] as f64, s[3] as f64, s[4] as f64, s[5] as f64,
            ];
            scalar_of(v, kind, opts) as f32
        })
        .collect()
}

/// Which elements a reading may come from — the surface analogue of §27
/// dec. 12's scored-cell set.
///
/// * `keep[i] = false` for a triangle touching an ARTIFICIAL cut face of the
///   box (one flagged in `open`), within `margin` of it. Those elements sit in
///   the penalty-spring layer, exactly like the two-cell shell the voxel path
///   excludes. A face that is NOT open is the part's own free surface and is
///   the very thing being measured, so nothing is dropped there.
/// * `cell_excluded` blanks elements whose centroid falls in an excluded cell
///   ([`crate::strength::bc_exclusion`] — a re-attached support concentrates
///   harder at the finer h, so without this the reading finds its own
///   singularity).
pub fn scored_tris(
    grid: &VoxelGrid,
    tris: &[[f32; 9]],
    lo: [f64; 3],
    hi: [f64; 3],
    open: [bool; 6],
    margin: f64,
    cell_excluded: Option<&[bool]>,
) -> Vec<bool> {
    tris.iter()
        .map(|t| {
            for v in 0..3 {
                for d in 0..3 {
                    let c = t[3 * v + d] as f64;
                    if open[2 * d] && c <= lo[d] + margin {
                        return false;
                    }
                    if open[2 * d + 1] && c >= hi[d] - margin {
                        return false;
                    }
                }
            }
            let Some(excl) = cell_excluded else { return true };
            let ctr = [
                ((t[0] + t[3] + t[6]) as f64) / 3.0,
                ((t[1] + t[4] + t[7]) as f64) / 3.0,
                ((t[2] + t[5] + t[8]) as f64) / 3.0,
            ];
            let idx = |d: usize, n: usize| -> Option<usize> {
                let f = ((ctr[d] - grid.origin[d]) / grid.h).floor();
                (f >= 0.0 && (f as usize) < n).then_some(f as usize)
            };
            match (idx(0, grid.nx), idx(1, grid.ny), idx(2, grid.nz)) {
                (Some(cx), Some(cy), Some(cz)) => {
                    !excl[(cz * grid.ny + cy) * grid.nx + cx]
                }
                // Outside the grid entirely — the sampler will have dropped it.
                _ => true,
            }
        })
        .collect()
}

// ------------------------------------------- element conditioning (DESIGN §29)

/// Budget for [`condition`]: the `capped_edges` stop. Far above any part the
/// app grids (a whole Ø20 × 50 shaft at h 0.25 conditions to ~130 k elements);
/// it exists so a pathological input cannot run away, not to shape the mesh.
pub const CONDITION_MAX_TRIS: usize = 4_000_000;

/// A **shell-only element mesh** (DESIGN §29.1 dec. 3): longest-edge bisection
/// to a target edge of `h` with an aspect cap of 2.5 and a floor of `h/4` —
/// exactly [`TriMesh::capped_edges`](crate::TriMesh::capped_edges), the rule a
/// STEP import already gets. Returns the elements and, per element, the index
/// of the input triangle it came from, so a child inherits its parent's BC
/// membership and patch.
///
/// Feed it the IMPORTED triangles, not an STL import's working mesh: the
/// working mesh's 1→4 barycentric split divides a sliver's short edge by the
/// same n as its long one, and the `h/4` floor then leaves needles that no
/// bisection undoes (`Model::from_import` avoids that split on STEP for the
/// same reason). Planar facets stay planar, so the geometry is unchanged; only
/// the element shapes the shell differentiates on are.
///
/// **What it cannot do** (found building §29, before any run): bisection never
/// improves a triangle's smallest angle (Rivara's bound is that it never
/// halves it either). A needle keeps its apex angle down to the `h/4` floor,
/// and a right-triangle sliver — half of a long quad split on its diagonal,
/// what CAD exports put on cylinders and extrusions — reproduces itself at
/// every level. A 60 × 1.3 mm strip at h 0.5 comes out at median shell aspect
/// 5, with 11 % of its elements above [`MAX_ASPECT`]. [`condition_sliced`] is
/// the second arm §29 measures beside this one.
pub fn condition(tris: &[[f32; 9]], h: f64) -> (Vec<[f32; 9]>, Vec<u32>) {
    let (m, parent) = crate::TriMesh::from_triangles(tris.to_vec()).capped_edges(h, CONDITION_MAX_TRIS);
    (m.tris, parent)
}

/// The **sliced** shell element mesh (DESIGN §29.1 dec. 9, a reported arm):
/// each facet is cut by lines perpendicular to its longest edge, spaced at the
/// local facet height clamped to `[h/4, h]`, each line is divided at about the
/// same spacing (never over `h`), and neighbouring lines are joined by the
/// shorter diagonal. Unlike bisection this inserts points across a sliver's
/// length, so a strip becomes near-square elements; what stays thin is only the
/// tip of an acute corner, under `h/4`. A facet already no longer than `h` and
/// within aspect 2.5 passes through, as does one under the `h/4` floor.
///
/// Elements keep the parent's plane and winding; the returned index is the
/// parent, as for [`condition`].
pub fn condition_sliced(tris: &[[f32; 9]], h: f64) -> (Vec<[f32; 9]>, Vec<u32>) {
    let mut out = Vec::with_capacity(tris.len() * 4);
    let mut parent = Vec::with_capacity(tris.len() * 4);
    for (ti, t) in tris.iter().enumerate() {
        let before = out.len();
        slice_facet(t, h, &mut out);
        parent.extend(std::iter::repeat(ti as u32).take(out.len() - before));
        if out.len() >= CONDITION_MAX_TRIS {
            // Budget spent: the rest pass through unchanged.
            for (tj, u) in tris.iter().enumerate().skip(ti + 1) {
                out.push(*u);
                parent.push(tj as u32);
            }
            break;
        }
    }
    (out, parent)
}

/// One facet of [`condition_sliced`], appended to `out`.
fn slice_facet(t: &[f32; 9], h: f64, out: &mut Vec<[f32; 9]>) {
    let v: [[f64; 3]; 3] = std::array::from_fn(|k| [t[3 * k] as f64, t[3 * k + 1] as f64, t[3 * k + 2] as f64]);
    let len = [norm(sub(v[1], v[0])), norm(sub(v[2], v[1])), norm(sub(v[0], v[2]))];
    let area = 0.5 * norm(cross(sub(v[1], v[0]), sub(v[2], v[0])));
    // Longest edge first, cyclically, so the winding is kept.
    let k = if len[0] >= len[1] && len[0] >= len[2] { 0 } else if len[1] >= len[2] { 1 } else { 2 };
    let (p0, p1, p2) = (v[k], v[(k + 1) % 3], v[(k + 2) % 3]);
    let c = len[k];
    let floor = 0.25 * h;
    let aspect = if area > 0.0 { c * c / (2.309401076758503 * area) } else { f64::INFINITY };
    if c <= floor || area <= 0.0 || (c <= h && aspect <= 2.5) {
        out.push(*t);
        return;
    }
    // In-plane frame: e1 along the longest edge, e2 toward the opposite corner.
    // The foot of that corner's altitude lies on the longest edge, so
    // 0 ≤ x2 ≤ c, and (0,0) → (c,0) → (x2,y2) runs counter-clockwise.
    let e1 = [(p1[0] - p0[0]) / c, (p1[1] - p0[1]) / c, (p1[2] - p0[2]) / c];
    let d2 = sub(p2, p0);
    let x2 = dot(d2, e1).clamp(0.0, c);
    let off = [d2[0] - x2 * e1[0], d2[1] - x2 * e1[1], d2[2] - x2 * e1[2]];
    let y2 = norm(off);
    if !(y2 > 0.0) {
        out.push(*t);
        return;
    }
    let e2 = [off[0] / y2, off[1] / y2, off[2] / y2];
    let at = |x: f64, y: f64| -> [f64; 3] {
        [p0[0] + x * e1[0] + y * e2[0], p0[1] + x * e1[1] + y * e2[1], p0[2] + x * e1[2] + y * e2[2]]
    };
    // Height of the facet over x on the longest edge.
    let top = |x: f64| -> f64 {
        if x <= x2 {
            if x2 > 0.0 { y2 * x / x2 } else { y2 }
        } else if c > x2 {
            y2 * (c - x) / (c - x2)
        } else {
            y2
        }
    };
    let pieces = |l: f64, step: f64| -> usize { ((l / h).ceil().max((l / step.max(1e-12)).round())).max(1.0) as usize };
    // A cross-section from the longest edge up to the facet's boundary, as
    // (x, y) points bottom to top. `None` steps mark the two ends.
    let line = |x: f64, step: f64| -> Vec<[f64; 2]> {
        let tt = top(x);
        let m = pieces(tt, step);
        (0..=m).map(|j| [x, tt * j as f64 / m as f64]).collect()
    };
    // March from the apex's foot toward one end: the step is the local height
    // the slice would end at (a square), clamped to [h/4, h]; the last slice
    // takes whatever is left once less than half a step would remain.
    let march = |dist: f64, slope: f64| -> Vec<(f64, f64)> {
        let mut steps = Vec::new(); // (distance from the end, step taken)
        if !(dist >= floor && slope.is_finite()) {
            return steps; // that end is the apex's own short edge
        }
        let mut d = dist;
        loop {
            let s = (slope * d / (1.0 + slope)).clamp(floor, h);
            if !(d - s >= 0.5 * s) {
                break;
            }
            d -= s;
            steps.push((d, s));
        }
        steps
    };
    // An end of the facet: its corner alone, or — when the apex's foot is
    // within the floor of it — the whole short edge up to the apex.
    let end_edge = |pe: [f64; 2], step: f64| -> Vec<[f64; 2]> {
        let l = ((x2 - pe[0]).powi(2) + y2 * y2).sqrt();
        let m = pieces(l, step);
        (0..=m).map(|j| {
            let f = j as f64 / m as f64;
            [pe[0] + (x2 - pe[0]) * f, y2 * f]
        }).collect()
    };
    let left = march(x2, y2 / x2);
    let right = march(c - x2, y2 / (c - x2));
    let first = |s: &[(f64, f64)]| s.first().map_or(h, |q| q.1);
    let mut lines: Vec<Vec<[f64; 2]>> = Vec::new();
    if x2 < floor {
        lines.push(end_edge([0.0, 0.0], first(&right)));
    } else {
        lines.push(vec![[0.0, 0.0]]);
        for &(d, s) in left.iter().rev() {
            lines.push(line(d, s));
        }
    }
    if x2 >= floor && c - x2 >= floor {
        lines.push(line(x2, first(&left).min(first(&right))));
    }
    if c - x2 < floor {
        lines.push(end_edge([c, 0.0], first(&left)));
    } else {
        for &(d, s) in right.iter() {
            lines.push(line(c - d, s));
        }
        lines.push(vec![[c, 0.0]]);
    }
    // Zip neighbouring cross-sections, advancing on the shorter diagonal.
    let d2d = |a: [f64; 2], b: [f64; 2]| (a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2);
    let mut emit = |a: [f64; 2], b: [f64; 2], q: [f64; 2]| {
        // Counter-clockwise in (e1, e2) = the parent's winding; drop slivers of
        // zero area that a coincident point would make.
        let cr = (b[0] - a[0]) * (q[1] - a[1]) - (b[1] - a[1]) * (q[0] - a[0]);
        if cr <= 0.0 {
            return;
        }
        let (pa, pb, pq) = (at(a[0], a[1]), at(b[0], b[1]), at(q[0], q[1]));
        out.push([
            pa[0] as f32, pa[1] as f32, pa[2] as f32,
            pb[0] as f32, pb[1] as f32, pb[2] as f32,
            pq[0] as f32, pq[1] as f32, pq[2] as f32,
        ]);
    };
    for w in lines.windows(2) {
        let (mut a, mut b) = (w[0].clone(), w[1].clone());
        // The facet boundary between the two tops runs along a slanted edge
        // and is Δx·√(1 + slope²) long, over h on a steep side: divide it
        // too. The points join the cross-section whose top is LOWER, so they
        // rise toward the other top and every zipped triangle stays
        // counter-clockwise (both are below the boundary line).
        let (ta, tb) = (*a.last().unwrap(), *b.last().unwrap());
        let span = ((tb[0] - ta[0]).powi(2) + (tb[1] - ta[1]).powi(2)).sqrt();
        // Split it in proportion to its steepness (span/Δx), or when it is
        // over 1.5·h; a near-level stretch of one slice width stays whole.
        let k = if span > 0.0 {
            ((span / (tb[0] - ta[0]).abs().max(1e-12)).round().max((span / (1.5 * h)).ceil()).max(1.0)) as usize
        } else {
            1
        };
        if k > 1 {
            let pt = |m: usize| [ta[0] + (tb[0] - ta[0]) * m as f64 / k as f64, ta[1] + (tb[1] - ta[1]) * m as f64 / k as f64];
            if ta[1] <= tb[1] {
                a.extend((1..k).map(pt));
            } else {
                b.extend((1..k).rev().map(pt));
            }
        }
        // The higher top steps onto its last point only after the other
        // chain is done: otherwise a triangle could take three points of the
        // one boundary segment, which is no triangle at all.
        let rising = ta[1] <= tb[1];
        let (mut i, mut j) = (0usize, 0usize);
        while i + 1 < a.len() || j + 1 < b.len() {
            let can_a = i + 1 < a.len() && (rising || i + 2 < a.len() || j + 1 >= b.len());
            let can_b = j + 1 < b.len() && (!rising || j + 2 < b.len() || i + 1 >= a.len());
            let adv_a = if !can_a {
                false
            } else if !can_b {
                true
            } else {
                d2d(a[i + 1], b[j]) < d2d(a[i], b[j + 1])
            };
            if adv_a {
                emit(a[i], b[j], a[i + 1]);
                i += 1;
            } else {
                emit(a[i], b[j], b[j + 1]);
                j += 1;
            }
        }
    }
}

/// The shell's honest element-size window, longest edge over `h` (§27.6
/// dec. G): under it an element differentiates inside one cell, over it the
/// element averages across cells and flattens the peak.
pub const EDGE_H_WINDOW: (f64, f64) = (0.2, 2.5);

/// A fold under this (degrees) is float noise between coplanar elements, not
/// faceting; such edges count as smooth but stay out of the Q3/Q4 statistics.
pub const FOLD_MIN_DEG: f64 = 0.1;

/// Q1–Q5 of DESIGN §29.1 dec. 4: whether a set of surface elements is fit to
/// be differentiated by the shell. Percentiles take the sorted value at
/// index `⌊q·n⌋`, the convention of the card's 99.9th percentile.
#[derive(Clone, Copy, Debug, Default)]
pub struct MeshQuality {
    /// Elements the statistics are over.
    pub elements: usize,
    /// **Q1**: fraction of elements whose longest edge / h lies in
    /// [`EDGE_H_WINDOW`].
    pub q1_in_window: f64,
    pub edge_h_min: f64,
    pub edge_h_p50: f64,
    pub edge_h_max: f64,
    /// **Q2**: the shell's own aspect `emax²/((4/√3)·A)` (1 = equilateral),
    /// its distribution, and the fraction above [`MAX_ASPECT`] (which the
    /// shell drops).
    pub aspect_p50: f64,
    pub aspect_p95: f64,
    pub aspect_p99: f64,
    pub aspect_max: f64,
    pub aspect_over_max: f64,
    /// **Q3**: fold angle θ (degrees) between edge-adjacent elements whose
    /// dihedral is under the smoothing crease ([`CREASE_COS`], 30°) — smooth
    /// regions only; θ/2 bounds the facet normal's error. Over the folded
    /// smooth edges (θ ≥ [`FOLD_MIN_DEG`]); zero when there are none.
    pub smooth_edges: usize,
    pub folded_edges: usize,
    pub theta_p95: f64,
    pub theta_max: f64,
    /// **Q4**: facet sag over h, `L·θ/(8h)` on the folded smooth edges, where L
    /// is the facets' mean width across the fold (each triangle's height over
    /// the shared edge, `2A/e`): the sagitta of an arc whose chord L turns by θ.
    pub sag_h_p95: f64,
    pub sag_h_max: f64,
    /// **Q5**: mesh defects. An edge used by one triangle is open, by more than
    /// two non-manifold. Counted over edges that touch a kept triangle.
    pub open_edges: usize,
    pub nonmanifold_edges: usize,
    /// Not one of Q1–Q5, reported beside them: manifold edges folded at or
    /// beyond the crease (CAD feature edges, or faceting coarser than 30°).
    pub crease_edges: usize,
}

/// [`mesh_quality_in`] over every triangle.
pub fn mesh_quality(tris: &[[f32; 9]], h: f64) -> MeshQuality {
    mesh_quality_in(tris, &vec![true; tris.len()], h)
}

/// Q1–Q5 over the triangles flagged in `keep`, with edge adjacency taken from
/// ALL of `tris` — a region's own boundary is not an open edge.
///
/// Q3–Q5 read exact shared corners (welded at [`WELD_Q`]). A bisected element
/// mesh (`condition`, `capped_edges`, the barycentric STL working mesh) has
/// T-junctions that would read as open edges and hide folds, and bisection
/// never changes the geometry, so on such a mesh take Q3–Q5 from the
/// conforming facets the elements came from and Q1–Q2 from the elements.
pub fn mesh_quality_in(tris: &[[f32; 9]], keep: &[bool], h: f64) -> MeshQuality {
    use std::collections::HashMap;
    assert_eq!(keep.len(), tris.len(), "keep mask is not over this mesh");
    let pts = |t: &[f32; 9]| -> [[f64; 3]; 3] {
        std::array::from_fn(|k| [t[3 * k] as f64, t[3 * k + 1] as f64, t[3 * k + 2] as f64])
    };
    let pct = |v: &mut Vec<f64>, q: f64| -> f64 {
        if v.is_empty() {
            return 0.0;
        }
        v.sort_by(|a, b| a.partial_cmp(b).unwrap());
        v[((v.len() as f64 * q) as usize).min(v.len() - 1)]
    };
    let mut q = MeshQuality::default();

    // Q1, Q2: per element.
    let (mut eh, mut asp) = (Vec::new(), Vec::new());
    for (t, _) in tris.iter().zip(keep).filter(|(_, &k)| k) {
        let p = pts(t);
        let emax = norm(sub(p[1], p[0])).max(norm(sub(p[2], p[1]))).max(norm(sub(p[0], p[2])));
        let area = 0.5 * norm(cross(sub(p[1], p[0]), sub(p[2], p[0])));
        eh.push(emax / h);
        asp.push(if area > 0.0 { emax * emax / (2.309401076758503 * area) } else { f64::INFINITY });
    }
    q.elements = eh.len();
    if q.elements > 0 {
        let n = q.elements as f64;
        q.q1_in_window = eh.iter().filter(|&&e| e >= EDGE_H_WINDOW.0 && e <= EDGE_H_WINDOW.1).count() as f64 / n;
        q.aspect_over_max = asp.iter().filter(|&&a| !(a <= MAX_ASPECT)).count() as f64 / n;
        q.edge_h_min = eh.iter().cloned().fold(f64::INFINITY, f64::min);
        q.edge_h_max = eh.iter().cloned().fold(0.0, f64::max);
        q.edge_h_p50 = pct(&mut eh, 0.5);
        q.aspect_max = asp.iter().cloned().fold(0.0, f64::max);
        q.aspect_p50 = pct(&mut asp, 0.5);
        q.aspect_p95 = pct(&mut asp, 0.95);
        q.aspect_p99 = pct(&mut asp, 0.99);
    }

    // Q3–Q5: welded edges → incident triangles.
    let key = |p: [f64; 3]| -> [i64; 3] { std::array::from_fn(|d| (p[d] / WELD_Q).round() as i64) };
    let mut edges: HashMap<([i64; 3], [i64; 3]), Vec<u32>> = HashMap::with_capacity(tris.len() * 2);
    for (i, t) in tris.iter().enumerate() {
        let p = pts(t);
        for (a, b) in [(0, 1), (1, 2), (2, 0)] {
            let (ka, kb) = (key(p[a]), key(p[b]));
            if ka == kb {
                continue; // a collapsed edge is no edge
            }
            edges.entry(if ka < kb { (ka, kb) } else { (kb, ka) }).or_default().push(i as u32);
        }
    }
    let unit_normal = |t: &[f32; 9]| -> Option<([f64; 3], f64)> {
        let p = pts(t);
        let c = cross(sub(p[1], p[0]), sub(p[2], p[0]));
        let l = norm(c);
        (l > 0.0).then(|| ([c[0] / l, c[1] / l, c[2] / l], 0.5 * l))
    };
    // Sorted so the statistics do not depend on HashMap order.
    let mut list: Vec<(&([i64; 3], [i64; 3]), &Vec<u32>)> = edges.iter().collect();
    list.sort_unstable_by(|a, b| a.0.cmp(b.0));
    let (mut th, mut sag) = (Vec::new(), Vec::new());
    for ((ka, kb), inc) in list {
        if !inc.iter().any(|&i| keep[i as usize]) {
            continue;
        }
        match inc.len() {
            1 => q.open_edges += 1,
            2 => {}
            _ => {
                q.nonmanifold_edges += 1;
                continue;
            }
        }
        if inc.len() != 2 {
            continue;
        }
        let (Some((na, aa)), Some((nb, ab))) = (unit_normal(&tris[inc[0] as usize]), unit_normal(&tris[inc[1] as usize])) else {
            continue;
        };
        let d = dot(na, nb);
        // The same comparison `smooth_to_corners` makes: below the crease
        // cosine the two elements are different surfaces.
        if d < CREASE_COS {
            q.crease_edges += 1;
            continue;
        }
        q.smooth_edges += 1;
        let theta = d.clamp(-1.0, 1.0).acos();
        if theta.to_degrees() < FOLD_MIN_DEG {
            continue;
        }
        q.folded_edges += 1;
        let e = norm(sub(
            [ka[0] as f64 * WELD_Q, ka[1] as f64 * WELD_Q, ka[2] as f64 * WELD_Q],
            [kb[0] as f64 * WELD_Q, kb[1] as f64 * WELD_Q, kb[2] as f64 * WELD_Q],
        ));
        let width = if e > 0.0 { (aa + ab) / e } else { 0.0 };
        th.push(theta.to_degrees());
        sag.push(width * theta / (8.0 * h));
    }
    q.theta_max = th.iter().cloned().fold(0.0, f64::max);
    q.theta_p95 = pct(&mut th, 0.95);
    q.sag_h_max = sag.iter().cloned().fold(0.0, f64::max);
    q.sag_h_p95 = pct(&mut sag, 0.95);
    q
}

/// Trilinear sample that insists on FULL active support: if any node carrying
/// weight is inactive the point is refused outright, rather than renormalized
/// over what is left.
///
/// This is the opposite policy from [`sample_u`], and deliberately so. There,
/// renormalizing is right: the cut-face driver needs a *value*, and a partly
/// supported one beats none. Here the value is differentiated, and a
/// renormalized sample is an extrapolation whose bias varies with the active
/// pattern — differencing two of them across a triangle turns that variation
/// into a gradient that is not in the solution.
fn sample_full(g: &VoxelGrid, u: &[f32], active: &[bool], p: [f64; 3]) -> Option<[f64; 3]> {
    let (mx, my, mz) = (g.nx + 1, g.ny + 1, g.nz + 1);
    let f = [
        (p[0] - g.origin[0]) / g.h,
        (p[1] - g.origin[1]) / g.h,
        (p[2] - g.origin[2]) / g.h,
    ];
    // Outside the node lattice: the clamp below would silently read the far
    // edge, so refuse instead.
    let m = [mx, my, mz];
    if (0..3).any(|d| f[d] < -1e-6 || f[d] > (m[d] - 1) as f64 + 1e-6) {
        return None;
    }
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
    let mut acc = [0f64; 3];
    for oz in 0..2 {
        for oy in 0..2 {
            for ox in 0..2 {
                let n = ((base[2] + oz) * my + (base[1] + oy)) * mx + (base[0] + ox);
                let w = (if ox == 1 { t[0] } else { 1.0 - t[0] })
                    * (if oy == 1 { t[1] } else { 1.0 - t[1] })
                    * (if oz == 1 { t[2] } else { 1.0 - t[2] });
                if w <= 0.0 {
                    continue;
                }
                if !active[n] {
                    return None;
                }
                for c in 0..3 {
                    acc[c] += w * u[3 * n + c] as f64;
                }
            }
        }
    }
    Some(acc)
}

// ------------------------------------------------------------------ vec3 bits

fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}
fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn norm(a: [f64; 3]) -> f64 {
    dot(a, a).sqrt()
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Grid whose only job is to carry `h` and an origin; every node active.
    fn unit_grid() -> (VoxelGrid, Vec<bool>) {
        let g = VoxelGrid::solid_box(8, 8, 8, 1.0);
        let act = vec![true; (g.nx + 1) * (g.ny + 1) * (g.nz + 1)];
        (g, act)
    }

    /// Nodal field from a closed-form displacement.
    fn nodal(g: &VoxelGrid, f: &dyn Fn([f64; 3]) -> [f64; 3]) -> Vec<f32> {
        let (mx, my, mz) = (g.nx + 1, g.ny + 1, g.nz + 1);
        let mut u = vec![0f32; mx * my * mz * 3];
        for k in 0..mz {
            for j in 0..my {
                for i in 0..mx {
                    let p = [
                        g.origin[0] + i as f64 * g.h,
                        g.origin[1] + j as f64 * g.h,
                        g.origin[2] + k as f64 * g.h,
                    ];
                    let v = f(p);
                    let n = (k * my + j) * mx + i;
                    for c in 0..3 {
                        u[3 * n + c] = v[c] as f32;
                    }
                }
            }
        }
        u
    }

    fn opts() -> ShellOpts {
        ShellOpts::new(2000.0, 0.3, None)
    }

    /// PATCH TEST. A uniaxial state σxx = S on a surface whose normal is ±z:
    /// the exact displacement field is ux = S/E·x, uy = −νS/E·y, uz = −νS/E·z.
    /// The tangential strains on that face are the exact ones, so the shell must
    /// return σxx = S and everything else zero — to float precision, at any
    /// triangle orientation. This is the test that catches a frame-rotation or a
    /// plane-strain/plane-stress mix-up: plane strain would return 1.17·S here.
    #[test]
    fn uniaxial_patch_is_exact_on_an_axis_face() {
        let (g, act) = unit_grid();
        let o = opts();
        let s = 12.0;
        let u = nodal(&g, &|p| {
            [s / o.e0 * p[0], -o.nu * s / o.e0 * p[1], -o.nu * s / o.e0 * p[2]]
        });
        // Three differently-shaped triangles on the z = top face.
        let z = g.origin[2] + g.nz as f64 * g.h;
        let ox = g.origin[0] + 1.0;
        let oy = g.origin[1] + 1.0;
        let tris: Vec<[f32; 9]> = vec![
            [ox as f32, oy as f32, z as f32, (ox + 2.0) as f32, oy as f32, z as f32,
             ox as f32, (oy + 2.0) as f32, z as f32],
            // Rotated 30° in-plane — the frame must not matter.
            [ox as f32, oy as f32, z as f32, (ox + 1.732) as f32, (oy + 1.0) as f32, z as f32,
             (ox - 1.0) as f32, (oy + 1.732) as f32, z as f32],
        ];
        let f = shell_stress(&g, &u, &act, &tris, &o);
        assert_eq!(f.quality.tris_ok, 2);
        for t in &f.tris {
            assert!((t.sigma[0] as f64 - s).abs() < 2e-2, "σxx = {}", t.sigma[0]);
            for c in 1..6 {
                assert!(t.sigma[c].abs() < 2e-2, "σ[{c}] = {} should vanish", t.sigma[c]);
            }
        }
        assert!(f.quality.traction_residual < 1e-5);
    }

    /// The same state read on a face whose normal is NOT a grid axis — but IS
    /// perpendicular to the load, so the surface is genuinely traction-free.
    /// The tangential strains then determine σ completely and the answer is
    /// still exact. This is the case the voxel staircase cannot get right, and
    /// the whole reason the mode exists.
    ///
    /// (The closure is only valid where σ·n really vanishes. Read the same
    /// uniaxial state on a plane whose normal has an x-component and this
    /// returns ~0.35·S — correctly, because that plane is NOT free. The mode is
    /// therefore for OUTER surfaces only, never for a section cut.)
    #[test]
    fn uniaxial_patch_is_exact_on_a_tilted_face() {
        let (g, act) = unit_grid();
        let o = opts();
        let s = -7.5;
        let u = nodal(&g, &|p| {
            [s / o.e0 * p[0], -o.nu * s / o.e0 * p[1], -o.nu * s / o.e0 * p[2]]
        });
        // A triangle on the plane y + z = c, normal (0,1,1)/√2 ⊥ the load axis.
        let c = g.origin[1] + g.origin[2] + 9.0;
        let v = |x: f64, y: f64| [x as f32, y as f32, (c - y) as f32];
        let a = v(g.origin[0] + 2.0, g.origin[1] + 2.0);
        let b = v(g.origin[0] + 4.0, g.origin[1] + 2.0);
        let d = v(g.origin[0] + 2.5, g.origin[1] + 4.0);
        let tris = vec![[a[0], a[1], a[2], b[0], b[1], b[2], d[0], d[1], d[2]]];
        let f = shell_stress(&g, &u, &act, &tris, &o);
        assert_eq!(f.quality.tris_ok, 1);
        let t = f.tris[0];
        assert!((t.sigma[0] as f64 - s).abs() < 3e-2, "σxx = {}", t.sigma[0]);
        for cix in 1..6 {
            assert!(t.sigma[cix].abs() < 3e-2, "σ[{cix}] = {}", t.sigma[cix]);
        }
        // σ₁ of a uniaxial COMPRESSIVE state is ~0, σ₃ is the load.
        let p = principals([
            t.sigma[0] as f64, t.sigma[1] as f64, t.sigma[2] as f64,
            t.sigma[3] as f64, t.sigma[4] as f64, t.sigma[5] as f64,
        ]);
        assert!((p[2] - s).abs() < 3e-2, "σ₃ = {}", p[2]);
    }

    /// Pure in-plane shear: ux = γ·y/2, uy = γ·x/2 on a z-normal face gives
    /// σxy = G·γ and nothing else.
    #[test]
    fn pure_shear_reads_g_gamma() {
        let (g, act) = unit_grid();
        let o = opts();
        let gam = 1e-3;
        let u = nodal(&g, &|p| [0.5 * gam * p[1], 0.5 * gam * p[0], 0.0]);
        let z = g.origin[2] + g.nz as f64 * g.h;
        let tris = vec![[
            g.origin[0] as f32 + 1.0, g.origin[1] as f32 + 1.0, z as f32,
            g.origin[0] as f32 + 3.0, g.origin[1] as f32 + 1.0, z as f32,
            g.origin[0] as f32 + 1.0, g.origin[1] as f32 + 3.0, z as f32,
        ]];
        let f = shell_stress(&g, &u, &act, &tris, &o);
        let expect = o.e0 / (2.0 * (1.0 + o.nu)) * gam;
        assert!((f.tris[0].sigma[3] as f64 - expect).abs() < 1e-4 * expect.abs().max(1.0));
        assert!(f.tris[0].sigma[0].abs() < 1e-3);
    }

    /// A sliver is dropped, not reported. Clipping to a box makes these by the
    /// hundred and their gradients are noise.
    #[test]
    fn slivers_are_dropped() {
        let (g, act) = unit_grid();
        let z = g.origin[2] + 4.0;
        let tris = vec![[
            g.origin[0] as f32 + 1.0, g.origin[1] as f32 + 1.0, z as f32,
            g.origin[0] as f32 + 5.0, g.origin[1] as f32 + 1.0, z as f32,
            g.origin[0] as f32 + 3.0, g.origin[1] as f32 + 1.0001, z as f32,
        ]];
        let f = shell_stress(&g, &vec![0f32; act.len() * 3], &act, &tris, &opts());
        assert_eq!(f.quality.skipped_sliver, 1);
        assert_eq!(f.quality.tris_ok, 0);
        assert!(!f.tris[0].ok);
    }

    /// Smoothing must do two things, and the second is the one that is easy to
    /// get wrong: average coplanar neighbours at a shared vertex, and STOP at a
    /// feature edge. Two coplanar elements carrying different stress blend at
    /// the corner they share; a third folded 90° away must not contribute to
    /// either, or the picture reports a value no element produced.
    #[test]
    fn smoothing_averages_neighbours_but_stops_at_a_crease() {
        // Two coplanar triangles sharing the edge (0,0,0)-(1,0,0), plus one
        // folded up 90° about that same edge.
        let tris: Vec<[f32; 9]> = vec![
            [0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0],
            [1.0, 0.0, 0.0, 1.0, 1.0, 0.0, 0.0, 1.0, 0.0],
            [0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0],
        ];
        let mk = |sxx: f32, n: [f32; 3]| ShellTri {
            sigma: [sxx, 0.0, 0.0, 0.0, 0.0, 0.0],
            area: 0.5,
            normal: n,
            ok: true,
        };
        let f = ShellField {
            tris: vec![
                mk(10.0, [0.0, 0.0, 1.0]),
                mk(20.0, [0.0, 0.0, 1.0]),
                mk(99.0, [0.0, -1.0, 0.0]),
            ],
            quality: ShellQuality { tris_total: 3, tris_ok: 3, ..Default::default() },
        };
        let c = smooth_to_corners(&tris, &f, CREASE_COS);
        // Element 0's corner at (1,0,0) is shared with BOTH other elements. Only
        // the coplanar one may blend: (10 + 20)/2 = 15, never 43 (all three).
        assert!(
            (c[3 * 0 + 1][0] - 15.0).abs() < 1e-4,
            "shared coplanar corner should read 15, got {}",
            c[3 * 0 + 1][0]
        );
        // Its corner at (0,1,0) touches only elements 0 and 1 — also 15.
        assert!((c[3 * 0 + 2][0] - 15.0).abs() < 1e-4);
        // The folded element keeps its own value at the shared edge: the crease
        // isolates it in BOTH directions.
        assert!(
            (c[3 * 2 + 1][0] - 99.0).abs() < 1e-4,
            "across a 90° crease the element must keep its own value, got {}",
            c[3 * 2 + 1][0]
        );
    }

    /// A skipped element paints nothing, and does not drag its neighbours to
    /// zero either — NaN in, NaN out, and excluded from every average.
    #[test]
    fn smoothing_ignores_skipped_elements() {
        let tris: Vec<[f32; 9]> = vec![
            [0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0],
            [1.0, 0.0, 0.0, 1.0, 1.0, 0.0, 0.0, 1.0, 0.0],
        ];
        let f = ShellField {
            tris: vec![
                ShellTri {
                    sigma: [10.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                    area: 0.5,
                    normal: [0.0, 0.0, 1.0],
                    ok: true,
                },
                ShellTri::skipped(),
            ],
            quality: ShellQuality { tris_total: 2, tris_ok: 1, ..Default::default() },
        };
        let c = smooth_to_corners(&tris, &f, CREASE_COS);
        assert!((c[1][0] - 10.0).abs() < 1e-4, "the live element keeps its own value");
        assert!(c[3][0].is_nan() && c[4][0].is_nan(), "a skipped element stays blank");
    }

    /// A triangle over dead grid (no active node) reports nothing rather than
    /// zero — zero would read as "unstressed here", which is a lie.
    #[test]
    fn unsupported_triangles_report_nothing() {
        let (g, _) = unit_grid();
        let act = vec![false; (g.nx + 1) * (g.ny + 1) * (g.nz + 1)];
        let z = g.origin[2] + 4.0;
        let tris = vec![[
            g.origin[0] as f32 + 1.0, g.origin[1] as f32 + 1.0, z as f32,
            g.origin[0] as f32 + 3.0, g.origin[1] as f32 + 1.0, z as f32,
            g.origin[0] as f32 + 1.0, g.origin[1] as f32 + 3.0, z as f32,
        ]];
        let f = shell_stress(&g, &vec![0f32; act.len() * 3], &act, &tris, &opts());
        assert_eq!(f.quality.skipped_unsupported, 1);
        // The rim search is ON by default here: with nothing active anywhere it
        // must exhaust and give up, not rescue the element from thin air.
        assert_eq!(f.quality.shifted, 0);
        assert!(f.values("s1", &opts())[0].is_nan());
    }

    fn tri_area(t: &[f32; 9]) -> f64 {
        let p: [[f64; 3]; 3] = std::array::from_fn(|k| [t[3 * k] as f64, t[3 * k + 1] as f64, t[3 * k + 2] as f64]);
        0.5 * norm(cross(sub(p[1], p[0]), sub(p[2], p[0])))
    }

    fn edges_of(t: &[f32; 9]) -> [f64; 3] {
        let p: [[f64; 3]; 3] = std::array::from_fn(|k| [t[3 * k] as f64, t[3 * k + 1] as f64, t[3 * k + 2] as f64]);
        [norm(sub(p[1], p[0])), norm(sub(p[2], p[1])), norm(sub(p[0], p[2]))]
    }

    /// The three slivers §29 conditions: a needle (one short edge), a cap (one
    /// near-straight angle, which an edge-ratio test alone passes) and a
    /// right-triangle strip (half of a long quad split on its diagonal). All
    /// start above the shell's drop limit.
    fn slivers() -> [(&'static str, [f32; 9]); 3] {
        [
            ("needle", [0.0, 0.0, 0.0, 8.0, 0.1, 0.0, 8.0, -0.1, 0.0]),
            ("cap", [0.0, 0.0, 0.0, 8.0, 0.0, 0.0, 4.0, 0.2, 0.0]),
            ("strip", [0.0, 0.0, 0.0, 0.0, 1.3, 0.0, 60.0, 1.3, 0.0]),
        ]
    }

    /// Area of `els` (with their parent all 0) in elements at or under `a`.
    fn area_frac_at_most(els: &[[f32; 9]], h: f64, a: f64) -> f64 {
        let tot: f64 = els.iter().map(tri_area).sum();
        els.iter().filter(|t| mesh_quality(&[**t], h).aspect_max <= a).map(tri_area).sum::<f64>() / tot
    }

    /// §29.4: a sliver is split until every child is within the 2.5 aspect
    /// cap or under the h/4 floor, `capped_edges` semantics (dec. 3), and no
    /// child is longer than h at its median edge; the area is kept.
    #[test]
    fn condition_splits_slivers_to_aspect_2_5() {
        let h = 1.0;
        for (name, t) in slivers() {
            assert!(mesh_quality(&[t], h).aspect_max > MAX_ASPECT, "{name} is not a sliver");
            let (out, parent) = condition(&[t], h);
            assert!(out.len() > 1, "{name} was not split");
            assert!(parent.iter().all(|&p| p == 0));
            let mut area = 0.0;
            for c in &out {
                let mut e = edges_of(c);
                e.sort_by(|a, b| a.partial_cmp(b).unwrap());
                assert!(e[2] <= 2.5 * e[0] * (1.0 + 1e-6) || e[2] <= 0.25 * h, "{name}: child edges {e:?} break the 2.5 cap");
                assert!(e[1] <= h * (1.0 + 1e-6), "{name}: child median edge {} > h", e[1]);
                area += tri_area(c);
            }
            // f32 midpoints of non-dyadic corners: the area is kept to rounding.
            assert!((area / tri_area(&t) - 1.0).abs() < 1e-6, "{name}: area {area} vs {}", tri_area(&t));
        }
    }

    /// What dec. 3 cannot do, pinned so it is not rediscovered: bisection keeps
    /// the smallest angle. The needle's apex children stay slivers at the
    /// floor, and the strip reproduces itself — a fifth of its area or more
    /// stays above aspect 3 however small h gets.
    #[test]
    fn bisection_keeps_the_smallest_angle() {
        for (name, t) in slivers() {
            for h in [0.5, 0.25] {
                let (out, _) = condition(&[t], h);
                let q = mesh_quality(&out, h);
                let good = area_frac_at_most(&out, h, 3.0);
                println!("  bisection {name} h {h}: {} elements, aspect p50 {:.2} p95 {:.1} max {:.1}, over {MAX_ASPECT}: {:.3}, area at aspect <= 3: {good:.3}", out.len(), q.aspect_p50, q.aspect_p95, q.aspect_max, q.aspect_over_max);
                if name != "cap" {
                    assert!(q.aspect_max > MAX_ASPECT, "{name} h {h}: bisection removed every sliver (max {})", q.aspect_max);
                }
                if name == "strip" {
                    assert!(good < 0.8, "{name} h {h}: {good:.3} of the area at aspect <= 3");
                }
            }
        }
    }

    /// §29 dec. 9: the sliced arm turns the same three slivers into elements
    /// no longer than ~h, with nearly all the area near-equilateral; only an
    /// acute tip under h/4 stays thin. Plane and area are kept. Fat facets
    /// (an equilateral, a right isosceles, an obtuse 120° one) come out as good
    /// as they went in.
    #[test]
    fn slicing_removes_slivers() {
        let fat: [(&'static str, [f32; 9]); 3] = [
            ("equilateral", [0.0, 0.0, 0.0, 6.0, 0.0, 0.0, 3.0, 5.196_152, 0.0]),
            ("right isosceles", [0.0, 0.0, 0.0, 5.0, 0.0, 0.0, 0.0, 5.0, 0.0]),
            ("obtuse 120", [0.0, 0.0, 0.0, 6.0, 0.0, 0.0, 3.0, 1.732_051, 0.0]),
        ];
        for (name, t) in slivers().into_iter().chain(fat) {
            for h in [0.5, 0.25] {
                let (out, parent) = condition_sliced(&[t], h);
                assert!(parent.iter().all(|&p| p == 0));
                let q = mesh_quality(&out, h);
                let good = area_frac_at_most(&out, h, 3.0);
                let tiny = out.iter().filter(|c| mesh_quality(&[**c], h).aspect_max > 5.0).map(|c| edges_of(c).iter().cloned().fold(0.0, f64::max)).fold(0.0, f64::max);
                println!("  sliced {name} h {h}: {} elements, aspect p50 {:.2} p95 {:.1} max {:.1}, over {MAX_ASPECT}: {:.3}, area at aspect <= 3: {good:.4}, edge/h {:.2}..{:.2}, longest element over aspect 5 {tiny:.3}", out.len(), q.aspect_p50, q.aspect_p95, q.aspect_max, q.aspect_over_max, q.edge_h_min, q.edge_h_max);
                let area: f64 = out.iter().map(tri_area).sum();
                assert!((area / tri_area(&t) - 1.0).abs() < 1e-6, "{name} h {h}: area {area} vs {}", tri_area(&t));
                assert!(out.iter().all(|c| c[2] == 0.0 && c[5] == 0.0 && c[8] == 0.0), "{name}: left the plane");
                // Winding kept: every element's normal is the parent's.
                let wz = |c: &[f32; 9]| (c[3] - c[0]) * (c[7] - c[1]) - (c[4] - c[1]) * (c[6] - c[0]);
                assert!(out.iter().all(|c| wz(c) * wz(&t) > 0.0), "{name}: flipped element");
                assert!(good >= 0.95, "{name} h {h}: only {good:.3} of the area at aspect <= 3");
                assert!(tiny <= 0.3 * h, "{name} h {h}: a sliver {tiny:.3} mm long is not a tip");
                assert!(q.edge_h_max <= 1.5, "{name} h {h}: element {:.2} h long", q.edge_h_max);
            }
        }
    }

    /// Both conditioners on 3 000 random facets — any shape from equilateral
    /// to hair-thin, any size from 0.05 to 40 h, any orientation in 3D: the
    /// children tile the parent (area to 1e-5), stay in its plane and keep its
    /// winding. No input shape may make either of them lose surface.
    #[test]
    fn conditioners_tile_random_facets() {
        let mut s = 0x2545_f491_4f6c_dd1du64;
        let mut rnd = || {
            s ^= s << 13;
            s ^= s >> 7;
            s ^= s << 17;
            (s >> 11) as f64 / (1u64 << 53) as f64
        };
        let h = 0.5;
        for _ in 0..3000 {
            let scale = 0.05 * h * (800.0f64).powf(rnd());
            let c = [rnd() * 50.0, rnd() * 50.0, rnd() * 50.0];
            let mut p = [[0.0f64; 3]; 3];
            for v in p.iter_mut() {
                for d in 0..3 {
                    v[d] = c[d] + scale * (rnd() - 0.5);
                }
            }
            // Squash toward a line about a third of the time: slivers.
            if rnd() < 0.35 {
                let f = 10f64.powf(-3.0 * rnd());
                for d in 0..3 {
                    p[2][d] = p[0][d] + 0.5 * (p[1][d] - p[0][d]) + f * (p[2][d] - 0.5 * (p[0][d] + p[1][d]));
                }
            }
            let t: [f32; 9] = std::array::from_fn(|i| p[i / 3][i % 3] as f32);
            let a0 = tri_area(&t);
            if !(a0 > 1e-9) {
                continue;
            }
            let pv: [[f64; 3]; 3] = std::array::from_fn(|k| [t[3 * k] as f64, t[3 * k + 1] as f64, t[3 * k + 2] as f64]);
            let n0 = cross(sub(pv[1], pv[0]), sub(pv[2], pv[0]));
            let n0 = [n0[0] / (2.0 * a0), n0[1] / (2.0 * a0), n0[2] / (2.0 * a0)];
            for (name, (out, parent)) in [("bisection", condition(&[t], h)), ("sliced", condition_sliced(&[t], h))] {
                assert!(parent.iter().all(|&q| q == 0));
                let a: f64 = out.iter().map(tri_area).sum();
                // Corners are rounded to f32 (~1e-7 of the coordinate, which
                // reaches 75 mm here): each child's area moves by up to its
                // perimeter times that.
                let perim: f64 = out.iter().map(|e| edges_of(e).iter().sum::<f64>()).sum();
                let tol = 1e-5 * a0 + perim * 75.0 * f32::EPSILON as f64;
                assert!((a - a0).abs() < tol, "{name}: area {a} vs {a0} (tol {tol:.1e}) for {t:?}");
                for e in &out {
                    let q: [[f64; 3]; 3] = std::array::from_fn(|k| [e[3 * k] as f64, e[3 * k + 1] as f64, e[3 * k + 2] as f64]);
                    for v in &q {
                        let off = dot(sub(*v, pv[0]), n0).abs();
                        assert!(off < 1e-5 * scale.max(1.0) + 1e-5, "{name}: a corner {off} off the parent plane");
                    }
                    let ne = cross(sub(q[1], q[0]), sub(q[2], q[0]));
                    // Winding: a child of real size must face the parent's way.
                    if norm(ne) > 1e-9 * scale * scale {
                        assert!(dot(ne, n0) > 0.0, "{name}: flipped child of {t:?}");
                    }
                }
            }
        }
    }

    /// §29.4: conditioning changes element shapes, never the surface. A planar
    /// patch on dyadic coordinates keeps its plane and its area to the bit, and
    /// each parent's children tile exactly that parent.
    #[test]
    fn condition_keeps_a_planar_patch_exactly() {
        let z = 3.0f32;
        let tris: Vec<[f32; 9]> = vec![
            [0.0, 0.0, z, 8.0, 0.0, z, 8.0, 8.0, z],
            [0.0, 0.0, z, 8.0, 8.0, z, 0.0, 8.0, z],
        ];
        let (out, parent) = condition(&tris, 1.0);
        assert!(out.len() >= 128, "only {} elements", out.len());
        assert!(out.iter().all(|t| t[2] == z && t[5] == z && t[8] == z), "an element left the plane");
        for (p, t) in tris.iter().enumerate() {
            let a: f64 = out.iter().zip(&parent).filter(|(_, &q)| q as usize == p).map(|(c, _)| tri_area(c)).sum();
            assert_eq!(a, tri_area(t), "parent {p}: children tile {a}, parent is {}", tri_area(t));
        }
        let total: f64 = out.iter().map(tri_area).sum();
        assert_eq!(total, 64.0);
        let q = mesh_quality(&out, 1.0);
        assert_eq!(q.q1_in_window, 1.0, "edge/h {} … {}", q.edge_h_min, q.edge_h_max);
        assert_eq!(q.folded_edges, 0, "a planar patch has no folds");
    }

    /// §29.4: Q3/Q4 on a polygonal cylinder, where both are known. Adjacent
    /// side facets of an n-gon fold by 360°/n; the facet across that fold is
    /// one chord 2r·sin(π/n) wide, so L·θ/8 must reproduce the exact sagitta
    /// r(1 − cos(π/n)). The caps meet the side at 90° — creases, not faceting.
    #[test]
    fn quality_on_a_known_polygonal_cylinder() {
        use crate::mesh::primitives::cylinder;
        let (r, h) = (5.0f64, 0.5);
        for n in [12usize, 24, 72] {
            let m = cylinder([0.0, 0.0, 0.0], r as f32, 10.0, n);
            let q = mesh_quality(&m.tris, h);
            let theta = 360.0 / n as f64;
            if n == 12 {
                // Exactly the 30° crease: float noise decides each edge, so only
                // the bound is meaningful.
                assert!(q.theta_max <= 30.0 + 1e-3);
            } else {
                assert!((q.theta_max - theta).abs() < 1e-3, "n {n}: θ max {} vs {theta}", q.theta_max);
                assert!((q.theta_p95 - theta).abs() < 1e-3, "n {n}: θ p95 {}", q.theta_p95);
                let sag = r * (1.0 - (std::f64::consts::PI / n as f64).cos()) / h;
                assert!((q.sag_h_max / sag - 1.0).abs() < 0.01, "n {n}: sag/h {} vs exact {sag}", q.sag_h_max);
                assert_eq!(q.folded_edges, n, "n {n}: one fold per side seam");
            }
            assert_eq!(q.crease_edges + q.smooth_edges, 3 * m.tris.len() / 2, "every edge is manifold");
            assert_eq!((q.open_edges, q.nonmanifold_edges), (0, 0), "a closed cylinder");
        }
    }

    /// §29.4: Q5 on a cut mesh. A closed box has no defects; removing a
    /// triangle opens its three edges; a fin glued to an existing edge makes
    /// that edge non-manifold and leaves the fin's own two edges open. A kept
    /// REGION of a closed mesh is not open along its own boundary.
    #[test]
    fn open_and_nonmanifold_edges_on_a_cut_mesh() {
        use crate::mesh::primitives::boxx;
        let b = boxx([0.0; 3], [4.0, 4.0, 4.0]).tris;
        let q = mesh_quality(&b, 1.0);
        assert_eq!((q.open_edges, q.nonmanifold_edges), (0, 0));
        assert_eq!(q.smooth_edges, 6, "the six face diagonals");
        assert_eq!(q.crease_edges, 12, "the twelve box edges");

        let cut: Vec<[f32; 9]> = b[1..].to_vec();
        let q = mesh_quality(&cut, 1.0);
        assert_eq!((q.open_edges, q.nonmanifold_edges), (3, 0));

        let mut fin = b.clone();
        // On the box edge (0,0,0)-(0,0,4), sticking out along −x−y.
        fin.push([0.0, 0.0, 0.0, 0.0, 0.0, 4.0, -2.0, -2.0, 2.0]);
        let q = mesh_quality(&fin, 1.0);
        assert_eq!((q.open_edges, q.nonmanifold_edges), (2, 1));

        // One face of the closed box as the region: no open edges.
        let keep: Vec<bool> = (0..b.len()).map(|i| i < 2).collect();
        let q = mesh_quality_in(&b, &keep, 1.0);
        assert_eq!(q.elements, 2);
        assert_eq!((q.open_edges, q.nonmanifold_edges), (0, 0));
    }

    /// RIM RECOVERY. An element whose own inward probe runs PARALLEL to a
    /// neighbouring face's staircase cannot be read where it stands, and no
    /// depth escapes it — the refusing boundary is sideways, not below. The
    /// element here sits on the +z face right up against an inactive slab at
    /// x >= 6, exactly the end-cap-against-the-cylinder case measured on the
    /// real STEP import.
    ///
    /// The field is the uniaxial patch, so the recovered value has a known
    /// exact answer: sliding along the surface must return sigma_xx = S, which
    /// is what says the nudge kept the tangent frame and the depth
    /// extrapolation intact instead of quietly reading a translated element.
    #[test]
    fn a_rim_element_is_recovered_by_a_sideways_nudge() {
        let (g, mut act) = unit_grid();
        let (mx, my) = (g.nx + 1, g.ny + 1);
        for k in 0..g.nz + 1 {
            for j in 0..my {
                for i in 6..mx {
                    act[(k * my + j) * mx + i] = false;
                }
            }
        }
        let o = opts();
        let s = 12.0;
        let u = nodal(&g, &|p| {
            [s / o.e0 * p[0], -o.nu * s / o.e0 * p[1], -o.nu * s / o.e0 * p[2]]
        });
        // First edge along +x, so e1 = +x and the search's k = 4 direction is
        // the -x one that walks away from the inactive slab.
        let z = (g.origin[2] + g.nz as f64 * g.h) as f32;
        let (ox, oy) = (g.origin[0] as f32 + 5.0, g.origin[1] as f32 + 1.0);
        let tris = vec![[ox, oy, z, ox + 0.6, oy, z, ox, oy + 0.6, z]];

        let mut off = o;
        off.rim_shift = 0.0;
        let blank = shell_stress(&g, &u, &act, &tris, &off);
        assert_eq!(blank.quality.skipped_unsupported, 1, "the element must be unreadable as it stands");

        let f = shell_stress(&g, &u, &act, &tris, &o);
        assert_eq!(f.quality.skipped_unsupported, 0, "the nudge should have recovered it");
        assert_eq!(f.quality.shifted, 1);
        assert!(f.quality.shift_max > 0.0 && f.quality.shift_max <= o.rim_shift,
            "shift {} outside the cap", f.quality.shift_max);
        let t = f.tris[0];
        assert!((t.sigma[0] as f64 - s).abs() < 2e-2, "sigma_xx = {} after the nudge", t.sigma[0]);
        for c in 1..6 {
            assert!(t.sigma[c].abs() < 2e-2, "sigma[{c}] = {} should vanish", t.sigma[c]);
        }
    }
}

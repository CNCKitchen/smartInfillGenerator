# filaSim — Design Document

*Resolved via design interview, 2026-06-10. Renamed to **filaSim** on 2026-07-01
(previously "InFEAll", named 2026-06-12; original working name "Smart Infill
Generator"). The GitHub repo / Cloudflare deploy path still carry the old slugs.*

## 1. Product definition

A **web-based tool** that takes a 3D-printable model, lets the user define loads and
constraints by clicking surfaces, runs a structural analysis + density optimization
**entirely in the browser**, and exports slicer-ready files where different regions of
the part get different sparse-infill densities — same stiffness target, less plastic
and print time.

Reference points:
- [Strecs3D](https://github.com/tomohiron907/Strecs3D) (BSD-3) — does region
  segmentation + 3MF export but requires *external* FEA results (VTU). We own the whole
  pipeline including analysis and the density–stiffness iteration.
- CNC Kitchen video ["Load dependent Infill placement: Smart Infill for FDM 3D prints!"](https://www.youtube.com/watch?v=q0YsC53mFvY)
  — the manual version of this workflow.

## 2. Resolved decisions (interview outcomes)

| # | Topic | Decision |
|---|-------|----------|
| 1 | Architecture | **All compute in-browser (WASM).** Zero hosting cost, models never leave the machine, works offline. No server compute path in v1. |
| 2 | Discretization | **Voxel grid** from **fast winding-number voxelization** (robust to triangle soup: holes, self-intersections, non-manifold). Matrix-free FEA with geometric multigrid. No tet meshing. |
| 3 | Input formats | **STL + 3MF in v1. STEP added 2026-06 via the `truck` CAD kernel** (Apache-2.0, pure-Rust → wasm-clean; OpenCASCADE was rejected — LGPL breaks the commercial-exception model, see #14). truck parses the BREP exactly and tessellates it; BREP faces are preserved as one-click selectable surfaces (the segmentation "CAD faces" source). **Known truck limitation:** its tessellation can TWIST trimmed periodic faces (cylinders) and emits developable-surface slivers — display artifacts only (the mesh is voxelized, so analysis is unaffected). We mitigate the slivers with longest-edge/aspect refinement, but the twist made it unshippable, so **STEP import is DEACTIVATED in the build as of 2026-06** — all code stays behind the `step` cargo feature; re-enable via `web/scripts/build-wasm.mjs` (add `step` to `--features`) + restore the `.step/.stp` accept lists in the UI. See §9. |
| 4 | Surface selection | **Auto-segmentation** (region-growing across edges with dihedral angle < ~30°, slider-adjustable) makes CAD-derived patches one-click selectable. **Brush/lasso + click-to-grow fallback** for organic meshes. |
| 5 | Loads & BCs (v1) | Fixed support, **elastic support** (Winkler foundation, bedding modulus k in N/mm³, σ = k·u — area-consistent axis springs per node; added 2026-06 because rigid Fixed patches artificially stiffen the part and produce edge stress singularities), **displacement support** (enforce any subset of the global X/Y/Z axes via stiff axis penalty springs — a roller/slider; `[true;3]` ≈ Fixed; added 2026-06. **2026-06: per-axis PRESCRIBED VALUE in mm** — 0 = the classic pin-to-zero, a non-zero value is an enforced motion (e.g. 1 mm in X), applied as an equivalent `k·value` penalty force so it rides the force RHS path and never invalidates the cached matrix; per-axis activate/deactivate + a value, since 0 ≠ off), surface force (total N over patch, defined as **X/Y/Z components OR a direction + magnitude**; the direction defaults to the selection's area-weighted average normal and is re-aimable by clicking a triangle on the model), pressure, gravity/self-weight, **frictionless support** (renamed 2026-06 from "slide"), **cylindrical support** (added 2026-07-25 — a cylindrical selection constrained in its OWN frame: radial / tangential / axial each free or fixed, penalty springs along the local directions of the fitted cylinder — the same fit the bearing load uses. Default radial+axial fixed, tangential free = a journal bearing / bolted-through hole; all three fixed = a press fit (≈ Fixed on a bore). Tangential-free deliberately leaves the axial spin as a real rigid-body mode for the §6 check to report rather than quietly locking it). *Note: frictionless on arbitrary (non-axis-aligned) patches via penalty/transformed constraints along averaged patch normal.* |
| 6 | Under-constraint check | Pre-solve: rank test of the 6 rigid-body modes against the constraint set + connected-component (floating island) check. On failure: **block the run and animate the offending rigid-body motion** so the user sees what's unconstrained. |
| 7 | Material model | **Walls + infill core.** Boundary voxels get solid-material skin stiffness (wall count × line width; defaults 2 × 0.45 mm, plus top/bottom shells). Interior voxels get per-pattern Gibson-Ashby law **E(ρ) = E₀ · c · ρⁿ**. |
| 8 | Optimization | **Continuous SIMP-style compliance minimization** under mass constraint using the *physical* E(ρ) (no artificial penalization — graded infill is the one case where intermediate density is printable). Optimality-criteria updates, ~50–100 multigrid solves. Then discretize to bins → **final verification solve** with binned densities + walls → report. |
| 9 | User control | **Infill-budget slider** ("X %" = target MEAN INTERIOR infill density, 10–70 — same scale as a slicer's uniform infill setting; the solid skin comes on top; revised 2026-06 from a total-mass % so low values make sense and the reference comparison is honest) + **comparison card**: "vs X% uniform infill at the same weight: +Y% stiffer", stiffness retained vs solid (%), mass, max displacement. **Goal "match uniform stiffness"** (2026-06, the dual problem): lightest design as stiff as a uniform X% print — one uniform solve sets the target compliance, then a guarded secant on the budget (warm-started passes, ≤5) lands the BINNED design within 2%; card leads with "same stiffness as X% uniform: −N% weight" (measured −28% on the smoke beam at 35%). v1.x: "solve for target displacement" (same mechanism, displacement target). |
| 10 | Density bins | **3 bins by default, values auto-placed** (revised 2026-06): the bottom level is PINNED at the 10 % printability floor ("just so it prints" — gyroid top surfaces sag below ~10 %), upper levels by strain-energy-weighted 1-D clustering in stiffness space E(ρ), and assignment is anchored at the optimizer's field with a bisected mass multiplier so the budget survives quantization. Rationale: E(ρ)=c·ρⁿ with n>1 is convex → stiffness per gram grows with density (the SIMP bang-bang argument), so load-bearing levels belong high, not at the histogram mean. Measured on the cantilever fixture: +15.2 % vs uniform at equal mass (was +13.9 % with plain density-space k-means). Cap 70 % (+ "consider solid here" flag for capped hot spots). Floor/cap and a manual level list are user-editable in ⚙ Settings (manual levels let calibrated densities be used verbatim; the mass-true assignment works for any level set). **Binary mode** (2026-06): interior is either the binary floor (default 5 %, printability) or 100 % solid — the optimizer runs SIMP-penalized (p = 3) so the field converges to black/white before quantization, while verification uses the calibrated pattern law (exact at both endpoints); export pins the pattern via per-modifier `sparse_infill_pattern` AND the object-level GENERAL `sparse_infill_pattern` (2026-06: the whole part prints in the chosen pattern, not just the modifiers); the UI offers only **rectilinear/concentric** (no profile-default). This is the SPARSE-infill pattern key — deliberately NOT object-level `internal_solid_infill_pattern` (newer Bambu Studio renames THAT key's `rectilinear` value to `zig-zag` and warns on every load; the `bambu` flavor maps rectilinear→zig-zag for the sparse key instead). Measured on the smoke beam at 30 %: +40 % stiffer than uniform at equal mass. Part's own infill setting = lowest bin; modifiers = higher bins. |
| 11 | Slicer output | **OrcaSlicer project 3MF + Bambu Studio** (shared dialect, pinned from sample — see §5) and **PrusaSlicer flavor** (`Slic3r_PE_model_config`). **Per-bin STL export always available** as universal fallback. Cura deferred. |
| 12 | Infill patterns | Calibrated E(ρ) for **gyroid (default), cubic, grid**. All other patterns: generic Gibson-Ashby fallback + warning. Grid's anisotropy documented as limitation. |
| 13 | Validation bar | **Solver unit tests vs analytic solutions (CI) + golden comparisons vs established FEA (CalculiX/Fusion) on ~5 representative parts.** Physical testing is post-launch content, not a release gate. |
| 14 | Source posture | **REVISED 2026-06: Open source, AGPL-3.0-only, dual-licensed.** Code: AGPL (network copyleft closes the hosted-fork hole; GPL alone would not). Copyright stays with Stefan via CLA (CONTRIBUTING.md) → commercial exceptions sellable to slicer/printer/CAD vendors (COMMERCIAL.md). Name/logo trademarked, NOT AGPL. Measured calibration data licensed separately (the verified-materials business must stay unforkable). **Standing rule: no third-party (A)GPL/LGPL/SSPL/BSL/NC code in the core, ever** — it would legally break the commercial-exception model; allowed: MIT/Apache/BSD/ISC/Zlib/CC0/MPL-2.0 (enforced via deny.toml + CONTRIBUTING.md). |
| 15 | Solid topology mode | **Material-removal topology optimization (2026-06), the third Optimize mode beside Graded / Binary infill (UI name "Part Topo").** Same SIMP engine, three swaps: (a) NO skin — `classify_cells` is bypassed, every solid cell is a design cell; (b) the lower bound is ersatz **void** (E_min ≈ 0, material actually removed) instead of a printability floor; (c) the eval law is **linear E = ρ** (SIMP-penalized p = 3 in the optimizer only, exact at the {void, solid} endpoints), and the output is **one watertight optimized shape** (marching-tets isosurface at ρ = 0.5 + the largest load-connected component), NOT density bins/modifiers. **Load/support patches are auto-frozen solid** (derived from the assembled fixed/spring/force nodes → incident cells, like a commercial optimizer's "keep regions") so material under a load/BC is never deleted. Kept material prints **solid (100 %)** — infill and topology stay separate features (combining them is a noted v1.x). **Self-supporting filter** (toggleable, variable overhang angle, build direction = global Z): a Langelaar-style layer-by-layer AM projection in the filter chain (`selfsupport.rs`) so the shape prints without supports; advisory (the staircase + smoothing can still nick the angle locally), default 45°. Budget knob = **retained volume fraction**; "match uniform stiffness" goal reuses the budget secant against the solid part as reference. Measured/expected: classic MBB/cantilever layouts. |

## 3. Engineering decisions (made during design, not interview-blocking)

- **Units:** internal system mm–N–MPa (consistent; stresses fall out in MPa, mass via
  tonne/mm³ → displayed in g). STL is unitless → assume mm with import-dialog override (inch/cm).
- **Stack:** TypeScript + React + three.js (react-three-fiber) UI. **Rust → WASM core**
  (one crate: STL/3MF parse, winding-number voxelization, segmentation, FEA, SIMP,
  marching cubes, 3MF writers). WASM threads (SharedArrayBuffer → site needs COOP/COEP
  headers) + SIMD. Zip/unzip via `fflate` (MIT) or Rust `zip` crate. No GPL anywhere.
- **Visual design (2026-06, "Werkbank"):** software styled as a measuring instrument —
  light warm-gray chassis, recessed input wells, CNC-Kitchen-orange accent, DRO-style
  result readouts, machine status strip. Layout: top bar (part + Export), caliper-scale
  step rail (1 Model … 6 Export, orange carriage on the active station), one panel
  showing only the active step, dominant viewport (view modes top-center, section plane
  bottom-left), results dock right, telemetry strip bottom. Result review happens ON the
  viewport (2026-06): the deformed view is labeled "Results"; the field picker floats
  under the view tabs, deflection playback bottom-center, and the legend hosts the
  click-to-edit color scale, the min/max-marker toggle, and a click-to-edit
  exaggeration factor. Type: Barlow / Barlow Semi
  Condensed / B612 Mono — all SIL OFL 1.1, self-hosted under `web/public/fonts/` with
  their licenses. Rejected drafts (drawing-office light, operator dark) kept in
  `design-drafts/` for reference.
- **Solver:** 8-node hex elements, matrix-free CG preconditioned by geometric multigrid;
  identical-element stiffness scaled per-voxel by E(ρ) — the standard topology-optimization
  formulation (cf. the 88-line/PolyTop lineage, all permissively published math).
- **Modifier mesh generation:** per-bin indicator field → marching cubes → Taubin
  smoothing (no shrinkage) → **min-region cleanup** (absorb slivers below ~ a few hundred
  voxels into the neighboring bin) → dilate by ~half a voxel so regions overlap slightly
  (no coplanar z-fighting, no uncovered slivers). Modifiers exported **nested/overlapping,
  ordered low→high density** — later modifiers win in Orca/Prusa, so denser regions
  override sparser ones; gaps are impossible by construction.
- **Performance budget:** default grid auto-sized to ~1–2 M active cells (device-memory
  aware); resolution presets Preview / Normal / Fine. Target: full optimize < ~60 s on a
  mid desktop at Normal. Warn when thin features span < 3 cells at chosen resolution.
- **As-printed analysis (2026-06):** Verify can solve the part AS PRINTED — skin
  (perimeters × line width) at 100%, interior at a uniform infill ratio through the
  calibrated pattern law: the same `evaluate` path the optimizer's baselines use, exposed
  as `solve_printed` with stress/SF on the homogenized eps (min SF, mass at the print
  settings and deflection feed the results dock). This makes the tool a general FDM-FEA
  whose accuracy IS the accuracy of the measured E(ρ) calibration. Voxel size optionally
  snaps to wall/k (`pick_voxel_size`) so the skin is an exact integer number of cell
  layers; hard 4M-cell cap, snap abandoned when even k = 1 would exceed it.
- **Composite skin (2026-06, toggleable):** `classify_cells` measures the wall band in
  FRACTIONAL cell layers — a cell the band only partially covers stays a design cell and
  records its covered fraction f; `build_eps` blends its stiffness Voigt-style
  (f + (1−f)·E_infill(ρ)), the same homogenization move as the infill law, applied at the
  surface. Surface cells exposed on several sides count the overlapping slabs (a convex
  corner at wall/h = 0.5 is 7/8 skin). Consequences: walls THINNER than a voxel stay
  representable (large parts no longer need h ≤ wall — the snap becomes an accuracy
  nicety), mass and "mean infill" weight composite cells by their infill share (1−f), the
  optimizer's sensitivities scale by (1−f), and modifier regions may reach the surface
  cells behind a sub-voxel wall (correct: the slicer prints perimeters there regardless and
  the modifier only sets the infill behind them). Validated against the composite-beam
  closed form at h = 1 mm / wall = 0.45 mm (legacy is ~30+% too stiff there, composite
  within ~10%). The checkbox lives in step 3 Properties (default ON); OFF restores the
  legacy whole-layer skin (round(wall/h), min 1 layer) — kept for comparison "for now".
  The dock's "skin resolution" shows fractional layers with a "composite" tag. Trade-off
  stated: surface stress/SF readouts smear over the cell — deflection/stiffness is the
  trustworthy output (unchanged advisory framing).
- **Smoothed stress display (2026-06, toggleable):** result fields are recovered to the
  grid NODES (volume-averaged over adjacent solid cells — ZZ-style; cell centers are the
  superconvergent points, the staircase checkerboard lives between them) and evaluated AT
  the display surface: trilinear interpolation at STL vertices (weights renormalized over
  valid nodes, nearest-cell fallback), exact nodal values on the voxel hull (its vertices
  ARE nodes → smooth shading). Applies to every cell field including SF, so the dock's
  min-SF follows the active mode. Pure post-processing — the solution is untouched and
  toggling re-fetches fields only. Checkbox "smoothed (nodal average)" lives in the
  results legend (default ON); OFF restores flat per-cell painting. NOT fixed by this:
  re-entrant-corner singularities (peaks there never converge — advisory framing stands).
  Considered and deferred: snapping boundary nodes onto the STL (body-fitted voxels) —
  legitimate isoparametric FEM but it breaks the one-KE-scaled matrix-free/SIMD fast path
  for boundary cells and needs heavy element-quality guards; revisit only if surface SF
  noise still bites after recovery.
- **Element density plot (2026-06):** the Mesh view's "color skin cells" tint was replaced
  by an "element density" plot — each cell colored 0–1 through the density ramp (skin = 1,
  interior = the print-settings infill ratio, or the OPTIMIZED per-cell density once an
  optimization result exists; composite surface cells blend by wall fraction). Works with
  the voxel-true section; legend shows the ramp and what the interior value means.
- **Capped section view (2026-07):** the section plane cuts like CAD, not like a clipped
  depth buffer. A stencil-buffer cap (three.js clipping-stencil technique: clipped back
  faces increment, front faces decrement, a plane quad fills where ≠ 0) closes the cut on
  every opaque surface — part mesh, mesh-view voxel hull, and the voxel-result surface.
  The quad is double-sided (the cut is viewed from the REMOVED side, where a one-sided
  quad culls away — the pre-2026-07 "hollow" look) and plain cuts use a clay tone
  (`CUT_FACE_COLOR`) clearly distinct from the part gray. In result views the cap is
  FIELD-MAPPED: `Model::section_volume` ships the recovered nodal field over the whole
  solution grid (void-adjacent nodes back-filled so the smooth surface can overhang the
  voxelization) plus the padded nodal displacements; both live as 3D textures and the cap
  fragment shader un-deforms its sample point (2 fixed-point steps of x = p − s·u(x),
  exaggeration-aware), trilinearly samples the field (manual texelFetch taps — no
  float-linear extension), and colors through the SHARED jet LUT — so banding, legend
  overrides, and |u|/component switches apply to the cut face automatically. The same
  payload reports the INTERIOR (solid-cell) extremes: the color range is widened to
  volume min/max (a skin+infill part often peaks at the perimeter/infill interface, not
  on the skin) and a log advisory names the interior peak and its location whenever it
  exceeds the surface max (or undercuts the surface min-SF). Envelope results and peel
  maps keep the plain cap (no single engine solution to slice).
- **Hover value probe (2026-06):** whenever a contour legend is on screen (result fields,
  density/regions views, mesh-view element density) the cursor carries a DRO-style readout
  of the value under it — barycentric interpolation on the displayed (possibly deformed)
  triangle of the active surface (STL or voxel hull), formatted per field (mm/µm, MPa,
  SF ×, %). Implemented as a raycast in the viewer; off whenever no legend is shown.
- **Print orientation (2026-06, Model step):** "Place on face" (click the surface the part
  prints on — its normal rotates to −Z) and ⟳X/⟳Y/⟳Z 90° buttons. Implemented as a rigid
  transform in the engine (`Model::transform`, 3×3 + translation) applied to BOTH the
  working and original meshes — exports carry the orientation; segmentation patches and BC
  triangle selections are index-based and survive; grid/results drop. The part re-seats on
  the plate (z-min → 0) after every transform. Z is the print direction: the layer-adhesion
  SF reads σzz, so orientation is a physics input, not cosmetics. Loads keep their world
  directions (documented in the panel).
- **Symmetry constraint (2026-06, Optimize step):** optional planar symmetry for the
  optimization. The plane uses the SAME combined gizmo as the section plane (translate
  along the normal + two rotation rings — arbitrary plane orientation), plus ⊥X/⊥Y/⊥Z
  align buttons and "Center" on the bbox; state is n·p = c, any normal. The plane is an
  EDITING AID: visible only while the Optimize step is active, nothing is running, and a
  setup-ish view is shown (hidden in deformed/density/regions views and during the run).
  Engine: design cells are mirror-paired by reflecting cell centers (`build_mirror_pairs`;
  nearest-cell, exact involution when the plane sits on a grid plane); each OC iteration
  averages paired sensitivities and densities, and the FINAL field is projected after
  filtering, so the output (and the bins/regions/exports built from it) is exactly
  mirror-symmetric. Cells whose mirror lands outside the part/in skin stay free.
  Asymmetric loads with symmetry ON are allowed — the result is then
  symmetric-but-suboptimal by design (the usual reason: two mirrored load cases, one
  printed part).
- **Minimum member size (2026-06, Optimize step):** a printability length-scale
  control, like the "minimum member size" knob in commercial topology optimizers.
  The optimizer's density filter (the anti-checkerboard/anti-sliver smoother) is the
  mechanism: a linear conic filter of radius `r` suppresses members narrower than
  ~its diameter `2r`, so the user's minimum member size `d` (mm) maps to
  `radius_cells = clamp(d / (2·h), 1.6, 8)` (`filter_radius_cells` in simp.rs). The
  key fix is that the radius was previously a fixed **1.6 cells** — a mesh-relative
  size, so refining the mesh shrank the protected feature and fine meshes went thin;
  expressing it in mm makes it **mesh-independent**. The 1.6-cell floor preserves the
  prior numerical behavior (`d = 0`/off ≡ before, and coarse meshes where `2r < 1.6`
  cells are unchanged); the 8-cell cap bounds the explicit filter's `(2r+1)³` stencil
  cost (the filter build uses a dense cell→slot array so even the capped radius stays
  cheap). **Default `d` = 4× line width** (a robustly printable smallest rib), exposed as
  an editable mm value with an "auto" reset; the panel warns when a fine mesh hits the
  8-cell cap (enforced size then ≈ `16·h`). This is **advisory**, not a hard
  guarantee — members below the size blur below the bin threshold and drop out, the
  same honest framing as the tool's other approximations. Heaviside/robust
  (eroded–dilated) projection would give a near-hard guarantee but pushes the field
  black/white, which fights graded infill's whole point (intermediate densities are
  printable); it stays a noted future lever for **binary** mode, alongside a
  PDE/Helmholtz `O(n)` filter for cheap large length scales. Applies to both graded
  and binary passes (same filter), and is constant across the stiffness-match secant.
- **Solid topology mode (2026-06, decision #15) — engine plumbing:** the mode is
  `OptimizeParams::solid_mode`; almost everything is reuse. `optimize_cached` branches
  the cell split: `classify_cells` (skin band) → `build_solid_split`, which makes the
  auto-frozen cells the "skin" (always-solid, eps = 1, excluded from the design vector —
  reusing the existing skin path verbatim) and every other solid cell a design cell with
  `skin_frac = 0`. **Frozen cells** are derived inside the optimizer from the assembled
  `NodeProblem` (the `fixed` ∪ spring ∪ force nodes → their incident solid cells, one-cell
  dilated), so no plumbing of a separate keep-set is needed and every BC type is covered.
  **`retain_bc` toggle (2026-06, default on):** off ⇒ no frozen cells, the whole part is
  free to be carved (pure topology optimization, load/support regions included); the
  connected-keep then has no anchors and falls back to the largest component.
  The wasm layer sets `floor ≈ 1e-3` (void), `cap = 1`, optimizer law p = 3 / coeff 1
  (penalization → black/white), eval law linear (exp 1 / coeff 1, exact at 0 and 1). The
  bins/clustering/modifier-3MF tail is skipped; instead the continuous field is
  isosurfaced at ρ = 0.5 (the existing `extract_iso` + Taubin smooth), the **largest
  connected component touching a frozen region** is kept (floating islands dropped), and
  that single mesh is the result — visualized in the Regions/density views and exported as
  one **STL** (a single-object project 3MF is a small follow-up — the modifier-3MF writer
  takes a fixed base part, so solid mode needs the optimized mesh AS the base). Comparison
  card reframes to "vs solid part: −N% mass at equal stiffness"; `stiffnessVsSolid` is
  unchanged. UI name: **"Part Topo"**.
- **Export isosurface threshold (2026-06):** the level the EXPORTED geometry is cut from
  the CONTINUOUS optimized field is user-tunable AFTER the run (separate from the budget /
  density target — this is the iso level, not the mass goal), for **Part Topo and binary**.
  `Model::set_iso_threshold(t, smooth_iters)` re-extracts from `x_cont`: Part Topo re-runs
  the connected-keep (anchored to the frozen load/support cells, stored as `anchor_cells`);
  binary keeps the design cells denser than `t` (no keep — sparse infill supports interior
  islands). **Both extract via `extract_region` on the BINARY keep indicator (iso 0.4) — the
  same watertight path the run uses (2026-06 fix).** Extracting the CONTINUOUS field at an
  arbitrary level instead produced sliver/degenerate triangles wherever the level grazed the
  flat boundary nodes (≈0.5), which the smoother then tore into holes/spikes on the exported
  STL. Relatedly, the aggressive Taubin λ/μ (0.63/−0.65) was reverted to the STABLE textbook
  0.5/−0.53 — the aggressive pair folded thin features; strength now comes from the pass
  count (`SMOOTH_PASS_MULT`) on the clean base mesh, not from pushing λ/μ. Re-smoothed, regions replaced; lower
  `t` keeps more material (chunkier), higher trims it leaner. **Unified with the density
  cutaway (2026-06):** for Part Topo/binary this is ONE `densityThreshold` slider —
  previewing the cutaway AND setting the export level (for Part Topo the cutaway
  `density_isosurface` injects the frozen cells as solid so it matches the body; in infill
  modes that injection is SKIPPED — `anchor_cells` there is the whole wall skin and would hide
  the interior, so the cutaway stays the dense core only); graded keeps a display-only cutaway
  (its regions are bin sets, no single iso level). The Region-smoothing slider lives in the
  Export step. Iteration cap raised 40 → 80 (complex parts can still be moving at 40); the
  progress UI reads "iteration X of max N" since convergence usually stops it earlier.
- **Result presentation polish (2026-06):** finishing an optimization jumps straight to the
  Export step with the Regions view active. The slider is renamed **"Fine-tune surface"** and
  INVERTED (left = retain less, right = retain more) since a lower iso level keeps more material
  — `value = 100 − densityThreshold`. **Part Topo render fix:** the optimized body coincides
  with the original envelope on retained faces, so the ghosted envelope hull moiréd against it
  (z-fight between two differently-tessellated coincident surfaces — only near iso levels that
  sit on the envelope plane). Fixed by dropping the envelope hull in the density/regions views
  for a solid result (`SceneManager.setResultSolid`), rendering the body opaque, and a small
  `polygonOffset` on the cutaway; infill modes keep the ghost hull + translucent modifiers.
- **Aggressive region smoothing (2026-06):** Taubin λ/μ moved from 0.5/−0.53 (pass-band
  kPB ≈ 0.11) to 0.63/−0.65 (kPB ≈ 0.048 — a tighter band removes more), and `smooth_regions`
  runs `SMOOTH_PASS_MULT` (= 4) Taubin passes per slider unit, so the 0–40 slider tops out
  at 160 passes — enough to fully melt the voxel staircase while staying volume-preserving
  (no net shrink). *(Superseded 2026-07: λ/μ reverted to 0.5/−0.53, then Taubin replaced
  entirely for regions — see below.)*
- **Constrained region smoothing (2026-07):** the slider's Taubin filter could never melt
  the terraces a BINARY voxel extraction leaves on shallow slopes — wide treads are
  low-frequency *along the surface*, inside Taubin's pass band at any pass count (the
  aggressive-λ/μ experiment above found the ceiling). `smooth_regions` now runs
  **constrained Laplacian** smoothing (SurfaceNets-style, `bins::constrained_smooth`):
  pure λ = 0.5 diffusion — which converges to the minimal-area surface, flattening
  terraces completely — with every vertex clamped to a ball of radius
  `SMOOTH_CLAMP_H` (= 0.6)·h. The clamp replaces Taubin's μ step as the
  anti-shrink/anti-collapse guarantee: staircase amplitude is ≤ h/2 < 0.6·h so it can
  flatten fully, while thin members, holes, and sharp edges can never drift more than
  sub-voxel — the export's dimensional error stays below one cell by construction.
  `smooth_regions` runs THREE stages: (1) a short Taubin pre-pass (2 + slider/4 passes)
  that melts the needle/tent spikes marching tets grows at single-voxel corners — the
  constraint centers are captured from these DE-SPIKED positions, because clamping around
  the raw positions gives every spike a protected ball around its own tip and it survives
  the whole pipeline 0.6·h tall (first-print feedback 2026-07-09); (2) the constrained
  diffusion; (3) a 2-pass Taubin polish for the C0 kinks where the clamp bound. Slider
  mapping unchanged (0–40 units × `SMOOTH_PASS_MULT` = 4 passes; diffusion reach at max
  ≈ √(0.5·160) ≈ 9 cells). Taubin (stable λ/μ) remains for the smooth-field preview
  meshes (live skeleton, density cutaway) which have no staircase to fight.
- **Blurred-indicator extraction (2026-07, `extract_region_smooth`):** mesh smoothing
  alone still left immovable pimples (second print feedback 2026-07-09). Root cause is in
  the EXTRACTION, not the smoother: a binary indicator quantizes the lattice node values
  to eighths, so at iso 0.4 many crossing edges around one node interpolate to t ≈ 0.9 —
  clusters of near-coincident vertices ("knots") whose uniform-weight Laplacian is ≈ 0.
  NO umbrella-operator smoother (ours, Meshmixer's shape-preserving, Blender's Smooth)
  can move a vertex whose neighbors all sit on top of it. Fix at the source: all export
  regions extract via `extract_region_smooth` — ONE 7-point cell-blur pass (center 2,
  faces 1, /8) over the indicator before marching tets. Node values become continuous:
  vertices spread evenly (no knots), and single-voxel junk drops below the iso before it
  is ever meshed (isolated cell peaks at 0.25, proud bump cell at 0.375 < 0.4) while
  members ≥ 2 cells survive — the same thin-feature floor the unblurred node averaging
  already imposed (a 1-cell beam never exported: raw node values 2/8 = 0.25 < 0.4).
  Nesting of graded modifier regions is preserved (blur is monotone). Flat-face dilation
  is nearly unchanged (0.23·h vs 0.20·h outward at iso 0.4).
- **Self-supporting AM filter (2026-06, `selfsupport.rs`):** a Langelaar-style
  layer-by-layer projection inserted between the density filter and `build_eps`, so the
  printed field (hence the exported shape) overhangs at most the chosen angle from the
  build plate. Build direction is **global Z** (the part is already oriented Z-up, so the
  layer-adhesion SF and this filter share one convention — no new axis). Per layer from
  the plate up, the printed density ξ_e = `smin(ρ_e, smax_{s ∈ support(e)} ξ_s)` with
  `smin(a,b) = ½(a+b−√((a−b)²+ε))` and `smax` a P-norm over the supporting cells in the
  layer below; the lateral support reach in cells = `round(1/tan θ)` clamped to
  `[0, MAX_REACH]`. **Angle convention (2026-06): θ measured from the horizontal plate,
  0–90° — 0° allows flat overhangs (no constraint, reach = MAX), 45° = the classic
  one-cell rule, 90° = vertical growth only (reach 0).** Cells on the plate layer and
  frozen/solid cells are full supporters (ξ = 1). The forward pass and its transpose
  (chain-rule reverse sweep, recomputed from the filtered field — stateless) plug into the
  OC sensitivity flow exactly like the density filter. Toggle = skip the stage.
  **Available in EVERY mode** (2026-06): in Part Topo it shapes the removed material; in
  graded/binary infill it constrains the dense regions (unsupported cells fall to the floor
  density, not void). **Advisory** (matching the tool's other approximations): it guarantees
  the *optimizer's field* is printable, but the staircase + region smoothing on the final
  mesh can still nick the angle locally. A finite-difference gradient test guards the
  transpose. Future lever: a Heaviside/robust projection for a near-hard guarantee.
- **Directional skin: top/bottom shells (2026-06):** `classify_cells` models the printed
  shell structure the way a slicer builds it. WALLS (perimeters × line width) are an
  IN-PLANE band from each layer's outline (per-slice 2D BFS — no leaking through
  top/bottom faces); TOP/BOTTOM SHELLS (layers × layer height, "Top/bottom layers" +
  "Layer height" in Properties, defaults 5 × 0.2 mm) are a VERTICAL band from up/down-
  facing surfaces via per-column contiguous solid runs (internal cavities get shells
  above/below, like sliced parts). 0 layers = open-top showpieces: infill runs to the
  surface, and the exports say so. Bands combine exactly (opposite slabs add and clamp;
  orthogonal bands overlap independently) and reuse the composite-skin fraction machinery
  unchanged. Exports carry the assumed counts: Orca/Bambu `top_shell_layers` /
  `bottom_shell_layers`, Prusa `top_solid_layers`/`bottom_solid_layers` (object level,
  next to wall_loops/perimeters). Layer height itself is NOT exported — it's a global
  process choice; like line width, the user matches it to their profile.
- **Cut-cell convention — Finite-Cell occupancy (2026-06):** every boundary cell carries a
  3×3×3-supersampled OCCUPANCY fraction in `grid.scale` — the share of the cell actually
  inside the STL. The occupancy also decides the cell SET (Finite-Cell / ersatz-material):
  a cell joins the solid when occupancy ≥ `BOUNDARY_FLOOR` (0.15), which **includes cells
  whose center is outside but the surface cuts** (so the part never protrudes past its mesh
  — the original complaint) and **drops sub-floor slivers** (the small-cut-cell conditioning
  / false-alarm guard). Occupancy scales stiffness (`build_eps` and the plain solve multiply
  by it), mass (all dock masses occupancy-weighted), the optimizer's infill weights, the
  element-density plot, and the hull display (which now encloses the part). Interior cells
  stay exactly 1, so exact-fitting test grids are unchanged.
  - **Why this convention (decided by benchmark, not guess — `tests/meshbench.rs`):** an
    earlier interim version (2026-06, "center-occ") kept the center-inside test for the SET
    and only derated center-inside boundary cells — which biases volume/mass LOW (one-sided
    derating). An 8-case harness compared five conventions (center-full, center-occ, inflate-
    derate, inflate+floor, majority-50%) against analytic/textbook truth: sphere & rotated-box
    volume, grid-phase robustness, rotated-square cantilever stiffness, Kirsch plate-with-hole
    stress, solid round cantilever, thin-walled tube, and a shoulder-fillet Kt (Betancur et al.,
    Tecciencia 12(23) 2017, D/d=1.5). Findings: **inflate-derate + 0.15 floor wins on every
    axis** — volume bias ≈0 (vs center-occ −5 to −13% on thin walls), lowest phase wobble
    (CoV 0.009% vs ~0.3%), accurate stiffness, AND most-accurate peak stress on curved features
    (Kt within ~1–3% on the fillet where binary conventions over-read 12–28%, because occupancy
    derating tempers the staircase stress spikes). The floor removes the lone pure-inflate
    coarse-mesh sliver false-alarm (min-SF dip) while costing ~1% volume. The harness stays in
    the tree (`cargo test -p filasim-core --test meshbench -- --ignored --nocapture`) so any future
    change is one command from re-validation.
- **Custom analysis resolution (2026-06):** the Preview/Normal/Fine presets (~100k/300k/1M
  cells) gained a "Custom…" option where the user sets the CELL SIZE h in mm (seeded from
  the current grid); the panel shows the implied cell count and warns when it's past the
  4M cap (engine coarsens to fit), absurdly coarse, or coarser than the wall.
- **Mesh view (2026-06):** the STL stays visible as a transparent overlay on the voxel
  hull, so the discretization quality is visible at a glance. Force arrows are solid
  shaded glyphs with a value label ("12 N") — an ArrowHelper's line shaft vanished when
  viewed end-on, leaving an unexplainable floating dot above the part.
- **Post-optimize wait (2026-06):** after convergence the pipeline runs the binned
  verification solve plus uniform and solid REFERENCE solves (comparison card) and region
  extraction. The two reference solves now run at a relaxed tolerance (max(tol, 5e-4) —
  compliance converges much faster than the residual; the solver cache doesn't key on tol,
  so warm starts survive), which removes most of the silent wait between "converged" and
  results.
- **Stop/cancel (2026-06):** running solves and optimizations are cancellable. The worker
  is blocked inside wasm, so a postMessage can never arrive mid-call — instead the UI
  thread sets a SharedArrayBuffer flag (available because the site already ships COOP/COEP
  for threaded wasm; without isolation the Stop button hides). The wasm side installs a
  thread-local checker (`filasim_core::cancel`); the MGCG loop polls it every CG iteration and
  the SIMP loop every outer iteration, surfacing a `Cancelled` error ("■ Stop" button in
  the busy chip → "Solve/Optimization stopped." notice, no error toast). The partial CG
  iterate is kept as a warm start for the next run; the flag re-arms at the start of every
  solve/optimize op. The Mesh view exposes the model: a skin-cell tint
  (legend checkbox) and a VOXEL-TRUE section — cells on the far side of the plane drop
  out entirely (`surface_mesh_where`, plane in three.js normal·p + c ≥ 0 convention,
  recut debounced while the gizmo drags) so the interior cells and the modeled wall
  thickness are inspectable instead of a hollow planar slice. Stated approximations:
  nominal skin thickness exact only on flat faces (voxel staircase on curves), ONE
  isotropic skin thickness (real top/bottom shells are layers × layer height — not
  modeled separately yet), homogenized infill, stiffness isotropic (strength anisotropy
  IS modeled via the SF variants). Print properties (perimeters, line width, pattern,
  infill %) live in step 3 "Properties", shared by verify, optimizer and export — no
  duplicates.
- **Materials:** presets PLA, PETG, ABS, ASA (E₀, ν, density, tensile strength σₜ, layer
  adhesion σₜᶻ), user-editable. Safety factors (2026-06): three fields — "material"
  (σₜ·rel(ρ)/σᵥM), "layer adhesion" (σₜᶻ·rel(ρ) vs TENSION σzz across the layers, Z-up
  build direction; compression cannot delaminate → SF = cap, 10), and the default "worst case"
  = per-cell min of both (the results dock states which limit governs). Graded infill's
  allowables scale with the same Gibson-Ashby factor as its stiffness; inverted colormap,
  red = critical low. ADVISORY readouts: STRENGTH anisotropy is modeled this way, but
  stiffness anisotropy and shear-mode delamination are not, and none of it is a certified
  safety factor.
- **Project persistence:** single JSON project file (embedded mesh + setup) download/load;
  auto-save to IndexedDB.
- **Out of scope v1:** assemblies/multi-body, thermal/dynamic loads, mobile browsers.
  Print-orientation stiffness anisotropy was out of scope here until 2026-06; now a
  planned v1.x item (transverse isotropy, see §9) — toolpath-direction in-plane
  orthotropy remains out of scope permanently. Amended 2026-07-27 (§23): toolpaths
  MAY be read from user-supplied G-code to measure WHERE material is (as-sliced
  verification), never WHICH DIRECTION it is stiff in.

## 4. Pipeline

```
Import (STL/3MF) ─► Segmentation (dihedral region-growing)
      │                     │
      ▼                     ▼
 Winding-number        Surface picking UI ─► Loads/BCs (N, MPa, g)
 voxelization                │
      │                      ▼
      ▼              Constraint sanity: RBM rank check + islands ─► block+animate if bad
 Voxel model (skin/core tagged)
      │
      ▼
 SIMP loop: [multigrid solve → OC density update] × ~50–100   (infill budget from slider)
      │
      ▼
 Volume-weighted 1-D clustering → N bins (floor/cap)
      │
      ▼
 Verification solve (binned ρ + walls) ─► comparison card
      │
      ▼
 Marching cubes per bin → smooth → cleanup → dilate
      │
      ├─► Orca/Bambu project 3MF        (part + modifier_parts, §5)
      ├─► PrusaSlicer 3MF               (Slic3r_PE_model_config)
      └─► per-bin STLs (universal)
```

## 5. Orca/Bambu 3MF output spec (pinned from `Cube.3mf` sample)

Container (OPC zip): `[Content_Types].xml`, `_rels/.rels`,
`3D/3dmodel.model` (+ `3D/_rels/3dmodel.model.rels`), `3D/Objects/<name>_1.model`,
`Metadata/model_settings.config`, `Metadata/project_settings.config`, plate
thumbnails/json. Generated by BambuStudio 02.06 / OrcaSlicer 2.4.0-alpha.

Key facts to reproduce:
- **Production extension required** (`requiredextensions="p"`): root `3dmodel.model`
  holds one `object type="model"` composed of `<component p:path="/3D/Objects/x.model" objectid="…">`
  entries with UUIDs; actual meshes live in the Objects file. Part mesh = objectid 1,
  each modifier mesh = its own objectid.
- **`Metadata/model_settings.config`** is where modifier semantics live:
  - part: `<part id="1" subtype="normal_part">`
  - modifier: `<part id="N" subtype="modifier_part">` with metadata keys:
    `name`, `matrix` (row-major 4×4), `extruder` = `0`,
    **`sparse_infill_density` value="50%"** — and nothing else.
    **Field finding (2026-06, two rounds of real-Orca testing):** the
    sample's `wall_loops="0"` strips perimeters where a modifier touches the
    surface. Final: modifiers override **only** `sparse_infill_density`;
    walls/shells inherit from the part. The OBJECT level carries
    `sparse_infill_density` (base bin) and `wall_loops` = the in-app
    perimeter count, so the print matches the FEA skin assumption
    (perimeters × line width); line width itself stays profile-controlled.
  - `<plate>` block with `model_instance` (object_id / instance_id / identify_id) and
    `<assemble>` transform for plate placement.
- We emit modifier meshes in part-local coordinates with identity matrices (sample's
  non-identity matrices come from its reused cylinder primitive — not needed for us).
- `project_settings.config` in the sample is a full 30 KB print profile. We deliberately do
  NOT embed it — that would force a print profile over the user's selected printer/filament.
- **Project recognition (2026-06, RESOLVED by diffing a Bambu re-save).** Without it the
  loader pops *"The 3mf is not from Bambu Lab, load geometry data and color data only"* and
  **drops the modifiers**. The discriminator that flips the loader's `is_bbl_3mf` flag is a
  **`schemas.bambulab.com/package/2021/cover-thumbnail-*` relationship in `_rels/.rels`**.
  Our writer now emits: that relationship (+ the generic OPC `metadata/thumbnail`) pointing
  at `plate_1.png`/`plate_1_small.png` — **a real square snapshot of the optimized part
  rendered from the live three.js view** (`SceneManager.captureThumbnail` → bytes threaded
  through `export_3mf`), falling back to a tiny embedded 1×1 placeholder if the capture
  fails — `Application = "BambuStudio-…"`
  (real OrcaSlicer exports claim BambuStudio too), and a `Metadata/slice_info.config` with
  the `X-BBL-Client` header — all WITHOUT a `project_settings.config`, so the user's profiles
  stay intact. The modifier encoding itself was already correct (a Bambu re-save preserved
  our `sparse_infill_pattern=concentric` modifier verbatim). Still a test matrix across Orca
  2.x / Bambu versions to confirm.

Extracted sample lives in `_sample_extracted/` for reference during development.

## 6. E(ρ) calibration

Law: `E(ρ) = E₀ · c · ρⁿ` per pattern (Gibson-Ashby). Initial constants from literature
(bending-dominated patterns n ≈ 2; gyroid closer to n ≈ 1.3–1.5) refined with CNC Kitchen
measured stiffness-vs-density data for gyroid/cubic/grid. Constants exposed in an advanced
panel. Fallback pattern law: conservative generic n = 2.

## 7. Top risks

1. **WASM solve performance** at useful resolutions — *mitigate first* (Phase 1 spike is
   exactly this; threads + SIMD + multigrid are the known-good recipe).
2. **Voxel resolution vs thin walls/ribs** — feature-size warning, local refinement later.
3. **Orca/Bambu 3MF compatibility drift** across versions — golden-file tests, minimal
   `project_settings` strategy, version test matrix.
4. **Segmentation quality on ugly meshes** — brush fallback guarantees a path; corpus of
   "Thingiverse horrors" as test fixtures.
5. **SharedArrayBuffer hosting constraints** (COOP/COEP headers) — host on a static CDN
   that supports custom headers; single-thread fallback mode.

## 8. Build plan

| Phase | Scope | Exit criterion |
|-------|-------|----------------|
| 1. Core spike (risk-first) ✅ **done, see PHASE1_RESULTS.md** | Rust→WASM: STL parse → voxelize → multigrid elasticity solve → displacement field | Cantilever matches analytic within tolerance; ~1 M cells solved in seconds on desktop |
| 2. Setup UI ✅ **done** | three.js viewer, drag-drop import, segmentation + brush picking, loads/BCs, RBM check + animation | A novice can set up a bracket case unaided |
| 3. Optimization ✅ **done** | SIMP loop, bins + clustering, verification solve, comparison card, density/displacement views | Mass slider → stable binned result with reported stiffness retention |
| 4. Export ✅ **done** (Prusa writer + golden FEA comparisons still open) | Marching-tetrahedra regions, Orca/Bambu writer, per-bin STLs, 3MF import | Sample-equivalent 3MF opens clean in Orca & Bambu with densities applied — **manual Orca open-tests passed** (final: modifiers override only sparse_infill_density; the part carries the user's wall_loops) |
| 5. Beta hardening | Dirty-mesh corpus, perf tuning, materials panel, docs/limitations page, project save | Public free beta |

## 9. Open items

- [ ] **Calibration data**: locate/compile CNC Kitchen stiffness-vs-density measurements for gyroid/cubic/grid (else schedule a short test series). The ⚙ Settings page already exposes c and n per pattern.
- [ ] **Transversely isotropic stiffness (v1.x)** — from FDM-FEA literature review 2026-06:
  printed solid material has E_z typically 10–25% below E_xy; pattern anisotropy (grid) on
  top. Print direction is globally Z in the grid, so a transversely isotropic material
  (E_xy, E_z, G_xz, ν's per material card) still yields ONE reference KE scaled per voxel —
  the matrix-free/SIMD fast path survives. Toolpath-direction in-plane orthotropy stays out
  of scope (we are pre-slice by design; §23 reads toolpaths for placement only, not
  direction). Supersedes the §3 out-of-scope entry.
- [ ] **Offline RVE homogenization tool** — small offline Rust tool: periodic-BC FE
  homogenization of gyroid/cubic/grid unit cells per density → E(ρ) curves incl.
  anisotropy tensors. Fills calibration gaps where measurements are missing, provides
  grid's anisotropy for the item above, cross-validates measured data. Output cards are
  part of the proprietary calibration asset (license model §2.14).
- [ ] **Shear-mode layer adhesion SF** — current SF checks tension σzz only; add in-plane
  shear τ across the layer plane against a calibrated shear allowable (Mode-II analogue).
  Small change in stress.rs; removes the documented "shear-mode delamination not modeled"
  caveat.
- [ ] **Calibration validity window** — c, n per pattern are only valid near the layer
  height / line width they were measured at; state that window in the materials panel and
  the limitations docs (no extra calibration dimension yet).
- [ ] **Name/branding** for the tool.
- [ ] Minimal `project_settings.config` experiment (what Orca tolerates) — Phase 4.
- [ ] Orca/Bambu/Prusa version test matrix definition.
- [ ] **STEP tessellation quality (truck limitation, 2026-06).** truck parses
  geometry exactly but its tessellation is weak: (a) developable faces
  (cylinders/extrusions) come out as full-length slivers — mitigated by the
  aspect-aware longest-edge refinement in `mesh.rs::capped_edges`; (b) trimmed
  periodic faces can come out TWISTED (spiral strips connecting top/bottom rings
  with an angular offset; an isolated cylinder-with-cutout: 13% of edges spiral
  up to 177°, vs 0% in the CAD's own STL). Both are DISPLAY-only — the mesh is
  voxelized so analysis is correct — but the twist looks broken. truck's
  non-robust `triangulation` avoids the twist but fails outright on those faces;
  we're on the latest truck (0.4/0.6/0.3). **DEACTIVATED in the build (2026-06)**
  because the twist is too visible to ship — all code stays behind the `step`
  cargo feature (not enabled by `build-wasm.mjs`); a STEP file now hits the
  "STEP import unavailable in this build" guard in `mesh.rs::from_stl`. Re-enable
  = add `step` to the `--features` in `build-wasm.mjs` (both ST + MT builds) and
  restore the `.step/.stp` accept lists + labels in `App.tsx`/`StepPanel.tsx`.
  Real fix before re-enabling = re-tessellate analytic
  faces (cylinder/cone/plane) ourselves in their natural 2D parameter space from
  truck's correct BREP + boundary polylines (the surface vertices truck emits are
  exactly on the true surface). Dev scaffolding kept: `filasim-wasm` debug exports
  `step_face_report` / `step_face_stl`, harness `stepnode_test.mjs`.
  **SUPERSEDED 2026-07-24 by §18**: STEP tessellation moves to meshStep (JS-side);
  the truck path gets deleted once §18 M1 is proven.
- Self-weight: engine supports it, UI hides it (negligible for desktop plastic prints; revisit for large/heavy parts).

## 10. Future simulation types (requested 2026-06, not scheduled)

- **Inertia relief + point masses** (quadcopter frames and other free-flying
  parts): no supports — applied loads (motor thrust at arms) are balanced by
  d'Alembert inertial body forces from the rigid-body acceleration computed
  off the total load and the mass distribution. Needs: lumped **mass points**
  attachable to surfaces (motors, battery, ESCs) entering both the mass
  matrix and the balancing acceleration; solver-side it is the same K but
  with a self-equilibrated RHS and the 6 rigid-body modes projected out of
  the Krylov space (our RBM machinery from the constraint check provides the
  modes). Fits the existing MGCG solver well.
- **Modal analysis + frequency optimization**: lowest eigenpairs of
  K φ = λ M φ (lumped mass incl. mass points) via matrix-free LOBPCG/Lanczos
  preconditioned by the existing multigrid; display mode shapes with the RBM
  animation path. Optimization objective "maximize first resonance
  frequency" (Rayleigh-quotient sensitivities — known to need mode-switching
  care). Useful for drone frames (prop-wash excitation) and machine parts.

## 11. Result organization & staleness (interview 2026-06-16)

**Problem.** The viewport had ONE "Results" tab fed by ONE live solution: whatever
ran last (as-printed solve, solid solve, or the optimized design's verification
solve), with nothing labeling which. Editing a load / mesh / material *destroyed*
the result (snapped back to Setup). Users couldn't tell what they were looking at
or compare the optimized design against the homogeneous print.

| # | Topic | Decision |
|---|-------|----------|
| 1 | Availability | **Retain finished results in memory, switch instantly** (not re-solve-on-switch, not label-only). The comparison experience is the point. |
| 2 | Result set | **Manual population** — results exist only after you run them. But ONE Optimize yields several at once because the engine already solves them: **Optimized**, **Uniform · equal mass** (the "evenly distributed" baseline at the optimized mean density), and **Solid** (CAD-ideal reference). **As printed** comes from Solve once (As printed). No arbitrary verification runs — "as printed" in the Verify tab *is* the verification run. |
| 3 | Equal-mass is free | The optimize pipeline ALREADY solves the equal-mass uniform field (`x_uniform = mean_binned`) and the solid field for the comparison card (`pipeline.rs`, `c_uniform`/`c_solid`), then **discarded their displacement vectors** (`let (c_uniform, _, _) = …`). We now KEEP `u_uniform`/`u_solid` and surface them as selectable results — near-zero extra compute. |
| 4 | Selector placement | A result dropdown **inside the Results view only**, in the floating field-chip beside the STL/Voxel + field-type controls. Density/Regions tabs are untouched (they belong to the optimized run; a uniform field has no density map) and don't show the selector. |
| 5 | Provenance window | A small **top-left overlay, legend-style** (`.provenance`), showing the SELECTED result's **inputs only** (kind · mode/goal · budget or infill % · pattern · levels · material · mesh h/cells · solver run/convergence), plus a stale notice. Outputs (mass, max deflection, min SF, comparisons) appear **once**, in the results dock — which follows the selected result: as-printed entries get the printed dock, optimized/uniform/solid the optimizer dock, and its deflection readout tracks the selected step/envelope/baseline. The optimizer dock leads with max deflection and a **comparison instrument**: deflection bars for equal-mass uniform vs optimized vs 100 % solid, with the two takeaways "+X % stiffer than N % uniform at the same weight" and "Y % of solid stiffness at Z % of the weight" — plus an **efficiency instrument** (stiffness ÷ weight, solid = 100 %, derived from the summary's compliance ratios) and a **safety-factor instrument** (min SF, worst load step for the optimized design, per-design stashed eps so allowables track each design's densities; infill modes only, persisted additively as `optMinSf`) ranking uniform / optimized / solid (2026-07 consolidation). |
| 6 | Staleness — non-destructive | Changing an invalidating input no longer drops results; it **marks them stale** (badge in the dropdown, caution in the provenance window, export guard) and the result stays viewable. Re-run **from the origin step** (Solve once / Optimize) — no in-place re-run button. |
| 7 | Staleness — per-result signature | Each result records the inputs it was built from; a change stales **only** dependents. Shared (geometry/pose, mesh resolution/snap/composite, loads & supports, material) → all stale. Optimized + Equal-mass → also budget/goal/mode/levels/min-member/symmetry/self-support/skin (Equal-mass is stale exactly when its parent Optimized is). As printed → also print infill/pattern/perimeters/line-width/shells/layer-height. Solid → shared only. |

**Enabling backend change (extends the open K2 `EngineSession` item).** Displacement
coloring (`|u|`, `ux/uy/uz`) is computed client-side from each result's cached buffer,
so switching those is instant with no engine round-trip. Stress/strain/SF fields are
computed in wasm from the *active* solution (`Model.solution` + `solution_eps`), so
instant switching of THOSE requires the engine to hold several solutions and activate
one for field queries: `Model.stash_result(id)` snapshots the live `solution`/`eps`
under a key; `Model.activate_result(id)` swaps a stashed pair back in; `clear_results()`
drops them. All results of one part share the same grid, so a stash is just the `u`
vector + its `eps` (no grid copy). The optimize pipeline additionally builds `Solution`s
for the kept `u_uniform`/`u_solid` and stashes them next to the optimized one. Retention
is capped by **replacing a same-kind result on re-run** (the list can't grow unbounded);
a resolution/geometry change clears the stash (every result is stale anyway). Verify
solve/optimize touches with regbench + the wasm smoke test (the pipeline change only
stops discarding two vectors — the numerics are byte-identical).

## 12. Project save / load — `.filasim` files (interview 2026-06-16)

**Problem.** Work was ephemeral — reload the page and the model, loads, settings,
and results were gone. Users need to save and reopen a project.

| # | Topic | Decision |
|---|-------|----------|
| 1 | Results in the file | **Embed the FEA results (instant reopen), toggled.** Re-deriving from the saved density field is cheap, but the user chose to store the displacement buffers so reopen needs zero compute. A "results" checkbox in the Save control includes/excludes them. |
| 2 | Model storage | **Embed the original imported file** (self-contained, shareable). On open it re-imports + replays the orientation, reproducing the exact working mesh so the triangle-index load/support selections restore correctly — embedding the *processed* mesh would re-tessellate differently and scramble them. |
| 3 | Results-excluded reopen | **Keep the optimized design.** The compact density field is always saved, so a small file still restores the optimized design (Density/Regions + 3MF re-export); deflection recomputes when you re-run Optimize. |
| 4 | Heavy data | Just the **displacement vector per result** (+ its `eps`). Stress/strain/SF derive from displacement on the fly, so they're never stored. |

**File format** — one **stored-zip** (`filasim_core::zip`, the same writer behind the 3MF
export), extension `.filasim`:
- `project.json` — schema + app version, all session settings (material/curve *values*
  used — self-contained), the loads/supports (triangle indices), the cumulative
  orientation matrix, the `optSummary`/region densities, and the result roster (metadata
  only) when results are included.
- `model.<stl|3mf>` — the original imported bytes, verbatim.
- `design.bin` — compact optimized design: the per-design-cell binned density + `x_cont`
  + bins + centers + the skin/eval scalars needed to **re-derive** the region meshes and
  stress `eps` on load (no region geometry is stored — it rebuilds via `classify_cells`
  + `extract_region` + `smooth_regions`, deterministic for the restored grid).
- `results/<id>.f32` — `[displacement][eps]` per retained result (only when included).

**Orientation.** `Model` tracks a cumulative transform (`transform_accum`, composed in
`transform()`); `transform_matrix()` returns it for the manifest. On open: re-import the
original file (canonical pose) → push settings → `transform(savedMatrix)` once → push
loads → restore. Because re-import reproduces the canonical subdivision and the transform
doesn't reindex, the saved BC triangle indices stay valid.

**Engine API.** `export_project(modelBytes, entry, manifest, includeResults)` assembles the
zip; free fns `project_manifest`/`project_model` pull the manifest + model out; `Model`
methods `restore_optimization(designBlob)` (rebuild `self.opt` + the optimized `eps`) and
`restore_result(id, blob)` (inject a displacement into the stash) are driven by
`restore_project(zipBytes)`. The worker keeps the original bytes (`lastModel`) for save and
stages the zip between the two-phase open (`openProjectModel` → push settings → `openProjectRestore`).

**Verified** with a smoke round-trip: orient → optimize → save → re-import the original
file + replay the transform + restore reproduces the regions, vertex density, displacement
(< 1e-4), and stress field, and re-exports the 3MF; the design-only save restores the
design with no results. regbench stays byte-identical (the optimize tail only snapshots
already-computed fields).

**Deferred.** The "few-second re-verify" on a results-excluded reopen (re-solve the
restored design's verification + baselines instead of a full re-optimize) — the fallback
today is re-running Optimize. The on-disk format is uncompressed (stored zip); add DEFLATE
if file size becomes a concern.

## 13. Multiple load steps (interview 2026-06-17)

**Problem.** A part lives as ONE flat `bcs: Bc[]` (store.ts) — every BC applied in a single
simultaneous solve. Real parts see several distinct load situations (a bracket pushed, then
pulled, then twisted), and an infill design should survive ALL of them, not just one. There
was no way to define several load cases, run them in one pass, step through their results, or
optimize one design against the set. (The "Step" in the wizard rail is a workflow STATION, and
`step.rs` is the STEP CAD format — neither is an FEA load step; this section adds the real
thing.)

| # | Topic | Decision |
|---|-------|----------|
| 1 | Data model | **One shared `bcs: Bc[]` (geometry/selection/baseline defined ONCE) + a thin per-step OVERRIDE layer — never duplicate BCs.** Add `loadSteps: LoadStep[]` + `activeLoadStepId` to the store; `LoadStep = {id, name, overrides: Record<bcId, {active, force?, pressure?}>, includeInOptimize, weight}`. An absent override field inherits the base BC; `active` defaults true. The effective BC for a step = base `Bc` merged with its override. |
| 2 | Single-case stays trivial | A new/imported model has exactly ONE step with empty overrides. While `loadSteps.length === 1` the Loads panel renders **exactly as today** and NO table appears — editing a force writes the base `Bc` directly. The table only materializes when the user adds step 2. Zero friction for the common case. |
| 3 | Per-step constraints | **Supports toggle active/inactive per step, everywhere — including optimization** (cost accepted). Their selection and parameters (pinned axes, elastic stiffness) stay SHARED; only on/off varies per step. (Per-step support *parameters* would be a wider override — deferred, see below.) |
| 4 | Per-step forces | **Full components per step** — the override stores a complete `[Fx,Fy,Fz]` (and a per-step pressure value), not a scalar multiplier. No scalar-vs-vector ambiguity; a step's load is edited outright. |
| 5 | Solve cost / grouping | Group steps by **constraint signature** (the active support set + params). The solver cache keys on `fixed`/`springs` but deliberately **NOT** `forces` (solve.rs:433-434), so steps that share fixtures share ONE stiffness-hierarchy build and differ only by a cheap RHS swap + warm-started MGCG (solve.rs:492-503). Keep a **per-step** `last_u` (not the single shared one) so a tension step doesn't warm-start from a torsion step and inflate iterations. Worst case = N rebuilds when every step pins a different DOF set. |
| 6 | Optimizer objective | **Weighted-sum compliance with editable per-step weights** + a per-step **"include in optimization"** toggle (both in the weight panel). Aggregate `se = Σ(wᵢ/Σw)·seᵢ` at the strain-energy stage (simp.rs:853-867) BEFORE the density filter / symmetry / self-support so those run once; the OC bisection + stiffness-match secant (pipeline.rs:137-277) and `update_eps` (mg.rs:921) are untouched. NOT min-max (non-smooth, deferred). |
| 7 | Per-step scope | **Only loads/BCs vary per step.** Material, mesh resolution, infill budget and optimization mode stay GLOBAL — one part, one material, one mesh, loads vary. |
| 8 | Results & step-through | One `ResultEntry` per **(kind, step)**, tagged with an optional `loadStepId` (existing entries → null/global). A **load-step selector** in the Results view, orthogonal to the kind picker; reuses `activate_result`. Per-step buffers preloaded when steps ≤ 5, lazy beyond. |
| 9 | Envelope result | A client-side reduction over the per-step buffers → per-vertex **max von Mises / min safety factor** ("does the part survive ANY load?"), shown as a pseudo-step in the selector. The view the user usually acts on. |
| 10 | Legend | **Shared fixed color range across all steps** so magnitudes compare honestly (today the legend auto-ranges per result, Viewer.tsx:362-365) + a small **"fit" button** by the legend that rescales to the current step on demand. Deform exaggeration stays global (`referenceMaxDisp`, store.ts:1039) so deflections are comparable. |
| 11 | Persistence | **STAY at `PROJECT_SCHEMA = 1`** (the loader hard-rejects schemaVersion > 1, store.ts:2610); add an **optional** `loadSteps` field to the manifest. The loader synthesizes a single step from `mf.bcs` when it's absent → existing `.filasim` files AND single-step new files interoperate across versions; only multi-step files need new code. BCs are re-id'd on load (store.ts:2623), so serialize override keys by BC order and remap after re-id; re-id step ids too. |
| 12 | Naming | Internally rename the wizard "Step" concept to **"Station"** (`activeStation`, etc.) to kill the clash with the FEA "Load step"; user-facing FEA term stays **"Load step"**. (Falls back to "Load case" for the FEA term if a code-wide rename is too invasive in the moment.) |

**Build order** (each milestone shippable, each gated by regbench + the wasm smoke test per
the §11 / architecture-hardening convention): **(1) data model + persistence** ✅ DONE — store fields,
additive save/load, single-step default; no behavior change. **(2) standard multi-step solve** ✅ DONE
(2026-06-18) — the load-step table UI, per-step results, the viewer selector, shared legend + fit
button. Done as: `runSolve` branches to `solveAllSteps` only when `loadSteps.length > 1` (single-step
path is byte-identical, not just regbench-identical — it's the same code); result identity became
**(kind, step)** with stash key `resultStashId` = bare kind for one step else `kind::stepId`; the
viewer got a kind dropdown + a `.stepsel` step dropdown; the legend PINS its range across a same-kind
step switch (auto-fit on kind switch) with a "⤢ fit to step" button. Step ids are now persisted so
`kind::stepId` result keys survive reload. **(3) envelope result** ✅ DONE (2026-06-18) — an "Envelope ·
worst case" pseudo-step (sentinel `loadStepId`) is appended to any kind with ≥2 steps. It has NO stashed
solution: selecting it renders the part UNDEFORMED, colored by a client-side per-vertex reduction over
the steps (MIN for safety factors — "does it survive any load" — MAX for everything else incl. |u|,
σᵥᴹ). Computed lazily by activating each step's stash + reducing, cached and invalidated on re-solve;
banding/fit/legend all work since it's a scalar-field path. Stripped on save, re-derived on load.
**(4) multi-load optimizer** ← NEXT — weighted-sum, include toggles + weights, `se` aggregation;
optimize is still single-load (active step) until then. Milestone 4 touches the optimizer and must stay
regbench-byte-identical for the single-step path. Also bonus (2026-06-18): **discrete contour banding** —
click the result legend bar to quantize the color scale into hard steps (classic FEA bands), scroll the
bar to change the count (2–20). Shared LUT rewrite; session-only, not persisted.

**Deferred.** Per-step support *parameters* (different pinned axes or elastic stiffness per
step) — only on/off varies in v1; a fuller override is a later decision. Min-max (worst-case)
optimization objective. A hard cap / eviction policy for very large step counts on fine meshes.

## 14. Pre-push gate & the beam regression suite (2026-07-01)

One command — `node scripts/preflight.mjs` — is the gate before a major push,
formalizing the "gated by regbench + the wasm smoke test" convention. **Hard**
gates (fail the run): `cargo test`, `regbench --check`, the wasm smoke test.
**Advisory** (reported, never block): `cargo fmt --check`, `cargo clippy` — the
tree ships no `rustfmt.toml`, so default rustfmt disagrees with the house style;
promote both to hard once a `rustfmt.toml` captures the style and clippy is clean.

**Beam suite** (added to `regbench`): one canonical 64×8×4 mm rectangular
cantilever, run **solid** and at **uniform 30 % infill**, at two mesh sizes
(h = 1.0 → ~2k cells; h = 1/3 → ~55k cells), in three load cases:
- **tension** (axial) — anchor: exact uniaxial `ux = FL/AE` (ratio ≈ 1.0);
- **bending** (transverse tip) — anchor: Timoshenko tip deflection;
- **modal** (root-clamped, 6 modes) — anchor: Euler–Bernoulli mode 1 (wide band;
  a thick hex beam is shear-stiff, so this only guards a gross mass/unit slip).

The rectangular (2:1) section separates all six modes so they are individually
interpretable. Modal is **regression-anchored** (all 6 freqs drift-guarded at
0.5 %) with the analytic ratio kept only as a sanity metric.

**The key check** is the mesh-independent solid↔infill ratio. Solid and infill
share a mesh, so discretization cancels and the ratio must equal the exact
`E(ρ)=coeff·x^exp` (stiffness) / mass-`x` closed form: deflection × `1/x^exp`
(=6.086 at x=0.3), frequency × `x^((exp-1)/2)` (=0.740). This isolates the
E(ρ)-vs-mass wiring independent of mesh error — the classic place a unit/scale
bug hides. Measured 6.085806 / 0.740083 at BOTH mesh sizes.

**Benchy voxelization**: 3DBenchy at h = 1.0 (coarse ~90k) and h = 0.4 (fine
~1.4M cells), regression-anchored (no analytic volume): cell/element counts,
solid volume, and bbox as QUALITY; time / Mcells·s⁻¹ as INFO.

Solve **speed** is guarded by INFO metrics only (iteration counts, modal
V-cycles — deterministic — plus wall-clock): the human reads the deltas before
pushing; no hard time budget (machine/thread noise would make it flaky).

## 15. Validate Orientation — pitch/roll layer-adhesion sweep (interview 2026-07-05)

**Problem.** Print orientation decides where the layer planes lie, and layer adhesion is the
weakest direction — but the tool only evaluates the orientation the model happens to be in
(`sfz` against hard-coded +Z, lib.rs:2816). The user wants to find the *strongest* orientation:
sweep pitch/roll, score each by the worst layer-adhesion safety factor, show the whole landscape
as a heatmap, click any point to preview that orientation live, and commit the best one.
(Inspiration: Ansys SpaceClaim's orientation map — but ours is physics-per-pixel, not heuristics.)

**Key insight (kills the obvious cost).** The structural solve is **isotropic** (fem.rs:36) and
loads/constraints rotate with the part, so the stress field in the part's frame is
orientation-independent. Only the failure criterion depends on the build direction **n**.
Therefore: **solve ONCE, keep the full per-cell stress tensor (all 6 components already exposed,
stress.rs:18), and per orientation just project the traction on the layer plane** —
σₙₙ = n·σ·n and shear τₙ = |σ·n − σₙₙ n|. The 37×37 heatmap costs one solve plus a trivially
parallel tensor projection, not 1,369 re-solves. This also makes the criterion flip-symmetric
(quadratic in n), so a hemisphere of orientations is the complete domain.

| # | Topic | Decision |
|---|-------|----------|
| 1 | Failure criterion | **Combined normal-tension + shear interaction** on the layer plane: `(⟨σₙₙ⟩₊/Sᵗᶻ)² + (τₙ/Sˢᶻ)² ≤ 1/SF²`. Tension-only normal traction (compression never counts against adhesion — matches existing `sfz` semantics). New material-card property **`shear_strength_z` (Sˢᶻ)**, **default 0.6 · strength_z** until Stefan's shear test data lands; additive in PROJECT_SCHEMA = 1. At n = ẑ with τ ignored this reduces to today's `sfz`. |
| 2 | Which design is scored | **The currently solved design** — the stress field of the currently selected result (uniform or optimized), so the heatmap always agrees with the viewport. NO per-orientation re-optimization (the self-support cone makes the design orientation-dependent — that's the post-Apply optimizer run, and the map marks itself stale after it). Hence the feature name: **"Validate Orientation"**, a decision aid on the design you have, not a global optimum claim. |
| 3 | BC masking | Peaks at rigid constraints are mesh-divergent singularities; at loads they are real-ish (distributed tractions). **Mask a fixed ring (2–3 cells, graph distance) around constraint node sets only — never around force/pressure regions.** The per-BC node lists already exist (attach.rs:88). Masked cells are **greyed/ghosted in the viewport** while the panel is open, and the readout reports BOTH masked min-SF (drives the heatmap color) and unmasked min — nothing is silently hidden. Same mask everywhere (heatmap scoring + readout). |
| 4 | Heatmap domain | **Square pitch × roll, each ±90°**, n = Rx(pitch)·Ry(roll)·ẑ — covers the hemisphere exactly once; (0°,0°) = current orientation. Yaw is irrelevant (rotation about ẑ changes neither layers nor overhangs). **Dense 5° sweep (37×37 = 1,369 samples) with a progress bar**; progressive 15°→5° refinement + principal-stress cell pruning are the fallback if too slow at ~1M cells. |
| 5 | Score per pixel | Per cell per **load step** evaluate the criterion, **min across steps** (envelope semantics — a step's delamination is fatal regardless of optimizer weight), then min across unmasked cells. **Heatmap colors by layer-adhesion SF only** — the material (von Mises) SF is orientation-independent and would only flatten the map into a plateau; the selected-pixel readout shows all three (layer / material / overall SF). |
| 6 | Preview vs Apply | **Clicking a pixel is always preview-only**: display-side rotation (build direction up, plate under z-min) + recolor with that n's per-cell layer SF; engine state untouched; closing the panel restores the view. Explicit **"Apply orientation"** commits: `transform()` (drops grid/solution/results, lib.rs:1045) → re-voxelize → auto re-solve → re-run the sweep so the map re-centers at the new (0°,0°). Readout shows **predicted vs re-solved** min layer SF so voxelization drift (stair-step realignment) is visible, not discovered. BC selections are index-based and survive the transform. Plate seating is display-only (no gravity in the solve). |
| 7 | UI placement | **Inside station 5 · Optimize** as a collapsible "Validate orientation" section (NOT a new rail step, NOT in results — needs a solve, and the check→apply→re-optimize loop lives in Optimize anyway). Heatmap gets a flyout/expanded view; crosshair at (0,0), marker on the global best; Werkbank styling. |
| 8 | Support volume (later) | Second metric in the SAME panel as a toggle/tab when it lands. It is NOT flip-symmetric, so its domain extends **roll to ±180°** (2:1 rectangle; the SF layer simply repeats in the outer half). Needs new overhang-face detection + support-volume estimation (selfsupport.rs is an optimizer density filter, not a detector). |

**V1 exclusions.** Support volume (dec. 8), yaw, gravity/self-weight, per-orientation
re-optimization, anisotropic *stiffness* (solve stays isotropic; only the failure criterion is
directional), progressive refinement (dec. 4 fallback), user-tunable mask radius.

**Build order** (each gated by regbench + wasm smoke test): **(1)** material card + criterion ✅
DONE (2026-07-05) — `shear_strength_z` (default 0.6·Sᵗᶻ derived at use time; optional τᶻ column in
the material card, blank = auto), `sfz`/`sf` cell values are the interaction criterion at n = ẑ;
wasm `set_material` gained an optional 6th arg (old callers keep working); theory manual §4.7
updated. **(2)** sweep kernel ✅ DONE (2026-07-05) — `filasim-core/src/orient.rs`: fused
6-component tensor pass, closed-form principal-stress prune (drop cells whose best-possible SF
stays ≥ cap at every n), 26-neighbor constraint-ring mask (`RING_DILATIONS = 2` + node seeding ≈
3 cells; Fixed/Frictionless/Displacement/Cylindrical only — loads and the compliant Elastic
foundation stay scored), pixel-parallel sweep returning (scored, all) per pixel; 6 unit tests (hand-calc uniaxial /
shear / compression, flip symmetry, prune bound). wasm API `orientation_sweep_begin(ids, stepDeg)`
(ids = result-stash ids to fold worst-case, [] = current solution; returns meta JSON) →
`orientation_sweep_rows(start, count)` (chunked so the worker posts progress between calls) →
`orientation_sweep_end()`. Smoke: grid dims/cap/symmetry, center pixel ≤ min sfz, cantilever
physics anchor (layers ⊥ X worse than flat), multi-step fold = elementwise min of per-step sweeps.
**(3)** panel UI ✅ DONE (2026-07-05) — collapsible "Validate orientation" section in station
5 · Optimize (`web/src/ui/ValidateOrientation.tsx`): jet-flipped canvas heatmap (matches the SF
legend exactly — same colormap function), ＋ current / ◎ best / ◉ selection markers, chunked
`orientationSweep` worker op with determinate progress bar (buildSim pattern), readout rows
(scored + all-cells layer SF at the pixel, orientation-independent material floor via
`materialSfMin` in the begin meta, best orientation, "material governs" hint). Click-to-preview:
`layerSfField(dir, ids)` recolors via the scalar-field path (smoke-anchored: at n = ẑ it equals
the `sfz` field elementwise) + `SceneManager.setOrientationPreview` rotates part/wireframe/BC
markers/result groups about the part center, display-only; preview cleared on
invalidation (`clearEnvelopeCache` + in-flight-sweep token) or Exit preview (full restore via
re-activating the result). UX revisions after Stefan's first test (2026-07-05): section renamed
**"Optimize orientation"**, always visible (not collapsed); axes are user-facing **rotation X /
rotation Y** (= pitch/roll internally); sweep completion lands directly in the preview at the
current orientation — part UNDEFORMED (zero-displacement push, envelope-style), STL surface
forced, and `resultField` switched to `sfz` so the legend says "Safety factor — layer adhesion"
instead of the previous field's label; Best / Current jump buttons; rotation X/Y NumInputs
stepping 5° (snap to grid); heatmap supports DRAG (pointer capture) with trailing-edge coalescing
of `layerSfField` fetches (one in flight, latest wins — the worker never floods); Best = the
HIGHEST worst-case layer SF (max of the per-pixel minima); the map is DELETED whenever inputs
change (`markResultsStale` — loads/material/print epochs — calls `clearOrientationSweep`, which
also orphans an in-flight sweep); **"Include interlayer shear (τᶻ)" checkbox** — one engine flag
(`set_layer_shear`, off ⇒ effective shear allowable = ∞) so the sfz/sf fields, the sweep and the
preview all reduce to pure cross-layer tension identically (smoke: shear off ⇒ sfz never more
critical); session setting, survives model reload/project restore, never invalidates the
solution. Round 4 (2026-07-05, after voxel-mode testing): preview NULLS the volumetric section
field on entry (the stale cap was probed in the old result's units under the SF formatter —
"−10.85×" was really −10.85 MPa; envelope had the same discipline) and no longer forces the STL
surface; **voxel display supported** via `layer_sf_voxel_field` (per-cell crisp, owning-cell
value per hull vertex) with **constraint-ring cells returned as NaN and painted flat grey** —
the shared LUTs are now 256×2 (row 0 colormap at uv.y 0.25, row 1 neutral grey at 0.75 for
non-finite values; section-cap shader, density uv writers and `setBanded` updated to address
row 0 explicitly; extremes tracker already skips NaN). The greyed-mask deferral from (3) is
thereby DONE for the voxel surface; the smoothed STL surface stays unmasked by design (nodal
recovery would smear NaN). Deferred to (4): GREYED mask cells in the viewport (needs a viewer feature; the panel's
scored-vs-all numbers carry the honesty meanwhile) and plate seating in the preview pose.
**(4)** Apply flow ← NEXT — transform + auto re-solve + re-sweep + predicted-vs-actual readout,
greyed mask cells, preview plate seating. **Apply must rotate ALL load directions WITH the part**
(forces, moments, acceleration vectors — §16 dec. 8), deliberately breaking the Model-step
"loads keep world directions" convention for this one flow: the sweep scored the service load
case as attached to the part, so keeping loads world-fixed on Apply would re-solve a different
problem than the pixel the user clicked. (Mass points and BC selections transform with the part
in every flow; only load *directions* differ between the two conventions.)

## 16. Acceleration loads & remote point masses (interview 2026-07-09)

**Problem.** Every load today is a surface traction; there is no inertial loading. Printed
parts routinely carry components (motors, batteries, cameras) whose *mass* — not a contact
force — is what loads the structure under gravity, shock or maneuver ("survives a 6g crash").
Smearing a component's weight over its mounting face loses the lever arm: a motor hanging
40 mm off a bracket loads it in bending, not compression. This section adds an
**acceleration** load type plus **dummy masses** — a mass value at a remote CG point,
attached to a selected surface, whose force AND transported couple load the patch
(a "remote point mass").

**Existing machinery (found 2026-07-09).** (a) `assemble()` already takes
`gravity: Option<(accel mm/s², density)>` and lumps a uniform body force per occupied cell
(attach.rs:275) — plumbed through wasm `set_gravity` / EngineClient but never called by any
UI, and its **uniform density is wrong for graded infill** (a 20 % cell weighs like solid
skin). (b) The moment BC already realises an exact-resultant deformable couple on a patch
with no MPCs/rotational DOFs (attach.rs:565) — precisely the transport mechanism a remote
mass needs. (c) Units are consistent mm–N–MPa, so mass × acceleration = N falls out clean
(density g/cm³ → ×1e-9 tonne/mm³, mass g → ×1e-6 tonne, 1 g₀ = 9810 mm/s²).

| # | Topic | Decision |
|---|-------|----------|
| 1 | Mass coupling behavior | Per-mass **`behavior: "deformable" \| "rigid"`, in the schema from day one; default deformable; deformable ships first, rigid is its own later milestone.** Deformable = load-only: statically equivalent force `F = m·a` + transported couple `M = (p − c) × F` (p = mass point, c = patch area-weighted centroid) distributed over the patch — reuses the force + `moment_forces` machinery verbatim, adds NO stiffness (patch stays as compliant as the bare part; conservative for displacements, Saint-Venant caveat within the first cells, same tier as bearing/moment). Rigid = penalty spider from patch nodes to a 6-DOF virtual master at the mass point, master statically condensed out (free 6×6 block): operator gains per-node 3×3 diagonal blocks (elastic-foundation character) + one **rank-6 coupling term** per rigid mass — the one genuinely new solver capability; must thread through SIMD/threaded matvec, MG preconditioner (pass-through), RBM check, optimizer solves; penalty scaling vs the Chebyshev smoother is the convergence risk to retire. UI copy states it honestly: "Deformable (load only) / Rigid (stiffens the mounting face)". |
| 2 | Sign convention | **Field convention ONLY: "every mass feels F = m·a along the entered vector."** Gravity = 1g pointing −Z, weight pulls down; "5g sideways shock" = enter 5g sideways. The ANSYS frame/d'Alembert convention (enter frame acceleration, force opposite) is NOT offered — anyone thinking in frames can negate a vector. Input = direction + magnitude (force load's dual-mode pattern), displayed in **g by default** (new "acceleration" quantity kind in units.ts, g / m/s² selectable), one-click **"1g ↓" preset**, convention stated in one panel line. |
| 3 | Part self-weight | **Always on whenever an acceleration is active** — no checkbox. Body force scaled per-cell by the volume-fraction field: `f_cell = ρ_mat · volfrac_e · a · h³` lumped to the 8 nodes, in all three model states (uniform: skin 1 / interior infill ratio / boundary occupancy-weighted; optimized: per-cell ρ; printed: homogenized) — the same field the mass readouts already composite. The dormant uniform-density hook is upgraded, not reused as-is. |
| 4 | Optimizer treatment | Self-weight makes acceleration steps **design-dependent loads** (lighter design ⇒ smaller load). Chosen: **track the load, skip the extra gradient term** — recompute the body force from the current density field every SIMP iteration (cheap next to a solve), keep the standard compliance sensitivity, drop `2uᵀ(∂f/∂ρ)`. Gradient slightly inconsistent, biased toward KEEPING mass in self-weight-loaded regions (the safe direction); the classic low-density parasitic pathology is blocked because E(ρ) is physical (exp 1.5–2.0) and ρ is floored at min printable infill. Verification solve is exact regardless. Full design-dependent sensitivity + sign-guarded OC = follow-up ONLY if a self-weight-dominated regbench case ever oscillates. Blocking accel steps from optimization was rejected — a drone arm optimized ignoring its motor masses under 6g is the headline use case. |
| 5 | Data model | **Acceleration is a load ENTITY in the shared `bcs` list** — kind `"accel"`, the first selection-less BC (`tris` becomes kind-dependent; every `bc.tris`-touching path gets a kind guard). Named ("Gravity", "Cornering 3g"), a row in the steps table, per-step override `{active, accel vector}` exactly like forces; **multiple accel entities sum vectorially** when active in the same step ("crash" = Gravity + "6g lateral"). Masses: kind `"mass"` with `{tris, massGrams, point, behavior}`; per-step override = `active` only (a component's mass isn't a per-step quantity; a per-step value override stays available as a future additive field). Rides ALL existing rails: naming, roster, per-step toggles, optimizer include/weight. |
| 6 | Engine API | New `BcKind::Mass { point, mass }` in filasim-core so the couple transport happens where the patch centroid is actually known; the worker resolves each step's active accelerations to ONE summed vector for the existing `assemble()` gravity/accel parameter. Envelope pseudo-step and per-step optimized results work unchanged (per-step results roster, §13). |
| 7 | Mass placement UI | **Numeric XYZ DRO fields; the point initializes at the area-weighted CG of the selected surface** (zero lever arm — neutral, predictable; users have component CGs from CAD). Viewport: filled sphere at the point + spider lines to the patch + name/mass label, so the lever arm is always visible. Panel: **live readout of resolved \|F\| = m·\|a\| and transported \|M\|** for the shown step — makes the lever arm visible pre-solve and catches unit slips instantly. 3-axis drag gizmo = fast follow (not gating); click-to-place rejected (a mid-air point has no raycast depth). |
| 8 | Frames | **Mass points transform WITH the part** on every reorientation (they are physical components bolted on — like the index-based selections). **Acceleration vectors stay world-fixed on Model-step rotations**, same documented rule as force loads ("all load directions stay world-fixed; re-check after reorienting") — one convention, no per-kind exception. The Validate-Orientation **Apply flow is the deliberate exception** and rotates all load directions with the part (§15 build item 4). |
| 9 | Rotational effects | **Linear acceleration only in v1.** Centrifugal (ω) / angular acceleration (α) loads — impellers, prop adapters — are reserved as a future selection-less load kind `"rotation"` (axis point + direction, ω, α); the position-dependent body force is a modest extension of the same per-cell loop, and every mass already has a coordinate for the `m·ω×(ω×r)` term. Nothing in this design blocks it; it brings its own questions (axis UI, RPM units, stress stiffening) to its own interview. |
| 10 | Mass metrics | **Dummy masses are EXCLUDED from every part-mass metric** — mass card, "−N % mass" claims, optimizer mass budget all mean *printed part mass*; external components aren't design mass. Setup panel shows an informational "attached masses: N g" line so nobody wonders. **Comparison card: each design carries its own true weight** (the solid baseline is heavier and carries a bigger self-weight load — the honest comparison of the two printable artifacts); fine-print note when accel steps exist. |
| 11 | Preflight & RBM | **Soft advisory warning** (never a blocker) when a mass has no step with any active acceleration — almost always "added the motor, forgot gravity". The RBM/mechanism check must **count body forces as loads per component** (the dormant gravity path never fed `load_nodes`/`hasLoads`): with self-weight on, every component with mass carries load, and an unconstrained island under acceleration is an RBM failure the check must catch. |
| 12 | Accel visualization | A selection-less load has no geometry anchor: draw **one labeled arrow at the part's bbox centroid** in the entity's roster color, visible when that entity is active in the displayed step — same visual language as surface loads, body-anchored. |
| 13 | Persistence | **STAY at PROJECT_SCHEMA = 1, strictly additive** (load-steps precedent, §13 dec. 11): new kinds `accel`/`mass` + fields (`massGrams`, `point`, `behavior`, override `accel`) are optional; old projects load unchanged, projects without the new kinds round-trip byte-identical. |

**V1 exclusions.** Rigid behavior (schema-ready, ships as its own milestone), rotational
loads (dec. 9), the drag gizmo (dec. 7), per-step mass value override (dec. 5), frame/
d'Alembert input convention (dec. 2), modeling the mounted component's stiffness (that is
"model the bracket as geometry", not a solver feature).

**Build order** (each milestone shippable, each gated by regbench + the wasm smoke test;
no-accel paths must stay **byte-identical**): **(1) engine** — `BcKind::Mass` (deformable:
force + transported couple about the patch centroid), per-cell volume-fraction self-weight
(replaces the uniform-density hook), per-step accel resolve, RBM/`hasLoads` body-force
awareness; regbench additions: *lever-arm analytic* (tip mass m at offset r on the §14
cantilever ≡ hand-composed tip force mg + moment mgr — must match to solver tolerance) and
*self-weight cantilever* (1g, no dummy mass, vs q·L⁴/8EI band); theory-manual section on
inertial loads. **(2) data model + UI end-to-end (deformable ships here)** — store kinds +
kind-guard sweep on `tris` paths, steps-table rows, panel (g-unit accel entity + 1g preset;
mass DRO fields + CG init + |F|/|M| readout), viewport (sphere/spider/label, centroid accel
arrow), preflight warning, additive persistence, attached-masses line. INTERIM: accel-carrying
steps are excluded from optimizer include with an advisory note (§13 precedent: "optimize is
still single-load until milestone 4"). **(3) optimizer** — dec. 4 (track load per iteration,
standard sensitivity), remove the interim exclusion, comparison-card own-weight semantics +
fine print; optimizer regbench case. **(4) rigid behavior** — penalty spider + rank-6
condensed operator term, convergence validation vs the Chebyshev smoother at 1M cells,
`behavior` toggle UI enabled.

**Deferred.** Per-step mass value override (additive when needed — "full vs empty tank").
Rotational load kind (dec. 9). Drag gizmo for the mass point. Full design-dependent
sensitivity + sign-guarded OC (dec. 4 contingency).

## 17. Strength-driven optimization — SF-target goal (interview 2026-07-24)

**Problem.** Both existing goals are stiffness-driven: "budget" (min compliance at a fixed
mean density) and "match" (least material to match uniform stiffness). Users who ask "will
it break?" want a strength goal — "use as little material as possible such that the safety
factor is at least N". Two hard sub-problems drove this interview: (a) elastic stress at
re-entrant corners ("notches") is mesh-divergent, so a raw max-stress criterion chases
artifacts and recedes under refinement; (b) the target can be unreachable even at full fill
(the optimizer's "full" is the cap, 0.70 by default, and skin cells are not designable), so
infeasibility is routine product behavior, not an error path.

**Existing machinery (found 2026-07-24).** Per-cell SF fields already exist for display:
`sfm` (von Mises vs in-plane strength), `sfz` (layer-adhesion tension+shear interaction,
§15), `sf` = min of both, SF_CAP 10 (filasim-wasm/src/lib.rs:3014-3060); graded allowables
scale by the same Gibson-Ashby factor as stiffness so the display factor cancels. Stress is
per-cell at hex centers (stress.rs) with optional ZZ-style nodal recovery for smoothing.
The "match" goal already implements a guarded secant on budget with the criterion evaluated
on the verified binned design (pipeline.rs:196-335). Design variables are interior densities
in [floor 0.10, cap 0.70]; skin is always-solid and not designable. The literature's
stress-constrained hazards (singularity of vanishing elements, thousands of local
constraints needing adjoint + p-norm aggregation, Le et al. 2010) mostly do NOT apply:
graded mode is a bounded sizing problem, not 0/1 topology.

| # | Topic | Decision |
|---|-------|----------|
| 1 | Goal shape | **Third goal alongside budget/match: minimize material s.t. SF_crit ≥ target** (default target 2.0, user-editable). Not a constraint bolted onto the existing goals (muddier UX, harder problem) and not max-SF-at-budget (users have a load and want a margin). |
| 2 | SF measure | **Per-project toggle: material / layer adhesion / both; default = both** (`sf` field) — "optimizer says SF 2.0" must match what the SF display shows, and layer adhesion is the failure mode FDM parts actually die from. |
| 3 | Algorithm | **Staged. M1 = outer guarded secant on budget reusing the match machinery**: inner layout stays stiffness-driven OC (unchanged), SF_crit is evaluated on the **verified binned design** after each pass, budget walks to the smallest value with SF_crit ≥ target. Tolerance band sits ABOVE target only (never accept below — unlike match's symmetric ±2%); bisection fallback guards non-monotonic blips. **M2 (only if M1 measurably over-spends)**: local redistribution — inflate per-cell floors where SF is violated, `floor ← floor·(target/SF)^(1/n)` (Gibson-Ashby strength exponent), re-run layout. Textbook stress-constrained SIMP (p-norm aggregate, adjoint solves, MMA) rejected as machinery the bounded-density problem doesn't need. |
| 4 | Criterion (the notch answer) | **SF_crit = the MINIMUM of the smoothed criterion field over the scored cells** — literally the minimum of what `sfx`/`sfmx`/`sfzx` plot, so the number always has a cell you can point at. Smoothing (nodal recovery + re-interpolation) still kills single-cell staircase spikes; the only material left OUT of the number is left out *visibly*, via the §20 mask (void, ersatz void, BC singularity zones — greyed in the plot). **Revised 2026-07-25**: the original criterion trimmed the worst **0.2 % of solid volume** first, on the critical-distance argument that notch-tip stress is mesh-dependent while a fixed volume fraction ≈ a fixed distance from the tip. Correct in theory, unusable in practice — the margin it bought depended on the SHAPE of the hot spot (measured: **+2 % on a beam** whose weakest material is a long uniform fiber, **+23 % on a hook** whose weakest material is one fillet) and on PART SIZE (0.2 % of a 400 g bracket is a far bigger blob than of a 12 g hook). Unpredictable margin + a panel reading 2.02 over a plot marked 1.64 = users correctly reading it as a bug. **Accepted consequence:** SF_crit now falls as the mesh is refined near a riser, and never converges at a perfectly sharp re-entrant corner. Handled by SAYING SO, not by hiding it: `riser_ratio` (mean SF in a ±2-cell box ÷ the minimum) is reported with the number, and above ~1.6 the panel and the dock warn that a finer mesh will report less. |
| 5 | Load steps | **SF enforced on the envelope over included steps** — every included step must meet the target (matches the §13 dec. 9 envelope pseudo-step). Per-step weight sliders keep their existing meaning (inner stiffness layout only); safety is worst-case, never weighted. |
| 6 | Infeasibility (the 100%-fill answer) | **Pre-flight solve with all designable cells at cap, before any optimization.** If SF_crit(cap) < target: skip the loop, deliver the all-at-cap design, banner "Target SF N not reachable — best achievable is X", plus a diagnosis of the binding region — skin-limited ("infill can't fix this: reorient / thicker walls / stronger material") vs interior-at-cap ("raise the cap") — with a one-click view of the binding cells. When feasible, the same solve is the secant's upper bracket, so it is never wasted. |
| 7 | Mode scope | **All three modes (graded/binary/solid) at launch.** Graded and binary need nothing special (SF is evaluated on the binned design either way). Solid mode masks ersatz-void cells (density < ~2× the 1e-3 void) out of the percentile so meaningless void stress cannot pollute the criterion. |
| 8 | Honesty framing | Same advisory stance as §3's SF display: strengths come from preset/measured values and Gibson-Ashby scaling — the goal is a design aid, not a certified safety factor. Copy must say so where the target is entered. |

**Build order** (each milestone shippable, gated by regbench `--check` + the wasm smoke
test; budget/match paths must stay **byte-identical**): **(1) criterion + pre-flight** —
SF_crit reduction (minimum of the smoothed recovered field, per-step +
envelope, solid-mode void mask), all-at-cap pre-flight solve + binding-region
classification; regbench case: SF_crit on the §14 cantilever, drift-guarded. **(2) M1 outer
loop** — goal plumbing (store goal kind, SF measure toggle, target input), secant-on-budget
against SF_crit, infeasible-path UX (banner + binding-cell view + delivered cap design).
**(3) M2 local redistribution** — only if a benchmark part shows M1 leaving clear material
on the table where layer-adhesion hotspots miss compliance hotspots.

**Status (2026-07-24): milestones 1 + 2 SHIPPED; M2 redistribution deferred as planned.**
Implementation notes for the record:
- Criterion lives in `filasim-core/src/strength.rs` (`sf_cells` → `smooth_masked` →
  `sf_min`; it was `sf_percentile` with a 0.2 %-volume trim until 2026-07-25, see
  dec. 4). Per-cell SF is the DISPLAY math
  (allowable and stress both scale by the cell's eps, so the factor cancels), and the
  SMOOTHED field is the SF field itself (nodal recovery + cell re-average) — the display's
  smooth-stress toggle recovers `sf` to nodes too, so dec. 2's "the number matches the plot"
  holds under smoothing as well. Masked-out ersatz-void cells neither contribute nor receive.
- The pipeline arm (`pipeline.rs`: `StrengthGoal` in `PipelineCfg`, `Preflight`/`SfEval`
  phases) reuses the match secant with two §17 twists: the accept band sits ABOVE target
  only (`STRENGTH_BAND` 5%), and the delivery is the lightest FEASIBLE snapshot seen — the
  all-at-cap pre-flight seeds that snapshot, so a below-target design can never ship. One
  extra guard vs match: when the secant asks for a budget at/below an UNTESTED floor it
  tries the floor itself (the floor is not a formal bracket here, it may be feasible).
- Envelope = per-step SF_crit, min over included steps (extra steps re-solve cold per pass
  via `simp::step_displacement`, with their own self-weight when §16 accel is active).
- Infeasible UX: `warnbanner` in the Results inspector + skin-share diagnosis
  (`bindingSkinShare` > 0.5 ⇒ skin-limited copy) + "show the critical region" button = the
  SF field with the legend banded in 2 at the target (red = below target).
- regbench anchors: `strength_sfcrit_solid` / `strength_rawmin_solid` /
  `strength_sfcrit_infill` (the infill one must equal eps × solid — the Gibson–Ashby
  allowable wiring); smoke: infeasible path (all-at-cap, 0 iterations) + feasible path.
  Budget/match stayed byte-identical (regbench +0.000% across the board).

**Deferred.** Per-step SF targets (survival vs service margins — additive later if asked).
M2 until M1 proves wasteful. Exposing the trim fraction. Textbook adjoint/p-norm machinery.

## 18. STEP import via meshStep (plan 2026-07-24)

**Problem.** STEP import has been DEACTIVATED since 2026-06 (§9): truck parses B-rep
exactly but tessellates it badly (developable-face slivers, twisted trimmed periodic
faces). Meanwhile meshStep (own tool, `Desktop/Coding/meshStep`, published as
`meshstep` on npm) became a production-quality pure-TS STEP→mesh importer: watertight
per body by construction, seam-unwrapped periodic faces (exactly truck's failure mode),
97.2% watertight on 10k wild ABC files, zero runtime deps, AGPL-3.0-only, same owner.
It also preserves B-rep provenance far beyond what truck's path carried: per-triangle
CAD face + solid + instance ids, per-face analytic surface info (type/axis/radius/
area/normal), STYLED_ITEM colors, assembly structure with part names, and opt-in
analytic measure geometry (B-rep edges incl. adjacency).

**Existing machinery (found 2026-07-24).** filasim already has a latent STEP pipeline,
gated only by the `step` cargo feature + the `.stl,.3mf` accept list: `import_any`
dispatches on `ISO-10303-21` (filasim-wasm lib.rs:213-228), `Model` carries
`cad_face_of_orig`, `cad_segmentation` seeds one patch per CAD face, `use_cad_faces` /
`has_cad_faces` exist, and the web side models `LoadedModel.hasCadFaces` +
`segSource: "angle" | "cad"`. Everything downstream of "(mesh, face-of-tri) exists"
already works — the only broken piece is tessellation, which is exactly what meshStep
replaces.

| # | Topic | Decision |
|---|-------|----------|
| 1 | Tessellator | **meshStep in JS replaces the truck path entirely.** truck's `step` feature stays off and is DELETED once M1 is proven (with its debug exports + `stepnode_test.mjs`). No Rust-side STEP parsing remains. |
| 2 | Where it runs | **Dedicated import worker** (`import.worker.ts`), not the engine worker. `importStep` is synchronous/CPU-bound (worker is meshStep's documented pattern): `onProgress` → progress UI, `signal: AbortSignal` → cancel at work-unit boundary, `worker.terminate()` → hard-stop for pathological faces. Buffers transfer zero-copy to the engine worker. |
| 3 | wasm boundary | **New entry `Model::new_from_mesh(positions: f32, indices: u32, face_of_tri: u32, solid_of_tri: u32)`** landing exactly where `import_any` returns today, so refinement → segmentation → voxelize → attach → solve are untouched. Float64→Float32 downcast in JS before transfer. STL/3MF paths must stay **byte-identical** (regbench `--check` + wasm smoke). |
| 4 | Tessellation params | Defaults from meshStep's `estimateStepSize` + `autoTessellation(diag)` (≈0.01 mm deviation / 1 mm maxEdge at 100 mm parts), with `maxEdge` additionally clamped relative to expected voxel pitch h (attach radius is 0.9·h; selection + result display live on the triangles). Keep `capped_edges` as a safety cap in M1, measure, then drop for the meshStep path. `remesh` stays off (meshStep docs: it degrades the raw pipeline). |
| 5 | Identity contract (meshstep@0.1.1, README "Identity & versioning") | Mesh layout (vertex positions/counts/triangle order) is **NOT stable across meshStep releases** — bit-identical only within a version. But `faceOfTri`/`solidOfTri`/`MeasureEdge.edgeId` are the **STEP file's own entity record numbers** (#123 of ADVANCED_FACE / EDGE_CURVE) — stable across versions for byte-identical input by construction. Rules: (a) persist entity ids + `SolidInstance.instance`, never triangle/vertex indices; (b) record the runtime `VERSION` export (trust it over the lockfile — stays correct under npm link) with any cached mesh, invalidate on mismatch; (c) hash the STEP bytes — ids are stable per FILE, not per design; a CAD re-export renumbers ⇒ "re-bind selections"; (d) tolerate the meshed-face set growing between versions (coverage improves, ids never renumber). |
| 6 | Persistence | `.filasim` embeds the original `.step` bytes verbatim (existing §12 pattern) + manifest additions: meshStep `VERSION`, tessellation opts, STEP byte hash. **BC selections on STEP models are stored as CAD face-id sets when the selection is exactly a union of patches** (the common case under CAD segmentation); brush/sub-face selections fall back to triangle indices (valid because open re-tessellates with the pinned version + saved opts). Additive in PROJECT_SCHEMA=1. |
| 7 | Diagnostics | meshStep `diagnostics`/`stats` map onto the existing import `notice` mechanism (dropped/unsupported faces, heuristic repairs). **Open shells (`openSolids` / `openEdges`) are a hard warning**: the winding-number inside-test (voxel.rs) is unreliable on open geometry. `diagnostics.ok` = quiet import. |
| 8 | Dependency & license | **Exact pin `meshstep@0.1.1`** (no caret — see dec. 5's version sensitivity); `npm link` for dev. Both projects are AGPL-3.0-only with the same owner, so the copyleft is compatible; NOTE for the §2.14 license model: any filasim **commercial exception must bundle a meshstep exception** — decided here deliberately, not discovered later. Zero runtime deps (the one LGPL package in meshStep is a dev-only test harness, never shipped). |
| 9 | Metadata exploitation (M3+) | `FaceInfo.surface` gives exact cylinder/cone axis+radius ⇒ bearing BC skips the least-squares fit on STEP input, and the axis feeds the planned rotational loads (§16 dec. 9). `meanNormal` ⇒ exact place-on-face / pickdir. `area` ⇒ true pressure↔force readouts. `colors` ⇒ CAD-colored viewer (later: paint-faces-in-CAD as BC markup — separate decision). `structure` ⇒ named body picker for multi-body. `measure.edges` (opt-in) revives the deferred edge/vertex-BC idea with EXACT B-rep edges: all edges included, B-splines as kind "other" with exact polylines + adjacent faceIds; respect `MeasureGeometry.truncated` (>250k edge instances ⇒ freeform polylines stride-decimated — selection identity still valid, but never render/snap to the decimated polyline). |

**Build order** (each milestone shippable; gates: regbench `--check` byte-identical for
STL/3MF, wasm smoke test, plus frozen STEP fixture hashes once M1 lands):
**(1) Ship STEP import** — import worker with progress/cancel, `new_from_mesh`,
`.step/.stp` accept lists (App.tsx/StepPanel.tsx), CAD segmentation active by default,
size-adaptive tolerances, diagnostics→notices + open-shell hard warning; then delete
the truck path. **(2) Persistence** — manifest fields (dec. 6), face-id BC storage +
re-bind-on-hash-mismatch UX. **(3) Analytic BCs** — exact bearing axis/radius, exact
place/pickdir normals, area readouts, cylindrical-patch → bearing suggestion.
**(4) Presentation** — CAD colors, named body picker, `vertexNormals` shading.
**(5, unscheduled)** — edge BCs via `measure.edges`, color-as-markup convention,
planar-face seeding for §15's orientation Apply flow.

**Deferred.** Assembly handling beyond "analyze one body/occurrence" (instances are
baked; a picker is enough for now). Per-face tessellation density (meshStep has no
override — REQUEST it from the maintainer if a real part needs it rather than
designing around a guess). AP242 PMI (not in meshStep, none planned).

**Status (2026-07-24): M1 SHIPPED.** Implementation notes:
- `meshstep@0.1.1` exact-pinned in web/. `import.worker.ts` runs `importStep` with
  file-derived opts (`estimateStepSize` → `autoTessellation`, normalDeviation 15°) —
  deterministic per file so project reopen reproduces the mesh bit-identically (verified
  on 3 real models incl. GoProHandlePod). It densifies the sparse entity ids and returns
  the dense→entity tables (`faceEntityIds`/`solidEntityIds`) + diagnostics + VERSION in
  `StepMeshPayload` (`StepImporter.ts`); the dec. 4 pitch-coupled maxEdge clamp was NOT
  implemented — it would couple tessellation to session state and break reopen
  determinism, and the auto maxEdge (~diag/100) already tracks the default pitch.
- wasm: `Model::new` refactored into a shared `from_import` tail + new
  `Model::from_mesh(positions, indices, face_of_tri, solid_of_tri, name)` (DENSE ids);
  regbench +0.000% across the board (STL/3MF byte-identical).
- Wire: `loadMesh` op (original .step bytes ride along for save); `openProjectModel`
  returns `stepModel` bytes for STEP projects (header sniff) and the store re-tessellates
  → `loadMesh` → `openProjectRestore` unchanged. `model.step` entry in `.filasim`.
- UI: `.step/.stp` accepted everywhere (App/StepPanel/TopBar/drop), busy chip narrates
  parse/tessellate%/finalize, Stop terminates the import worker (`importingStep` state);
  cancelled imports are not errors. Diagnostics → notices (missing faces / open bodies
  hard warning / heuristic repairs), meshStep version + face count in the nerd log.
- Verified: regbench PASS, tsc + vite build clean (import worker = own 210 kB chunk),
  smoke test extended (`from_mesh` validation, CAD-patch segmentation/solve, `.step`
  project round-trip incl. design+result restore onto a `from_mesh` model), Node e2e
  seam test on cylinderWithHole/chamferFillet/GoProHandlePod (bit-identical re-imports).
- NOT yet done: truck-path deletion (waiting for real-world proving per dec. 1), M3+
  metadata features. Note: GoProHandlePod tessellates to ~665k triangles at auto opts —
  heavy but works; a coarser display budget knob may be worth it now that opts persist.

**Status (2026-07-24): M2 SHIPPED.** Persistence per dec. 5/6, all additive in
PROJECT_SCHEMA=1 (absent fields = M1/STL behavior):
- Manifest gains `step: { meshstepVersion, opts, sha256 }` (`StepManifestInfo` in
  `stepSelection.ts`); the import worker now hashes the original bytes (SHA-256) and
  accepts an opts OVERRIDE — reopen replays the SAVED opts, so a re-anchored
  `autoTessellation` in a future meshStep can't shift the mesh.
- Per-BC `faceIds` (STEP entity record numbers) written when the selection is exactly a
  union of CAD faces (`selectionFaceIds`); brush/partial selections stay tris-only. The
  whole-face test runs against the LOAD-TIME CAD segmentation (`stepInfo.cadPatchIds` +
  `faceEntityIds` kept in the store), so it's immune to the live segSource.
- Open: same version + same opts ⇒ tris used verbatim (bit-identical mesh). Version or
  hash mismatch ⇒ `trisForFaceIds` re-derives triangles from entity ids on the fresh
  tessellation (unknown ids skipped — dec. 5d coverage growth); tris-only selections
  empty out with a "re-paint N selections" notice; design/results restore is SKIPPED
  (they were computed on a mesh that no longer exists — honest path), noticed + logged.
  A re-save then writes the current version/opts/hash, healing the project.
- Verified: `npm run check:step` (new harness `web/scripts/check-step-selection.mjs` —
  whole-face detection, brush fallback, never-fabricate on stale indices, cross-version
  entity-id rebind incl. changed dense order + grown faces), tsc + vite build clean.
  No Rust/wasm changes (regbench/smoke unaffected).

**Status (2026-07-24): M3 SHIPPED** (analytic BCs from CAD metadata; JS-only again):
- Import worker now emits `faces: StepFaceInfo[]` (dense-indexed: surface type, analytic
  origin/axis/radius/semiAngle, area mm², mean normal — all IMPORT-frame), gated on every
  assembly instance being meshed in place (`frame === null`); placed assemblies get
  `faces: null` rather than ambiguous part-local geometry.
- `stepInfo` gains `faces` + `toWorld`, the cumulative rigid transform since import, kept
  in lockstep at every `engine.transform` site (loadFile auto-center, `transformModel`
  rotate/place incl. plate seating, project-open replay) via `composeTransform` — the
  same composition `Model::transform` accumulates. Analytic values compose through it at
  USE time, so orientation changes never stale them.
- **Exact bearing**: `updateBcTris` prefers `exactCylinderForSelection` over the
  least-squares fit — non-null iff the selection is exactly a union of cylindrical faces
  sharing one axis + radius (split-bore halves combine; parallel-offset axes, radius
  mismatch, cones, partial faces all fall back to the fit). `CylFit.exact` marks
  provenance; the bearing readout shows "· CAD-exact". Wasm `add_bearing` still fits
  internally — the exact path upgrades validation + display; solver unchanged.
- **Area readout**: pressure BCs show exact CAD face area + resultant p·A when the
  selection is a whole-face union (`selectionCadArea`).
- **Bearing suggestion**: a plain force whose selection is a cylindrical bore/boss gets a
  "consider a Bearing load" hint (`CylindricalBearingHint`).
- DELIBERATE deviation from dec. 9: place/pickdir exact-normal snapping NOT built — a
  planar face's tessellated normal already equals the analytic normal to float precision,
  so there is nothing to gain; snapping pickdir-on-cylinder to the AXIS would change
  semantics (radial → axial) and is deferred as a UX question. Cone support for bearing
  likewise deferred until a real part needs it.
- Verified: check:step extended (exact-cylinder accept/reject matrix, split bore, area
  sums, transform composition vs sequential application), tsc + vite build clean, e2e
  seam test recovers the real bore's r=5.000 exactly + CAD area on cylinderWithHole.step.
  `faces` is NOT persisted in the manifest — it's rebuilt from the re-import on open.

**Status (2026-07-24): truck path DELETED + M4 SHIPPED + viewport parity.**
- **Truck deletion** (dec. 1 gate passed — real-part proving): `step.rs`, the `step`
  cargo feature (both crates), all truck deps, the wasm debug exports
  (`step_import_stl/info`, `step_face_report/stl`), `stepbench`, `stepnode_test.mjs` and
  the deny.toml/build-wasm notes are gone. `import_any` handles 3MF/STL only; a STEP
  byte-stream reaching it errors clearly. Regbench +0.000%, full smoke suite green after
  the wasm rebuild.
- **M4 CAD colors**: worker resolves STYLED_ITEM colors to a palette + per-DENSE-face
  index (meshStep composes body→face already); `cadTriangleColors` bakes per-working-
  triangle LINEAR RGB (unstyled faces = the base grey) into `stepInfo.cadTriColors`;
  ColorManager takes them as the repaint/hover base under BC tints; "Colors" chip
  (shown only when the file has colors, default on).
- **Viewport (meshstep-viewer parity, works for STL and STEP alike)**:
  camera-following key light (offset up-right in view space per frame, static cool fill
  + hemi keep a world anchor); optional smooth shading; feature-edge overlay. "Edges"
  (default on) + "Smooth" (default off) chips beside Wireframe; edges show on the opaque
  setup surface, follow section clipping, and join the orientation-preview rotation.
  **Edge derivation (fixed same day — first cut hallucinated edges):** the working mesh
  is deliberately NON-CONFORMING (T-junction refinement), so any edge detection on it
  paints "open edge" noise across flat faces. STEP models therefore get their border
  segments computed in the IMPORT WORKER from meshStep's conforming welded mesh (exact
  CAD face borders, 0 false positives — verified 0 open edges on real models), kept in
  `stepInfo.featureEdges` (import frame) and re-pushed through `toWorld` on every pose
  change; STL/3MF derive edges on the ORIGINAL soup (`Model::original_positions`, a new
  wasm export — the as-imported conforming mesh, pose-followed), fetched by the store on
  load and after every transform: properly-shared (n=2) pairs with a dihedral angle
  above the `edgeAngle` setting (default 20°, chip-inline input, shown for STL only).
  First STL cut ran on the working mesh and MISSED creases on T-junction borders
  (subdivision differs across them → no exact partner) — same root cause as the STEP
  noise, fixed the same way: never detect edges on the refined mesh. **Smooth-shading creases match the edges** (same-day follow-up): STEP
  corners average only within their CAD face (tangent neighbors converge to identical
  border normals, so fillets shade seamlessly while true edges stay hard — the same
  behavior as meshStep's analytic vertexNormals); STL creases use the same `edgeAngle`.
- **M4 named-body picker: DEFERRED** — it is an analysis feature (engine-side body
  filtering to solve one body of a multi-body file), not presentation; revisit when a
  real multi-body workflow demands it. meshStep's `vertexNormals`/`structure` payloads
  stay unused for now (computed crease normals cover the shading need without the
  subdivision remapping).
- Verified: check:step extended with color-baking cases (sRGB→linear, grey fallback,
  null on colorless), tsc + vite build clean, regbench + smoke green post-deletion.

## 19. Part Topo — validation results on the optimized shape (2026-07-24)

Request (Stefan): after a Part Topo (solid topology) run, the validation solve's
fields (displacement / stress / SF) should display on the OPTIMIZED shape, not on
the original solid model. Previously the result views painted the field on the
original STL soup or the full-envelope voxel hull — smearing meaningless
near-void (SIMP-floor) stresses over carved-away material.

Decisions:
1. **Masked voxel hull, not the smooth isosurface.** The result surface for a
   Part Topo result is the analysis voxel hull restricted to the RETAINED cells —
   exact nodal displacements, honest per-cell fields. Sampling onto the smoothed
   marching-cubes body (interpolated through half-cut boundary cells) is a
   possible later polish, deliberately not built now.
2. **Mask = export membership.** `Model::solid_topo_keep()` reproduces
   `set_iso_threshold`'s cell set exactly: frozen load/support `anchor_cells` +
   `solid_keep_bins` connected-keep of design cells above the stored
   `opt.iso_threshold`. The displayed hull therefore matches the exported body
   cell for cell, and **follows the isosurface slider** (the store invalidates +
   refetches the hull on threshold changes while the body is the active result).
3. **Boundary values don't bleed.** With smoothed stress on, nodal recovery runs
   masked (`recover_nodal_where`, filasim-core) so retained-surface nodes never
   average in the carved cells' near-zero SIMP-floor stresses.
4. **Voxels-only surface.** The carved body has no STL skin, so activating a
   Part Topo `optimized` result forces `resultSurface: "voxel"` (post-optimize
   and on every result switch); the STL chip is disabled with an explanatory
   tooltip and `setResultSurface("stl")` is a no-op while the body is active.
   Baselines (uniform/solid/as-printed) and infill-mode results are untouched —
   they still render on the full part, either surface.
5. **Plumbing.** `voxel_results(solid_body)` / `voxel_result_field(kind,
   solid_body)` take the flag; the web derives it in ONE place
   (`resultIsSolidBody` in FieldServer: active result kind `optimized` +
   `optSummary.solid`) and threads it via the EngineSession mask provider and
   `FieldDisplayState.resultIsSolid`. Cache safety: every flag flip goes through
   a result switch or threshold change, both of which invalidate the voxel hull
   + field caches.

Follow-up (2026-07-24, Stefan): the DENSITY view now keeps the translucent
original-envelope ghost around the Part Topo cutaway body (it shows what was
carved away). Since d7399fd the hull was hidden in BOTH density and Regions
views to avoid moiré against the coincident retained faces; the density body's
`polygonOffset` already wins that depth test, so only the REGIONS view still
drops the hull. Verified visually in the live app (ghost stable across re-runs,
no moiré).

Known limitations (accepted for v1): the multi-step worst-case ENVELOPE still
reduces + renders on the STL surface (envelope reduction is forced to "stl");
the volumetric section-cap payload and interior-extreme markers are unmasked
(carved cells report ~0 stress / SF at cap, which never wins an extreme, so the
displayed ranges stay honest); the §15 orientation-sweep voxel layer view is
unmasked. Verified: regbench PASS (+0.000% everywhere), filasim-core tests,
tsc clean, smoke test extended (masked hull vs full, nodal max |u| matches the
verification solve, per-cell field alignment, hull follows `set_iso_threshold`).

## 20. Settings Optimizer — min-weight print settings for a target SF (interview 2026-07-25)

**Problem.** The graded/binary/solid optimizers answer "where should material go?",
but many users just print with uniform slicer settings and want the simpler
question answered: "what infill % and how many walls do I need so the part holds
with safety factor ≥ N — at the lowest weight?" That is a search over PRINT
SETTINGS (the §"As printed" model), not over a density field. Second driver:
fixed supports produce mesh-divergent corner stress that §17's smoothing only
partially suppresses — a settings search hammering on SF_crit needs
constrained-face singularities excluded properly and VISIBLY. (At the time §17
also trimmed the worst 0.2 % of volume, which suppressed some of it by luck;
that trim was retired 2026-07-25, making the explicit exclusion load-bearing.)

**Existing machinery (found 2026-07-25).** `engine.solvePrinted()` already solves
exactly one candidate: uniform `printInfill`% + perimeters × lineWidth walls +
topBottomLayers × layerHeight shells, returning mass (store.ts ~4564). The §17
criterion chain (`sf_cells → smooth_masked → sf_min`,
envelope-over-steps, SfMeasure toggle, infeasibility banner) is the evaluation
scalar. Composite skin (2026-06) represents sub-voxel wall bands on a fixed grid.
Store clamps: perimeters 1–8. `criterion_mask` currently lets clamp-face cells
compete in the percentile — no BC-specific exclusion anywhere.

| # | Topic | Decision |
|---|-------|----------|
| 1 | Placement | **Standalone panel** (Validate-Orientation-style) in **station 5 · Optimize**, not a fourth optimizer goal — the deliverable is SETTINGS + a sweep landscape, not a density field. It is an optimization ("what should I print?"), so it sits with the other optimizers, above the orientation sweep it sends the user to when layer adhesion binds. The winner is **retained as a selectable result** (kind `settings`) so the delivery can be plotted/sectioned like any other; **Apply** writes the settings into the print-settings fields and re-verifies. |
| 2 | Target | **Minimum safety factor** (app-wide SF convention, default 2.0) — NOT "MoS". One convention everywhere; the panel's number is the number the SF plot and §17 goal show. |
| 3 | Density axis | Search **10–70%**, deliver in **5% steps rounded UP** (conservative), SF re-verified at the snapped value. No >70% recommendations — above that the answer is "more walls" (Gibson–Ashby validity + skin-dominates regime). |
| 4 | Wall axis | Perimeters **2–8** (the store allows 1, the search does not — a single perimeter is not a print anyone ships, and the composite-skin model is least trustworthy when the wall band is thinner than a cell; the optimizer must not "save weight" by recommending it). lineWidth / layerHeight / pattern held at current settings (printer choices, not strength knobs). **topBottomLayers = ceil(perimeters·lineWidth / layerHeight)** — ceiling, so the adhesion-critical top/bottom shell is never thinner than the walls just justified. Apply overwrites the manual top/bottom value (that coupling IS the feature). |
| 5 | BC singularity exclusion (the singularity answer) | Exclude cells within a **physical, patch-scaled radius** of constrained nodes: `d = max(2 voxels, ~0.15 × patch characteristic diameter)`, constant in code beside `SF_TRIM_FRAC` (tunable, NOT in UI). Physical distance is mesh-stable (Saint-Venant: BC pollution decays over the patch scale; stress at fixed physical r converges under refinement) — a cell-count ring is not (it walks into the singularity as h shrinks, SF_crit recedes = the §17 dec. 4 disease). |
| 6 | Exclusion scope | **Fixed/displacement constraints AND §16 rigid mounts** (both artificial infinite-stiffness interfaces). **Force/load pads stay IN the criterion** — under-sized load introduction is a real failure mode the optimizer must not paper over; smoothing eats single-cell edge spikes there. (With the trim retired, a pad's own peak now reaches the number directly. Revisit if pads turn out to bind in practice; the honest fix would be excluding them VISIBLY like supports, not a statistical filter.) |
| 7 | §17 retrofit | Exclusion lives in **`criterion_mask` itself → shared by the §17 SF-target goal, this panel, and `binding_cells`** — one criterion, one number (§17 dec. 2 consistency, now internal too). Regbench strength anchors re-baselined DELIBERATELY (documented behavior change: SF-target designs near clamps come out slightly lighter). Excluded zone drawn greyed in the binding-cells view (never look like hiding stress); the raw SF display field stays untouched — the plot keeps showing the clamp hotspot, only the scalar ignores it. |
| 8 | Search | Opens with the **ceiling probe** (added 2026-07-25): the strongest print the band can make — most walls at the densest infill — is solved FIRST. If it misses the target, nothing lighter can hold it, so the search stops after **one solve** instead of walking every wall count to the same answer (`SearchOutcome.ceiling_stop`, narrated in the log and the infeasibility banner). It also puts the best-possible safety factor on screen within one solve, so the user can judge whether to keep waiting. Costs one extra solve when the target IS reachable (the top row is usually weight-pruned before it would be evaluated) — the deliberate price of the early exit. Then: per wall count, **bisect density on the 13-step grid** (≤4 solves each; SF monotone-increasing in both axes, physically expected — bisection is robust to small non-monotonic blips) with **weight pruning**: weight needs no solve (geometry × density), so wall counts whose minimum-density weight already exceeds the best feasible weight are skipped. Typically **15–30 as-printed solves** (× included load steps). Tie-break within ~1% weight → higher measured SF. |
| 9 | Sweep mesh | **One frozen grid for all candidates** (user's current resolution + snap state); each candidate's walls/shells enter via composite-skin fractions in `classify_cells` — apples-to-apples SF, neighbor warm starts. **Apply runs the standard As-Printed solve as final verification** under normal snap behavior; if snap shifts SF below target the panel says so rather than silently passing. |
| 10 | Landscape | Walls × density grid rendering **solved cells** (SF-colored, feasible/infeasible banding), unsolved dimmed, winner marked; per-wall-count "lightest feasible" cell outlined, with weight + SF in its tooltip. Drawn from the FIRST progress push — axes first, one cell per solve — so the run is legible while it happens, with the part **recoloring live** by each candidate's safety factor. **"Solve full map"** backfills the rest on demand. |
| 11 | Inherited from §17 | Load steps: SF on the **envelope**, every included step must meet target, weights never dilute safety (§17 dec. 5). SF measure: material / layer / both toggle, default both (dec. 2). Infeasibility: if 8 walls + 70% misses, deliver that best candidate + banner "best achievable is SF X" + binding-region diagnosis, escalation copy → reorient / stronger material / graded optimizer (dec. 6 pattern). Honesty copy at the target input (dec. 8). |

**Build order** (each milestone shippable; gated by regbench `--check` + wasm smoke
test; budget/match paths byte-identical, §17 strength anchors re-baselined once in M1):
**(M1) BC exclusion in `criterion_mask`** — constrained-node + rigid-mount seed set,
patch characteristic diameter, physical-radius dilation; greyed exclusion zone in the
binding view; regbench: new anchor for SF_crit-with-exclusion on a clamped cantilever
(drift-guarded), §17 anchors re-baselined with a NOTE in the baseline commit.
**(M2) sweep kernel + panel** — wasm sweep entry (frozen grid, per-candidate
classify + solvePrinted + SF_crit, warm starts), bisection/pruning driver, panel UI
(target input, run, winner card, Apply → store writeback + As-Printed verify).
**(M3) landscape + full-map backfill** — solved-cell grid heatmap, lightest-feasible
curve, "solve full map".

**Status (2026-07-25): M1 + M2 + M3 SHIPPED.** Implementation notes for the record:
- **Exclusion** lives in `filasim-core/src/strength.rs`: `bc_exclusion(grid, patches)`
  with `BC_EXCL_PATCH_FRAC = 0.15` / `BC_EXCL_MIN_CELLS = 2.0` beside `SF_TRIM_FRAC`.
  Radius per patch = `max(2h, 0.15·d_c)`, `d_c = 2√(A/π)` with `A = node_count·h²` —
  the node COUNT is mesh-dependent but the AREA is not, so the radius converges
  (O(1/n) from above). Distance is the exact Euclidean transform from the constraint
  NODES evaluated at CELL CENTERS (separable Felzenszwalb lower envelope with a
  half-cell output shift, O(cells) per patch), so no staircase bias is introduced.
  `criterion_mask` gained a `bc_excl` argument; **empty ⇒ the pre-§20 criterion**,
  which is why budget/match stayed byte-identical and the §17 regbench anchors did
  NOT need re-baselining (`bench_strength` builds its mask inline). New drift-guarded
  anchors instead: `strength_sfcrit_excl` / `strength_excl_cells` /
  `strength_excl_radius_mm`.
- **Scope (dec. 6), one deliberate extension:** Frictionless supports are excluded
  too. They are penalty-enforced kinematic constraints with the SAME `SPRING_FACTOR`
  as Displacement — a Displacement BC along a rotated axis — so excluding one and not
  the other would be inconsistent. The cylindrical support (2026-07-25) joins them for
  the same reason: its locks are the identical springs on the fitted cylinder's local
  axes, and an all-free one (which constrains nothing) excludes nothing. Elastic (Winkler) supports are NOT excluded (their
  whole point is a compliant mount that spreads the interface stress physically), and
  neither is any load pad.
- **Empirical note:** how much the exclusion moves SF_crit is strongly setup-dependent.
  A fully-supported flat end face is barely singular (the exclusion shifts SF_crit by
  well under 1 % on the §14 beam, in either direction); a small pad on a large body is
  where it earns its keep — and it became load-bearing once the trim was retired.
  This is expected: the radius scales with the PATCH, so a benign clamp gets a benign
  exclusion. The core tests assert what is universally true (mesh stability of the
  excluded volume, exact distances, mass untouched, scored set shrinks).
- **Sweep kernel**: `filasim-core/src/settings.rs` — `WallGeometry` (one
  `classify_cells` per wall count + its volume components, so every density on that
  row costs a multiplication, not a solve), `Sweep` (frozen grid, criterion mask built
  once, one multigrid cache reused across candidates on the primary step, extras via
  `step_displacement` with their own self-weight), and `search` (the dec. 8 ceiling
  probe first; then per wall count: probe the top density, then bisect; prune and BREAK
  once a row's 10 %-infill weight exceeds the best feasible + the 1 % tie band, since
  weight grows with wall count). Delivery is the lightest feasible candidate,
  tie-broken on measured SF; when nothing is feasible the strongest candidate ships
  with the honest ceiling.
- **Ceiling probe (dec. 8, added 2026-07-25 on use).** `search` opens by solving the
  top wall count at the top density and returns immediately with `ceiling_stop: true`
  when it misses the target. Considered and rejected: probing only AFTER the first row
  fails, which would save the extra solve in the feasible case — but the probe's
  second job is putting the best-achievable number on screen within one solve, and a
  user staring at a search that cannot succeed is the case worth optimizing. The core
  test pins the budget (one solve, one landscape cell, `pruned_walls` empty); the
  wasm smoke pins the plumbing on a restricted band.
- **wasm**: `Model::settings_sweep(opts, progress)` — `mode: "search" | "full"`, with
  `walls`/`densities` overrides so a ONE-candidate call re-verifies the applied
  settings on the (possibly re-snapped) grid. Optimize passes the union of every
  included step's exclusion into `PipelineCfg::bc_excl` and reports `bcExcludedCells`.
- **The criterion fields (dec. 7)**: `sfx` / `sfmx` / `sfzx` plot the CRITERION — the
  §17 chain itself: masked nodal smoothing with the BC singularity zone dropped (NaN →
  the renderer's neutral mask grey), independent of the display smoothing toggle. The
  plain `sf`/`sfm`/`sfz` stay raw and unmasked and keep showing the clamp hotspot.
  **This is what reconciles the number with the picture** (see below); the §17 "show the
  critical region" button and the §20 auto-view both switch to a `…x` kind, and the
  field chip always offers the criterion group.
- **"The reported SF is higher than the plotted one" (found in use, 2026-07-25).** Fixed
  in two rounds, and the second one is the interesting one.
  **Round 1** made the `…x` kinds plot exactly the field the number is reduced from
  (before, they were the plain field with grey bits) and reported the untrimmed minimum
  as a second number, "Lowest scored cell". That closed the *plot vs plot* gap but left
  the real one: on Stefan's hook the panel said **2.02** while the plot's marker said
  **1.64**, and "we trim the worst 0.2 % of volume" is not an answer a user can act on
  when they are about to print the thing.
  **Round 2 retired the trim** (§17 dec. 4). SF_crit is now `sf_min` — the minimum of
  the criterion field — so reported == plotted by construction and `rawMin` is a
  synonym kept only for API compatibility. Measured cost of the trim before removal:
  §14 beam `strength_sfcrit_solid` 4.5232 → 4.5159 (**−0.16 %**), smoke part 8.18 →
  7.92 (**−3 %**), the hook (**−19 %**) — the spread across those three IS the argument.
  The new mesh-dependence is surfaced, not hidden: `strength::riser_ratio` reports how
  fast the field climbs away from the binding cell, and above ~1.6 the panel and the
  dock both say a finer mesh will report less.
- **The dock had a FIFTH number** (same session): "Min safety factor" was the raw
  minimum of the display field on the surface soup — the readout a user checks after
  the optimizer promises SF ≥ 2, showing ~30 % less. `computeMinSf` now calls
  `criterion_sf` for both measures and reports the criterion, so the station that
  validates a goal uses the goal's own reduction. **Rule: one quantity, one reduction,
  everywhere it appears** — a "safety factor" that means something different in each
  panel is worse than no safety factor.
- **Panel**: `web/src/ui/SettingsOptimizer.tsx` in station 5 · Optimize — target +
  measure, winner card, honesty rows (solves, pruned wall counts, excluded cells), the
  walls × infill landscape with the lightest-feasible outline and the winner ring
  (weight and safety factor live in the cell tooltip — a weight column overflowed the
  panel and said less than the hover), "Solve full map" backfill (merged into the existing landscape,
  winner re-decided), and **Apply settings & verify**. `settingsSfTarget` persists
  additively in PROJECT_SCHEMA=1; the landscape itself is never saved and is dropped
  by every invalidation that stales results.
- **Live run (2026-07-25 revision)**: the sweep's first progress push carries the
  landscape AXES, so the grid draws before the first solve and fills in one cell per
  candidate; every later push carries that candidate's own per-soup-vertex SF field,
  and the part recolors with it (scale pinned to [0, 2×target] so candidates are
  comparable frame to frame). `Sweep::evaluate_keep` returns the primary displacement
  + eps for exactly this, which also lets the winner be promoted without holding every
  candidate's ndof vector. `enterSettingsPreview` also switches the field KIND to the
  criterion SF (and bands it at the target) before the first push — as §15 does with
  `sfz`. Found in use: it did not, so the legend kept the previous field's name and the
  live safety factors were labelled "Displacement |u|, mm". **A legend that names the
  wrong quantity is worse than no legend**; any preview that pushes values must claim
  them. Set directly, not through `setResultField` — that re-fetches from the live
  solution, which the sweep is busy replacing.
- **The winner is a RESULT**: after the search the engine re-solves the winner (one
  extra solve, cheaper than retaining 30 displacement fields) and leaves it as the live
  solution; the store stashes it under a new `settings` result kind and selects it, then
  switches to the criterion SF field banded at the target with the min/max markers on —
  so the panel's number and the red spot in the viewport are the same fact. That result
  stales only on loads/material (it carries its own walls/infill in its provenance) and
  survives an optimize run. The banded criterion plot is a VIEW of that delivery, not a
  new global default: `criterionViewPrev` snapshots the field/banding/legend/extremes it
  replaced and `selectResult` restores them the moment another result is picked.
- **Verification bug found in review**: Apply originally re-ran a one-candidate
  `settings_sweep` to re-measure SF_crit, which calls `setBcs` → `clear_bcs` → **drops
  the engine's solution**, leaving the As-Printed run the user was looking at with no
  stress/SF fields at all (displacement only, from the client-side buffer). Replaced by
  `Model::criterion_sf(measure)`: the §17 chain over the §20 mask on whatever result is
  LIVE — no solve, no assembly, nothing invalidated — which also returns the worst
  scored cell's world position for the pin. Smoke-tested as read-only and repeatable.
- Verified: `cargo test -p filasim-core` (73 lib + all integration), regbench `--check`
  PASS at +0.000 % on every pre-existing anchor, `tsc` clean, wasm smoke test extended
  (criterion fields grey only the support zone and match the base field elsewhere; the
  axes arrive before any solve; every candidate pushes a live SF field; the search stays
  a strict subset of the 7 × 13 map; shells ceil the walls; no lighter feasible candidate
  passed over; `criterion_sf` reproduces the winner's SF, reports where it binds, and is
  read-only).

**Deferred.** Per-step SF targets (as in §17). Exposing the exclusion radius in the UI. lineWidth/layerHeight as search axes. Non-uniform per-region settings
(that's what the graded optimizer is for). Warm-starting the sweep's extra load steps
(only the primary step reuses its multigrid hierarchy today).

## 21. Panel copy & fold conventions (2026-07-25)

**Problem.** Station 5 had grown into a wall of text: three optimizers stacked
open (infill, print settings, orientation), each control carrying a paragraph of
`.dim small` under it. ~2000 px of scrolling before the first click, and the
explanation crowded out the instrument. The other stations were drifting the
same way.

**The rule (applies to every step panel).**
- A control shows its **name, its live value, and at most ONE short line** — and
  that line only if it changes with the state (a computed wall thickness, a
  capped filter, a warning that actually fired). Static explanation is not panel
  furniture.
- Everything that **explains, qualifies, or caveats in the abstract** moves into
  a hover card: `<InfoTip help={…}/>` at the end of the group label, or
  `<HelpTip>` wrapped around the control it describes. Copy lives in
  `ui/helptext.ts` (per station), next to the existing `BC_HELP` in `bcmeta.ts`.
  Cards are for reading; panels are for operating.
- The ⓘ is a real button: hover or keyboard-focus shows the card after the usual
  delay, click toggles it (touch + deliberate taps), blur dismisses.
- **Sub-sections fold** (`ui/Section.tsx`). A folded section still reports itself
  through a live badge — `30 %`, `SF ≥ 2`, `best 1.84×`, the active constraints —
  so nothing is hidden, only collapsed. Station 5 opens on the infill optimizer;
  Constraints (self-supporting / symmetry / min member), Optimize print settings
  and Optimize orientation start folded. Fold state is remembered per title for
  the tab's lifetime, so stepping 5 → 4 → 5 does not re-fold what you were using.

**Result.** Station 5 is ~520 px with everything reachable in one screen (~870 px
with every section expanded), and the same scheme now runs across stations 1–6
plus the build-sim panel. No behaviour or engine change — copy, layout and two
small components only.

## 23. As-sliced verification — G-code density mapping (interview 2026-07-27)

*(Renumbered from a duplicate §22 on 2026-07-27 — every code reference to §22
means the transverse-isotropy section below.)*

**Problem.** The As-Printed model homogenizes: nominal walls (`classify_cells`
band) + uniform infill at the set density. Real slicers add material the model
never sees — extra wall-adjacent lines, infill anchors, small areas flooded to
100 %, gap fill, solid ribs where features are thin. All of these are DENSITY
effects, and our stiffness model is density-driven, so they are exactly the
error class we can eliminate by measuring instead of estimating. Original
proposal was "slice the STL in the background and map the G-code onto the
density grid"; the grilling kept the mapping and killed the background slicing.

**Prior art.** `docs/build-sim-design.md` §5 already names G-code parsing "the
common unlock for three future gains at once: bead anisotropy beyond walls,
as-printed density mapping onto the stress model, and the delamination thermal
proxy." This section builds the second of the three. It AMENDS the §3/§9
standing commitment ("pre-slice tool, no toolpaths"): toolpaths are read for
WHERE material is, never for which direction it is stiff in — in-plane
orthotropy stays out of scope.

| # | Topic | Decision |
|---|-------|----------|
| 1 | Scope | **Verification only, never an optimizer input** — the optimizer's premise is deciding density BEFORE slicing (chicken-and-egg). Lives in station 4 · Verify as an optional, higher-fidelity alternative to the As-Printed solve. **G-code is never required**: the standard predicted path keeps working with zero new obligations; dropping a file is an opt-in refinement. |
| 2 | No background slicing (firm) | The USER slices and drops the G-code back in. Three reasons, each sufficient: (i) ground truth requires their exact profile + slicer version — our reconstruction from tracked settings would silently differ (seams, anchors, arachne, wall ordering are settings we don't model); (ii) browser app — a slicing service or local companion is real infrastructure for a worse result; (iii) Orca/Bambu/Prusa are AGPL, Cura LGPL — license policy (§2.14) bans both in core; arms-length CLI would dodge the license but not (i) or (ii). |
| 3 | Audiences | **Both in v1.** (a) The InFEAll user re-verifying their own export ("does the actual slice still hit target?"). (b) The walk-in: own STL + own slice, wants a verdict — InFEAll as a checking tool. Same pipeline; (b) is (a) minus the optimize step. Print settings (pattern/density/walls/lineWidth/layerHeight) are read from the G-code's embedded config block: auto-adopted for (b), cross-checked for (a) with a mismatch warning (catches "you sliced an old export"). Uncalibrated pattern → warn, name the curve used. |
| 4 | Part isolation | Segment by per-object markers (`EXCLUDE_OBJECT` / `M624` / `; printing object`), drop skirt/brim/support/prime-tower/raft `; FEATURE:` roles. Multi-object plates: register every candidate object, keep the best coverage score (tie/ambiguity → user picks). Out-of-hull material (brim remnants, supports) is additionally masked off by the voxel hull itself. |
| 5 | Registration | Decomposed, cheap, and self-verifying. Z: lowest extrusion (after role filtering) → model min-z. XY + Z-rotation: 3-DOF 2D footprint registration (centroid + coarse rotation sweep + local refine). **Coverage score** = fraction of extruded volume landing inside the slightly-dilated model hull; correct registration scores ~99 %, wrong rotation or a re-oriented part scores catastrophically lower — so the failure mode is an explicit refusal, never a silently wrong map. Full 3D re-orientation (lay-flat in the slicer) is DETECTED and rejected: "re-orient in InFEAll (§15), re-export, slice without rotating" — orientation decisions belong in InFEAll by existing product design. No manual alignment UI in v1 (revisit only if real users hit the wall). Bonus: the G-code's build direction is ground truth for the layer-adhesion criterion. |
| 6 | Material law (the scale trap) | Voxels (0.45–0.9 mm) are SMALLER than an infill unit cell (~2+ mm line spacing at 20 %), so raw rasterized infill gives oscillating near-solid/empty cells — neither homogenized (GA is only valid above the unit-cell scale; Jensen bias: exponent > 1 makes oscillating ρ average out STIFFER than truth) nor resolved (0.45 mm beads need ~0.1 mm cells = 30–100 M, over the 4 M cap). Fix is **role-split mapping**: solid roles (walls, extra wall lines, anchors, internal-solid, gap fill, top/bottom, bridges) rasterize at full resolution into measured `f_solid` (linear, like composite skin today); the sparse-infill role rasterizes then SMOOTHS over ~one local line spacing into measured ρ, fed through the SAME calibrated per-pattern GA curve. `build_eps`' composite formula survives unchanged — the G-code path supplies measured `(f_solid, ρ)` instead of `classify_cells`' estimate and the nominal density. No new material model, no direction-dependent stiffness. Rejected: everything-as-linear-solid (resolution-dependent answer; and a swapped material law makes the predicted-vs-as-sliced delta unattributable — both runs MUST share `build_eps` + curves so the delta isolates material PLACEMENT). |
| 7 | Volume accounting | Per-segment extruded volume from **ΔE × filament cross-section**, not nominal width × height — exact under variable width (arachne), adaptive layer height, and flow tweaks. G2/G3 arcs flattened. Σ volume is the **exact printed mass** (per material density) — the card's headline number is a measurement, not an estimate. |
| 8 | Presentation | As-sliced solve joins the result roster as a new result source (works with load steps, envelope pseudo-step, shared legend + fit, banding) **plus a delta summary card**: mass (predicted vs exact), stiffness delta, min SF predicted → as-sliced (criterion reduction — §20 rule: one quantity, one reduction, everywhere). Walk-in (b) with no predicted run: card degrades to absolute numbers (mass, min SF). The card IS the feature's message; without it the user eyeballs two contour plots. |
| 9 | Persistence & staleness | **Session-only mapping.** Parsed segments held in memory: BC/load edit → as-sliced results stale, re-solve from retained mapping (no re-drop); resolution change → auto re-rasterize from segments; geometry/orientation change → mapping invalid, re-drop required. Project file stores only a breadcrumb (filename, settings summary, registration transform, card numbers), additive in PROJECT_SCHEMA=1; on reload the as-sliced results show stale with a "re-drop the G-code to refresh" prompt. Matches §11 philosophy: projects store intent, results are cheap to regenerate. Rejected: embedding the G-code (5–50 MB forever in every save) and persisting mapped arrays (resolution-bound, can't re-register). |

**Build order** (each milestone shippable; gated by regbench `--check` + wasm smoke
test; all existing paths byte-identical — this is a new input path, not a model change):
**(M1) parser + registration, headless** — G-code module in `filasim-core`: dialect
handling (Orca/Bambu/Prusa comments), object/role segmentation, ΔE volumes, arc
flattening, config-block reader; footprint registration + coverage score. Fixture
G-code files (sliced from our own test STLs) with tests asserting registration
transform, coverage, per-role volume totals, and refusal on a lay-flatted fixture.
**(M2) mapping + solve** — rasterization into the grid (measured `f_solid`,
smoothed infill ρ), `build_eps` measured path, wasm entry (map + solve + delta
numbers), exact-mass accounting; regbench anchor on a fixture part, existing
anchors +0.000 %.
**(M3) UI** — drop zone in station 4 · Verify, settings adopt/mismatch flow, delta
card, result-kind + staleness wiring, breadcrumb persistence; wasm smoke test
covers drop → register → solve → card and the refusal path.

**Deferred.** Manual alignment fallback UI. Using the parsed G-code for the
build-sim delamination thermal proxy + layer-time model (the other two unlocks in
`build-sim-design.md` §5 — the parser is shared groundwork). Bead-direction
anisotropy (permanently out, §3). Any optimizer-loop use, incl. per-candidate
slicing in the §20 sweep. Embedding G-code in the project file.

## 22. Transverse-isotropic infill from measured calibration (gate 2026-07-26)

**Problem.** The infill law is one scalar: `E/E0 = coeff·ρ^exponent` (`eps.rs`),
so every cell is isotropic and only its *magnitude* varies. Real FDM infill is
not isotropic — it is stiffer in the layer plane than along the build axis, and
its shear moduli are not tied to `E/(2(1+ν))`. The external calibrator
(`FDMMaterialCaribration`, closed-source) measures the full 6×6 tensor by
periodic homogenization of the actual sliced toolpath. §22 is how that lands.

### 22.1 The gate (M0) and what it decided

The kernel wants ONE precomputed `ke_infill` scaled by a per-cell scalar. That
is only legal if the anisotropy **ratios** are near-constant across the shipped
density band, so the scalar carries all the ρ dependence. M0 measured it
(`docs/m0-ti-gate.md` in the calibrator repo, gate ±15 %):

| pattern | verdict | binding ratio |
|---|---|---|
| **cubic** | **GO**, 20–70 % | `Gz/Ep` ±9.4 % |
| grid | NO-GO | `Gxy/Ep` ±163 % |
| gyroid | NO-GO | `Gz/Ep` ±32 % |
| rectilinear | NO-GO | `Gz/Ep` ±171 % |

Two findings drive the design:

* **For grid and rectilinear, transverse isotropy is the wrong model *class*,
  not an imprecise fit.** They are tetragonal: `Gxy` is an independent constant,
  and TI's prediction `Gxy = Ep/(2(1+ν_p))` misses it by 28×–86×. No amount of
  refitting rescues a TI kernel there — it needs a 6th constant (dec. 3).
* **For cubic, TI is exact to measurement noise.** Two independent consistency
  checks on the band-mean tensor agree to **0.06 %**: Maxwell reciprocity
  (`ν_zp/Ez` vs `ν_pz/Ep`) and the TI identity (`Ep/(2(1+ν_p))` vs the
  *separately measured* `Gxy/Ep`). In-plane isotropy holds too — `Ex/Ey =
  1.0008 ± 0.2 %` — so there is no infill-angle input and no `C66` untying.

Every number is a 3-rung Richardson extrapolation `v(h) = v0 + A·h`. Single-grid
voxel-FE values are 30–60 % too stiff and biased *non-uniformly per constant*
(+8 % on `Ep` vs +96 % on `Gxy`), so a single-grid ratio is wrong by 10–40 % —
i.e. by more than the whole gate. **Never quote a single-rung calibration number.**

### 22.2 Decisions

1. **Ship cubic only, as the sparse-infill pattern.** `gyroid` and `grid` come
   out of `PatternKey` — they are not merely uncalibrated, they are mis-modelled
   by the kernel, and shipping a knob whose physics we know is wrong is worse
   than not shipping it. `rectilinear`/`concentric` stay, restricted to the
   **solid/skin regions** they already serve (`threemf.rs` `solid_pattern`),
   where the material is dense and the sparse-infill law never applies.
2. **Freeze the ratios at the BAND MEAN, not at a nominal density.** Freezing at
   50 %'s values costs +11.5 % worst-case; the mean costs ±9.4 %.
3. **Constants live in one table, not in the kernel.** `ti.rs` owns them so a
   second pattern (or a tetragonal one) is a data change plus a 6th field, not a
   solver rewrite.
4. **Two weights per cell, two reference elements.** See 22.4.
5. **Below 20 % the ratios are extrapolated, not measured** — held flat at the
   band mean. `DENSITY_MIN` stays 0.10. M0b established that cubic @ 10 % has a
   perfectly good unit cell (14.101 × 24.423 × 34.60 mm) that is ~54× the volume
   of the 30 % cell, needing ~440 M elements per rung against a 12 M cap. It is
   measurable in principle and unaffordable in practice — a narrower and much
   better-founded claim than "no period exists", which was the first (wrong)
   answer three times over.

### 22.3 Frozen constants — cubic, band mean over 20–70 %

Normalized to `Ep = 1`; the magnitude is carried by the existing scalar law.
All seven points measured under **flow calibration** (`exact-period-v4-flowcal`)
— see 22.5, the convention is load-bearing.

| constant | value | spread over band |
|---|---|---|
| `Ez/Ep` | 0.8029 | ±8.4 % (binding) |
| `Gz/Ep` | 0.4247 | ±6.4 % |
| `ν_p` | 0.2713 | ±6.4 % |
| `ν_pz` | 0.3651 | ±5.8 % |
| `Gxy/Ep` | *derived* = `1/(2(1+ν_p))` = 0.3933 | measured 0.3935, ±1.3 % |
| `ν_zp` | *derived* = `ν_pz·Ez/Ep` = 0.2931 | measured 0.2927, ±4.4 % |

Two constants are DERIVED, not stored, and their measured values are kept as
**test fixtures** instead. TI has five independent constants; storing a sixth
or seventh would let a data-entry slip produce a tensor that is not actually TI
while the kernel accepted it anyway. The fixtures turn that into a failing
test: derived-vs-measured agrees to **0.05 %** on `Gxy/Ep` and **0.15 %** on
`ν_zp`. Those two checks are independent of each other and of the mesh ladder,
which makes them a better quality gate than any single fit residual.

Both are inside the ±15 % gate, so the GO holds, but note the binding ratio
moved: it was `Gz/Ep` under the old mixed-convention data and is now `Ez/Ep`.
`Ez/Ep` climbs monotonically with density (0.762 → 0.871 over 30–70 %), which
is the physically expected direction — it must reach 1 at ρ = 1.

### 22.4 Kernel shape

The current per-cell rule is a Voigt (parallel) blend of solid skin and infill,
written as one scalar because both were isotropic:

```
eps[c] = occ · ( f + (1−f)·rel(ρ) ),    rel(ρ) = coeff·ρ^exponent
```

TI splits it into the *same two terms with different tensors*:

```
C_cell = occ · [ f · C_solid  +  (1−f)·rel(ρ) · Ĉ_TI ]
         └── eps_s = occ·f ──┘   └── eps_i = occ·(1−f)·rel(ρ) ──┘
```

so `Level` carries **two** weight fields and **two** reference element matrices
(`ke_solid`, `ke_infill`), and `apply_cell` accumulates `eps_s·KE_s + eps_i·KE_i`.
Note `rel(ρ)` is unchanged — only the tensor *shape* it multiplies is new.

Consequences:

* **`Ĉ_TI == C_solid` reproduces today's kernel exactly.** That identity is the
  regression test, and the single-material path must stay bit-identical
  (regbench +0.000 %).
* **Cost is bounded by cell partition, not by 2×.** Almost every cell is pure —
  skin (`eps_i = 0`) or pure infill (`eps_s = 0`) — and only the composite-skin
  band carries both. Cells are already grouped for the two-phase parallel
  scatter; a per-cell branch on a zero weight costs far less than the 576 FMAs
  it skips.
* **Multigrid cascades both fields** (`average_coarse_eps` runs twice), and a
  semicoarsened brick level re-integrates both KEs. `build_dinv` / `refresh_lmax`
  take the weighted sum of the two diagonals.
* **§15 orientation is no longer free.** `orient.rs` states the solve is
  isotropic, so the stress field in the part frame is orientation-independent and
  a sweep only re-evaluates the criterion. With TI that is false — rotating the
  part rotates the material axes, so each candidate needs a real re-solve. Until
  that is done the sweep must either keep the isotropic operator (and say so) or
  be restricted; it must not silently report TI-invalid results.

### 22.4b What is wired (2026-07-27)

TI is live on the **as-printed static solve only** — `solve_printed`, behind
`PrintedOpts::anisotropic` (Properties → "Anisotropic infill", on by default for
new projects, OFF when loading a pre-§22 project so old results do not silently
change). The optimizer, buildsim, modal and the §15 sweep still run isotropic.

Three things that were easy to get wrong and are pinned by tests:

1. **Stress had to follow stiffness.** The constitutive law appears twice
   (`stress::cell_field`, `strength::sf_cells`), and both build an isotropic
   λ/μ from `e0·eps`. A TI solve read back through that law reports wrong
   stress and wrong SF *while converging perfectly* — no residual check can
   catch it. Both now take an optional TI share and blend the same way the
   element kernel does (`ti::blended_stress`).
2. **The SF allowable uses the TOTAL material share**, not the solid share.
   `factor` alone is the skin under TI, so a pure-infill cell would get a zero
   allowable and read SF = 0 — sound material reported as failing.
3. **`solution_eps` stores the TOTAL (solid + infill) field**, not the split.
   Every readout predating §22 — the stashed-result roster, the orientation
   sweep, the SF floor — reads it and evaluates isotropically; handing them
   half a field would silently delete the infill from all of them. The
   TI-aware path subtracts `solution_ti` back out to recover the solid share.

**"Anisotropic" does not mean "softer" — the direction is load-path
dependent.** Only `Ez/Ep = 0.80` is a softening; `Gz/Ep = 0.4247` is **15 %
STIFFER** than the isotropic `E/(2(1+ν)) = 0.370` the old model assumed, and
`Gxy/Ep = 0.393` is 6 % stiffer. So:

| load path | governed by | effect |
|---|---|---|
| tension/compression along Z | `Ez` | **softer**, up to −20 % |
| bending about an in-plane axis | `Ep` (in-plane) | ~unchanged |
| transverse shear (short beams, webs) | `Gz` | **stiffer**, ~+15 % |

The smoke suite's cantilever is the counter-intuitive case: loaded −Z but bent
about y, so its stress is in-plane `σxx` and its deflection is shear-governed —
TI makes it 0.1 % **stiffer**, not softer. Anyone sanity-checking TI by
assuming "anisotropy must increase deflection" will conclude the feature is
broken when it is working.

Plumbing: `EpsField` (`eps.rs`) carries one field or two, with
`From<Vec<f32>>`, so all ~15 pre-existing call sites compile unchanged and take
the isotropic path; `SolveSettings::ti` carries the tensor as a material
property alongside `e0`/`nu`. Mismatched pairs panic rather than solving half a
model. `SolverCache::matches` refuses to reuse a hierarchy across the
isotropic/TI boundary. Regbench: PASS, quality metrics +0.000 %.

### 22.5 The `Ep(ρ)` magnitude law, and why it is only ±6.4 %

**Flow calibration is not optional.** The original 30–70 % measurements used a
union raster that loses bead-overlap volume where lines cross, under-reading the
material fraction by 10 % at 30 % density and 22 % at 70 %. Re-running all of
30–70 % under `exact-period-v4-flowcal` (5 configs, 4116 s total) closed it: the
measured `rho_rel` now matches the nominal infill the slicer was given to better
than **0.3 % at every density** (0.3005 / 0.3998 / 0.4991 / 0.5983 / 0.6999).
That agreement is the evidence that flowcal is the *correct* convention rather
than merely a different one.

It matters for the tensor too, not just the magnitude. The build-axis ratios
moved ~5 % (`Ez/Ep` +5.7 %, `ν_zp` +5.4 %) while the in-plane pair did not
(`Gxy/Ep` −0.01 %, `ν_p` +0.05 %). That is not a mesh artifact: at 60 % both
runs used the *identical* finest mesh (h = 0.0302) and `Ez/Ep` still differs by
7.4 %. Physically it is the crossings — flowcal restores the material at bead
intersections, which is exactly where through-layer connectivity lives.

**The surprise: cubic's `Ep(ρ)` is not a single power law.** Its log-log slope
climbs monotonically across the band:

| ρ | 20→25 | 25→30 | 30→40 | 40→50 | 50→60 | 60→70 |
|---|---|---|---|---|---|---|
| local exponent | 1.26 | 1.05 | 1.29 | 1.38 | 1.54 | 1.80 |

So the best single power law over 20–70 %, `Ep/E0 = 0.6933·ρ^1.3401`, carries
**±6.4 %** — and that residual is a limit of the MODEL, not the data (each
point's own extrapolation residual is 0.07–0.18 %). Restricted fits do much
better: 20–40 % gives ±1.7 %, 20–50 % gives ±2.4 %.

The band-wide fit ships anyway, because `DENSITY_MIN/MAX = 0.10/0.70` and the
optimizer roams the whole range — a fit that is excellent at 30 % and 8 % wrong
at 70 % would be worse in the tool's actual use than one that is evenly ±6.4 %.
Tightening this needs a second parameter in `EvalLaw`, which is a real change to
the density law and out of scope here.

**The old fit was a coincidence worth recording.** Under the uncalibrated
raster, 30–70 % fitted `0.4445·ρ^1.1098` at ±0.5 % — a beautifully clean power
law, and entirely an artifact. The material-fraction bias grew with density
(10 % → 22 %), and that systematic tilt flattened a curving log-log plot into a
straight line. The ρ → 1 anchor exposes it: reaching `Ep/E0 = 1` at ρ = 1
requires a local slope of 1.93 / 2.07 / 2.18 from the 50/60/70 % flowcal points
— a smooth continuation of the measured 1.05 → 1.80 climb — whereas the old
70 % value demanded a jump to 3.37. **A clean fit is not evidence of a clean
measurement**; check it against a physical anchor.

### 22.6 Not in scope

Per-pattern strength allowables (`strength.rs` still scales allowables by the
same `eps`, forcing strength exponent = stiffness exponent — a separate wrong
assumption, unaffected by this section). Tetragonal patterns (grid/rectilinear,
needs the 6th constant). Bead-direction anisotropy (permanently out, §3).
Infill-angle input (cubic is in-plane isotropic, so there is nothing to steer).

## 24. Infill Property Manager — sets, library, import/export (interview 2026-07-27)

**Problem.** The infill property data is split across three homes with three
visibility levels: `{c, n}` editable in ⚙ Settings (localStorage), the five TI
ratios frozen and invisible in `ti.rs` (the web app sends only a boolean —
`opts.anisotropic.then_some(ti::CUBIC)`), and the measured calibration data in
the closed-source calibrator repo, absent from the product entirely. There is
no way to see what a pattern's stiffness actually looks like, compare two
calibrations, bring in third-party data, or back up your own edits.

**Solution shape.** An **infill property set** becomes the unit of data: one
named, versioned bundle of everything the solver needs to model one sparse
infill pattern. A per-browser **library** of sets replaces the bare `curves`
table; a full-screen **Property Manager** (entered from ⚙ Settings → Infill)
lists, visualizes, duplicates, edits, imports and exports them; the ACTIVE
set's constants travel through the wasm API and drive the solve.

### 24.1 Decisions

| # | Topic | Decision |
|---|-------|----------|
| 1 | Data unit | **Fits only.** A set = identity + `{c, n}` magnitude law + the five TI ratios + metadata. Measured per-density points stay OUT of the product (proprietary calibration data, license policy §2.14). Graphs draw smooth curves; fit-only is what makes third-party import a 7-number affair rather than a data-format negotiation. |
| 2 | Model classes | **Multi-model-ready, cubic first.** Sets carry `modelClass` — `"transverse_isotropic"` now; tetragonal (6th constant, grid/rectilinear) is a future additive field, not a format break. The §22 M0 gate still governs what may ship as a solvable class: sets whose declared class the kernel cannot model are viewable in graphs but never selectable for solving. Future sets may be free or purchasable data packs. |
| 3 | Solver wiring | **Sets drive the solve.** The active set's ratios cross the wasm boundary (`PrintedOpts.tiRatios`, additive, `None` → frozen `ti::CUBIC` so pre-§24 callers are bit-identical). `ti::CUBIC` becomes the built-in set's pinned values, guarded by the existing anti-tamper tests plus a smoke-test identity: solving with the built-in set's explicit ratios must match solving with none sent. `solution_ti` stores the ratios that actually ran. Changing the active set marks results stale like any physics edit. |
| 4 | Project persistence | Set files carry `embedInProject`. Free/built-in sets (true): the project embeds the full set — the existing "projects embed the VALUES they used" rule. Paid sets (false): the project embeds only `{id, version, name}`. Additive in PROJECT_SCHEMA=1; the legacy `curves`+`pattern` fields keep being written (values of the active set) so pre-§24 builds open new projects with the right magnitude law. |
| 5 | Missing referenced set | **View yes, solve locked.** Stored results display, geometry/BCs editable; Solve/Optimize preflight-blocked: "Property set 'X' is not in this library — import it, or switch to a local set (results will change)." Switching is an explicit act, marked stale. Auto-fallback to cubic is banned — same silent-physics rule as §22.4b/§15. |
| 6 | Edit model | **Duplicate-to-edit.** Built-in and imported sets are read-only. "Duplicate" creates a user-owned copy (name suffixed), fully editable (c, n, all ratios), marked user-modified. The inline c/n fields and "Reset curves" button in Settings are REPLACED by an active-set picker + "Manage…" entry. A user set embedded in a project embeds exactly what ran. |
| 7 | Validity band | `calibratedBand: [lo, hi]` (fractions). Graphs draw solid inside, dashed outside. If the printable band (Density Levels floor/cap) exceeds the set's band: yellow preflight note "results outside ρ∈[lo,hi] are extrapolated". Never clamps — same posture as cubic's own extrapolate-below-20 % policy (§22 dec. 5), now visible. |
| 8 | Graphs (all four) | (a) **Stiffness-vs-density curves** — direction selector (Ep, Ez, Gz, Gxy), multi-set overlay, log-log toggle. Covers "Ep vs Ep" (two sets, one direction) and "Ep vs Ez" (one set, two directions). (b) **Directional stiffness polar section** E(θ), layer plane → build axis, at a chosen ρ (TI is in-plane isotropic, one section suffices). (c) **Anisotropy ratio bars** across sets. (d) **Reference-density readout table** (E(20 %)/E(50 %) per direction per set). Y-axis relative E/E₀ by default, absolute-GPa toggle via a chosen material's E₀. |
| 9 | Interchange format | **`.filaprops` — branded, readable JSON bundle.** `{formatVersion, sets: [...]}`; export one/selected/all, import merges. Per set: `id` (uuid) + `version`, `name`, `pattern`, `modelClass`, `ratios {ezEp, gzEp, nuP, nuPz}` (5 independent constants, `Gxy`/`ν_zp` DERIVED — same anti-inconsistency rule as `TiRatios`), `curve {coeff, exponent}`, `calibratedBand`, `embedInProject`, `provenance {author, calibratedOn, date, license}`. Collisions: same id → offer replace (version-aware); same name, different id → import under suffixed name. **No DRM, no signing** — meaningless client-side in an AGPL app; `embedInProject:false` is the entire paid-pack mechanism. |
| 10 | Validation | The manager clamps inputs to physical bounds; the wasm layer independently rejects non-SPD tensors (`TiRatios::is_physical`, closed-form leading-minor check) with an error instead of handing CG an indefinite K. Imports failing schema or physicality are rejected with a reason, never silently repaired. |

Also resolved: the active set cannot be deleted (switch first); the
`anisotropicInfill` toggle survives and stays orthogonal (off = isotropic
curve-only path, whatever the active set); strength-law fields are NOT in the
format v1 (§22.6's strength-exponent issue is separate; additive fields cover
it later); the manager is a full-screen surface entered from Settings.

### 24.2 Migration

Legacy `sig.settings.v1` `curves.cubic`: equal to `DEFAULT_CURVES.cubic` →
library = built-in cubic, active. Different (user-calibrated) → synthesize a
user set "Cubic (customized)" carrying the old c/n + built-in ratios, active,
so nobody's calibration silently reverts. Pre-§24 projects load as today
(curves adopted); their synthesized session set uses built-in ratios, which is
exactly what those projects ran with.

### 24.3 Build order

Each milestone shippable; gated by `cargo test`, regbench `--check`, wasm smoke
test; single-set-cubic paths byte-identical.

- **(M1) Library + manager + honest wiring** — schema/types + built-in cubic
  set; library store (new localStorage key) + migration; `.filaprops`
  import/export with validation; manager surface (list, metadata, duplicate,
  rename, delete, edit user sets); Settings picker replacing inline c/n;
  `PrintedOpts.tiRatios` plumbing so the active set's ratios genuinely run
  (no knob lands before its wire). Smoke: built-in-explicit ≡ none-sent.
  **SHIPPED 2026-07-27.** The smoke identity check immediately caught a real
  bug: `SolverCache::matches` compared "is TI" but not the ratio VALUES, so
  switching between two TI sets reused the hierarchy integrated from the old
  tensor — the new set never reached the operator. Fixed by storing the
  build-time ratios in the cache and comparing by value.
- **(M2) Graphs** — the four §24.1 dec. 8 visualizations inside the manager.
  **SHIPPED 2026-07-27** (`PropertyCharts.tsx`, plain SVG, no dependency;
  categorical palette validated for CVD on the Werkbank surface).
- **(M3) Project semantics** — embed/reference per `embedInProject`,
  missing-set preflight lock, "add embedded set to library" affordance,
  band-exceeded preflight note (dec. 7).

**Deferred.** Tetragonal model class (needs the §22 6th-constant kernel).
Strength-law fields in the format. Any signed/verified catalog machinery.
Purchasable-pack storefront anything — the format flag is the only hook.

## 25. Sample model on startup & pre-tessellated STEP cache (2026-07-28)

An empty viewport asks a first-time visitor to already own a CAD file; the
demo should instead be one click deep. On boot, filaSim now loads the CNC
Kitchen Hook (`CNCKTestHook.step`, repo root = source of truth) with a
working load case applied, staying on station 1 · Model — the normal
first-run flow (orient → loads → analyze), just with the rig pre-filled.

**Decisions.**

1. **Assets, not code.** `web/public/sample/` ships the original STEP bytes
   verbatim (the engine embed for project save needs them) plus a
   pre-tessellated `.mesh` container, both generated by `npm run sample:mesh`
   (`web/scripts/build-sample-mesh.mjs`) and committed. The script runs the
   EXACT app conversion under Node type stripping — the conversion moved
   from the import worker into `engine/stepConvert.ts` (shared, environment-
   agnostic) so there is one code path, not a port that can drift.
2. **The worker validates the cache, never trusts it.** The import worker
   accepts an optional cache blob with the request; it recomputes the STEP
   bytes' sha-256 and compares hash + meshStep `VERSION` + tessellation opts
   against the container (`engine/stepMeshCache.ts`: JSON header + typed-
   array blobs). Match ⇒ tessellation skipped (sample visible ~1 s after
   load, e2e-measured); any mismatch or decode error ⇒ silent fallback to a
   live import. A stale cache can cost time, never correctness. The payload
   carries a session-only `fromCache` flag, logged in the nerd log
   ("pre-tessellated cache") — also the e2e assertion hook.
3. **Canned loads bind by CAD-face entity id** (`sampleModel.ts`), the §18
   identity that is stable for these exact bytes: elastic support (100 N/mm³,
   a strap, not a bolted joint) on face 1787 — the big slot's far inner
   wall — and 250 N along −Y (straight away from the slot) on face 1826,
   the slim flat at the bottom of the small hook's eye (between the big eye
   cylinder and the bspline sector) — the purpose-built bearing surface the
   pull presses square onto. In-plane pull = the real hook-test load. If an
   id fails to resolve (inconsistent asset pair), the model ships bare
   rather than half-rigged.
4. **Race-safe and skippable.** One-shot latch + re-checks after each await:
   a user drop always wins; fetch failure (missing assets, offline dev)
   keeps the classic empty drop zone. Opt-out checkbox in the nerd log next
   to the disclaimer skip (`filasim-skip-sample` in localStorage).
5. **Not a `.filasim`.** The sample is a fresh import + two BCs, so users see
   the normal first-run flow (orient → loads → analyze), not a restored
   project with results baked in.

Verification: `web/bench/shot-sample.mjs` — serves `dist/`, asserts the
auto-load, the cache-hit log line, both BC bindings, and a green solve.

## 26. Maximize fundamental frequency — the f₁ goal (built 2026-07-29)

**Goal.** A fourth optimization goal beside *budget* / *match* / *strength*:
**maximize the part's lowest natural frequency f₁ at the user's material
budget**. For anything driven by vibration — drone arms under prop-wash, machine
mounts, tool holders — the design question is "keep the first resonance above the
excitation", and neither stiffness nor strength answers it. Listed as a wanted
simulation type in §10 since 2026-06; the eigensolver §10 called for already
shipped as `modal.rs`, so this is the optimizer half.

Requested as "minimize", corrected to **maximize** during scoping. The two are a
sign flip in the code but have opposite difficulty profiles, and the shipped
direction is the harder one on mode switching (dec. 2) and the easier one on
localized modes (dec. 5).

### Decisions

1. **The budget is NOT walked.** Match and strength both own the budget and walk
   it with a secant. Frequency spends the budget the user asked for and changes
   the *objective* instead — so `max_passes = 1`, no secant, no pre-flight. This
   makes it the cheapest goal to orchestrate, and the mass-constraint machinery
   (the `simp.rs` OC volume bisection) is reused untouched. `PipelineCfg::freq`
   is asserted mutually exclusive with `goal_match` and `strength`.

2. **KS-aggregated eigenvalue, not λ₁ (`freq.rs`).** Maximizing λ₁ is a max-min:
   push the lowest eigenvalue up and it collides with the second, where λ₁ is
   non-differentiable and a plain gradient step ping-pongs forever. Real parts
   live there — `cantilever_matches_euler_bernoulli` asserts modes 1 and 2 of a
   square-section beam agree within 10 %. So the objective is a
   **Kreisselmeier–Steinhauser softmin** over the lowest `KS_MODES = 4`
   eigenvalues at `KS_KAPPA = 30`: a smooth lower bound on λ₁ whose gradient is a
   convex blend of the per-mode sensitivities. At a crossing both modes carry
   weight and the update raises the *pair*; as the spectrum separates the weights
   collapse onto mode 1 and the objective becomes λ₁ again.

   **The normalizer must be frozen.** `ks_aggregate` takes an explicit
   `lambda_ref` the caller holds constant while differentiating; that is what
   makes `dλ_KS/dλⱼ = weights[j]` exact. Normalizing by the live λ₁ is the
   obvious-looking simplification and is wrong — λ₁ then enters through the shift
   and the scale factor too, adding unaccounted `dλ₁/dx` terms. It put the
   gradient **31 % off at κ = 2**, and the error nearly vanishes at large κ, so it
   would have shipped looking fine while quietly degrading the search direction on
   exactly the clustered spectra the aggregation exists for. Caught by the FD
   test — that is why the test exists.

3. **Work in λ = ω², convert to Hz only at the reporting boundary.** λ is the
   quantity linear in `K` (the Rayleigh quotient is `λ = φᵀKφ / φᵀMφ`), so the
   sensitivity is clean there; `f = √λ/2π` is monotone, so maximizing λ maximizes
   f.

4. **The OC update needs no MMA.** `∂λ/∂x = φᵀK'φ − λ·φᵀM'φ` is
   **sign-indefinite** (stiffness raises f₁, the mass it costs lowers it), where
   the compliance sensitivity never is. The existing OC step's `.max(0.0)` clamp
   turns out to be exactly the right rule rather than the failure it looks like:
   a cell whose mass costs more than its stiffness buys clamps to `be = 0` ⇒
   `x_new = max(x − move_limit, floor)`, i.e. shed material as fast as the move
   limit allows. The bisection still reaches the target mean as long as some cell
   has a positive sensitivity. Measured: converged in 7 iterations, **+12.3 % f₁
   over uniform at equal mass** on the golden cantilever. MMA was budgeted as the
   likely fallback and was not needed.

5. **Guarded mass interpolation for solid mode (`freq::mass_interp`).**
   Stiffness ~ρ^p (p = 3 in Part Topo) against mass ~ρ¹ makes `K/M ~ ρ^(p−1)`
   collapse as a cell empties, so near-void regions grow **spurious localized
   low-frequency modes** and the optimizer chases a numerical artifact instead of
   the part. Below `MASS_RHO0 = 0.10`, mass is bent to `ρ₀·(ρ/ρ₀)^6`, making
   `K/M` *grow* as a cell empties. `MASS_RHO0` is the printable infill floor, so
   for every infill mode the interpolation is the **exact identity** and the
   mechanism is inert — asserted, not assumed. Applied only inside the optimizer
   loop; verification uses TRUE mass (the two coincide at any deliverable design,
   since binned infill sits at or above the floor and binned solid mode is
   {void, solid}).

6. **Force-free, first load case only.** The eigenproblem has no forces in it and
   takes one support set — the modal design note §3 rule, reused verbatim. Extra
   load cases contribute nothing, so `LoadSet` weighted-sum aggregation is
   bypassed entirely. This is a real and non-obvious limitation, so it is stated
   in the goal picker *before* the run and echoed in the log after
   (`f1IgnoredLoadCases`). Remote point masses DO matter and are lumped from the
   BCs exactly as `modal_analysis` does — a motor or battery mount drags the
   design the way it drags the real part.

7. **Report the BINNED frequency against an EQUAL-MASS uniform print.** The
   optimizer's continuous field is not printable, so `f1Hz` is the quantized
   delivered design (`pipeline::modal_f1` on `x_binned`). A raw Hz number is
   unjudgeable on its own, so `f1UniformHz` re-measures the same mass spent as
   plain uniform infill; the gain is quoted against that and may be negative.
   `f1BinningLoss` reports how much quantization gave back, and the log suggests
   more density levels when it exceeds 2 %.

8. **`OptimizeResult::se` carries the SIGNED `dλ_KS/dx`.** `bins.rs` consumes
   `se` as a non-negative importance weight (`.max(0.0)` in both `cluster_levels`
   and `assign_bins_mass`), so cells where extra mass LOWERS the frequency clamp
   to zero weight and are pinned to their round-down level — exactly right, since
   promoting them would hurt the objective. Storing `|dλ/dx|` there instead would
   rank the worst possible cells as the most important. Zero `bins.rs` changes.

### Performance — why this is affordable (M0)

The forecast risk was runtime: a cold modal analysis is ~600 V-cycles (modal
design note §12b), and 40 of those per optimization would be hours. The fix is
warm-starting the LOBPCG subspace across optimizer iterations
(`modal::analyze_warm` + the opaque `ModalBlock`), since consecutive designs
differ by one move-limited step. Measured on a 9216-cell beam at block width
p = 7 (`warm_start_beats_cold_on_a_moving_design`):

```
cold 112-133 V-cycles/analysis (16-19 iters)  ->  warm 42-56 (6-8 iters), 2.7x
per-iteration warm cost: 47 V-cycles
```

The **compliance optimizer spends 15–60 MGCG iterations** per outer iteration
(the `simp.rs` inner schedule), so the frequency objective costs about the same
per iteration as what already ships. Warm and cold agree on frequencies to 5
figures, which is also the guard against a warm block locking onto a stale
subspace after a mode crossing.

### Validation

| Test | What it pins |
|---|---|
| `freq::ks_sensitivity_matches_finite_difference` | `dλ_KS/dx` vs central FD of two full modal analyses, at κ = 2 (all four modes weighted) and κ = 30. Also asserts some cell has a NEGATIVE sensitivity — the direct guard on the mass term, which can be dropped entirely and still produce a plausible-looking optimization. Needs `ModalConfig::eig_tol` driven to 1e-13; the shipping 1e-4 stop is pure noise at FD scale. |
| `freq::optimizing_for_frequency_beats_uniform_at_equal_mass` | End-to-end: beats uniform at the optimizer's OWN achieved mean (not the requested budget, so neither design gets a mass advantage), and the tracked f₁ matches an independent cold re-analysis. |
| `freq::mass_interp_*` (3) | Identity across every infill band; `K/M` grows below the threshold; continuity at the join; the guarded branch's derivative vs FD. |
| `freq::ks_*` (4) | Weights sum to 1, collapse when separated, split 50/50 on a degenerate pair, survive a zero fundamental. |
| `smoke-wasm.mjs` frequency block | Full chain through wasm on a cantilever with **no force at all** — proving the arm is genuinely force-free. Measured +43.2 % f₁ over equal-mass uniform at a 30 % budget. |
| `regbench` `freq_*` | Guards the optimized f₁, the uniform baseline and the gain against future refactors. |

**The compliance path is unchanged** — regbench PASS, all quality metrics
+0.000 %.

*Caveat carried through to the UI: this is an undamped free-vibration estimate of
the analyzed geometry. It is a design aid; validate anything load-bearing against
a measurement or FEA.*

## 27. Local refinement — voxel submodeling at a picked point (interview 2026-08-02)

**Problem.** The cell size is set by the print (extrusion width, layer height),
not by stress accuracy. At 1–2 cells per feature radius the peak σ₁ reads
25–47 % low, so a 1 mm fillet is rendered as a stress *reducer* and the safety
factor is overstated by up to 1.9× — with nothing on screen saying so. Global
refinement is not available (the cell size is coupled to the print model, and
16 cells/radius on the reference bar would need ~35 M cells). Voxel submodeling
reaches the same resolution for a fraction of that and is measured working:
`submodel h=0.0625` from a `h=0.25` driver lands at −9.5 … +1.2 % vs Ansys for
1.05 M + 6.2 M cells. Evidence, measurements and the pitfalls list live in
[docs/feature-resolution-and-submodeling.md](docs/feature-resolution-and-submodeling.md);
this section records only what was decided for the product.

**Solution shape — the plan doc's option A, "the probe".** Right-click a point
on a result surface → **Refine here**. A box is re-voxelized around that point
at h/2, h/4 or h/8, driven by the global solution's displacements interpolated
onto its *artificial* cut faces only, solved, and read back through the same
path as the global. The answer appears as a floating card anchored to the point
plus the refined voxel hull drawn in place. It is a **transient reading**: one
at a time, session-only, and it changes nothing outside its own card.

### 27.1 Decisions

| # | Topic | Decision |
|---|-------|----------|
| 1 | Scope | **As-printed + Solid results only**, and only while a stress/SF field is displayed. Optimized/Uniform are excluded (density field is a solve output, and Part Topo masks the shape); modal and buildsim are excluded outright. The menu item is present-but-disabled elsewhere, with the reason. |
| 2 | Entry | **Right-click on the coloured surface → "Refine here"** (canvas `contextmenu` is already `preventDefault`ed, so the gesture is free). Deliberately NOT another modifier gesture — Ctrl-click / Shift-drag / Alt-drag are taken by the callout annotations. The name **"probe" is taken** by the hover value readout (`SceneManager.updateProbe`); this feature is **Local refinement** everywhere in the UI. **Amended 2026-08-03**: the right-click opens a one-item **context menu**, and taking it is what starts the refinement. The menu is not decoration — accepting it **drops the displacement exaggeration to 0** (snapshotted and restored on close, the same handshake `reactionPrevDeform` uses), and that must not happen on a stray right-click. It has to happen at all because the pick is re-projected onto the UNDEFORMED geometry — the analysis grid, the box and the sub grid all live there — so on an exaggerated part the box would be drawn detached from the surface that was clicked. |
| 3 | Box | Axis-aligned in grid space, centred **exactly on the clicked cell** — no snapping to a nearby peak, because a box that silently moves reports a location the user didn't choose. Half-width ±N global cells (default **N = 8**, the conservative end of the plan doc's ±1.5×/±3× rule for an unknown driver), adjusted by **slider and mouse wheel** over the box, redrawn live. Clipped to the grid extent. |
| 4 | Tier | Picker **h/2 · h/4 · h/8, default h/4**, with a live cell-count estimate on the card. Over the cap → the Run button is disabled and names the two fixes ("Est. 14.2 M cells — over the limit. Drop to h/4 or shrink the box."). **The cap is measured, not guessed**: take the per-cell footprint of the sub grid + its MG hierarchy during the build and set the limit from it. Never auto-drop a tier — two refinements on one part must be comparable. |
| 5 | Sub-cell material | **Two runs per refinement.** (a) *Inherit* — each sub-cell takes its parent global cell's material with the parent's occupancy stripped and its own applied: `eps_sub = material_factor(parent) · occ_sub`, per field under TI. Same physical model, finer mesh — the driver stays consistent at the cut faces, so this run is the defensible one. (b) *Re-derive* — recompute the skin band, `skin_frac`, design cells and TI weights on the sub grid from the live `PrintedOpts`, so a wall that was one smeared `skin_frac` cell becomes ~4 resolved cells of real solid. **On Solid results the two collapse to one** (no walls, no infill) and only one solve runs. **Amended 2026-08-03**: which of the box's six faces the re-derive classifier treats as an artificial cut is **decided per face**, not globally. A box is clipped to the analysis grid, and the grid's −z plane is where `voxelize` snaps the part's bottom face — so a box anywhere near the bottom of the part shares it. Treating that as a cut deleted the part's real **bottom shells**, the layers flush on the build plate, from the material the submodel solves with. The classifier also runs on the **unpadded** box grid: multigrid padding appends void cells on the high side, which read as the part ending there (fake shell across the +z cut, fake wall band at +x/+y). |
| 6 | Headline | **Re-derive is the headline** — the stress in the part as printed, read in genuinely solid material. One attribution line underneath splits the correction ("resolution +28 %, wall structure +11 %") from the inherit run. If the two runs disagree by more than ~2× the correction itself, the card says so: that pattern means the cut faces sit in re-derived material the driver never saw, i.e. the box is too small. |
| 7 | Peak provenance | The card states whether the peak cell is **skin/wall or infill**. A peak inside an infill region is a homogenized-continuum value at a scale far below the infill's own period — it is not the stress in any printed filament, and must not be quoted as one. |
| 8 | Driver | Interpolated global displacement on the **artificial cut faces only**: penalty springs `k = SPRING_FACTOR · e0 · h_sub` (300.0, mirroring `attach.rs`) plus equivalent forces `k·u_d`. Trilinear interpolation **skips inactive nodes and renormalises by accumulated weight** (copy the weighting from `SurfaceStress::sigma` in `tests/surfstress.rs`). A box-face node is *artificial* iff material continues outside the box there in the global grid; faces coinciding with the part's own free surface stay free. Constraining a real free surface silently changes the geometry — this is the pitfall that already bit twice. |
| 9 | BCs inside the box | **Re-applied natively, never replaced by displacement data.** Surface force/pressure/moment are scaled by the **in-box share of the attached area** (applying the full N to a partial surface would silently double the load); fixed/slider/spring/displacement supports are re-attached at the sub `h`; cylindrical supports re-attach with the stored fit axis; body loads (accel, self-weight) come from the sub grid's own `build_vfrac`. **Boxes touching a rigid mount or a remote-mass coupling surface are refused** with a message — both are genuinely global objects (`rigid.rs` condenses a 6-DOF master over the whole grid) and both are rare. |
| 10 | Load step | **The live step only.** With the envelope pseudo-step selected the menu item is disabled — "pick a load step to refine" — with a one-click switch to the step that is worst at that point. No cost multiplier, no silently-picked step 0. |
| 11 | Read-back | Identical to the shipping path: `cell_field_cut(Some(cut))` → `recover_surface_material` → `recover_nodal`. Both raw and recovered are ALWAYS computed (recovery is a post-process, so it is free) — the band is the gap between the two conventions and cannot be read off whichever one is on screen. The **headline follows whichever convention the global result is currently displaying**, which since 2026-08-03 is the RAW read-back by default (V&V case 7.14), so the delta is like-for-like. `surface_band` + `MeshQuality` are always shown, and when quality is not `resolved` the card leads with `bound`, not `peak` — F3 only ever biases downward, which is the unconservative direction. |
| 12 | Scoring | **Amended 2026-08-03**: the excluded cells are also **greyed in the picture** (NaN → mask row, the idiom §20 dec. 7 already uses). Colouring them put values on screen above anything the card is willing to report, so the image and the number described different cell sets — the invariant `max(drawn) ≤ reported` is now pinned by the smoke test. The reported peak may only come from the box's **interior core**: a 2-cell shell at every driven face is excluded (penalty-spring artifacts), and the §17/§20 BC-singularity exclusion (§20 dec. 5) applies to any re-applied support — a re-attached fixed support concentrates *harder* at h/4, so without this the refinement would reliably "find" its own singularity. Excluded count is reported, as the settings sweep already does. If the scored peak lands within ~3 cells of a driven face the card says "peak near a box face — enlarge or re-place". |
| 13 | Reported quantities | **σ₁, von Mises and SF**, each with its uncertainty band. **`\|u\|` is not a result** — the box's displacement field is imposed by the driver, so its peak is the global's, interpolated. It appears instead as a **driver-agreement check**: `max \|u_sub − u_global\|` over the driven nodes as a % of local `\|u\|`. Green means the interpolation and penalty stiffness landed; red means one of them is wrong. |
| 14 | Cut-face agreement | A second diagnostic compares the submodel's stress in a one-cell shell just inside each driven face against the interpolated global stress there. On failure the card **leads with the fix** — "Box too small — the driven faces disagree with the global by 18 %. Enlarge the box." — and the refined value is still shown, greyed and marked provisional. Same posture as the strength-goal infeasibility banner. This diagnostic is also the only guard on the plan doc's §8 untested case (a box cut through a region with its own gradients). |
| 15 | Presentation | Floating card carrying the numbers, the box slider, the tier picker and both diagnostics. The refinement is drawn **in place inside the box on the GLOBAL legend range** with the surrounding global surface ghosted and the box wireframe visible. One legend, one scale — two surfaces coloured on different ranges in one image is exactly how FEA screenshots get misread. **Amended 2026-08-03**, all three from use: (a) the card **docks at the left edge of the view and drags by its header**, it is not anchored to the point — a panel anchored to the box lands on top of the box, which is the thing being looked at; (b) the overlay is drawn on the **part surface clipped to the box** by default, with the voxel hull one click away — the hull shows the mesh, the part surface shows the part, and the user asked for the part; (c) the overlay **re-reads the legend range on every refresh and deflects with the deformed view** — coloured once at build time it froze on whatever range happened to be current, which is the exact failure dec. 15 exists to prevent, and posed at rest it floated outside the ghosted surface it belongs to. **Also**: the docked card is anchored by its BOTTOM edge so it grows upward as the result fills it in (a top anchor measured before the run overflowed the window afterwards); the **analysis-voxel surface ghosts on the same rule as the STL** (switching the viewport chip to Voxels otherwise put the whole part's hull, opaque, over the box); and **"fit to visible" fits the BOX** while a refinement is drawn — the part around it is ghosted and its range is far wider, which is what left the refinement a flat block of one colour. **One reading, one picture, one probe** (2026-08-03, from four numbers on screen disagreeing): the hover probe and every pin callout **read the refinement** when one is drawn (they were reading the ghosted global field underneath — point at a refined red cell, get the coarse number); the fit range is **widened to contain the reported peak**, because the card reports a CELL extreme over the scored set while the picture shows that field averaged to the nodes, which always shaves the peak and otherwise leaves the headline off the top of its own scale; and the estimate and bound are shown as **one interval** (`85.9 → 98.5 MPa`) with the card saying outright which end to quote, rather than as two rows that read as two competing answers. **Amended 2026-10-06** (Stefan, from use): a reading **pins the legend's critical end to the box's drawn extreme** (widened to the reported value as above): the top on σ₁ / von Mises, the bottom on SF. The other end stays as the user had it, so it is still one scale for both surfaces. The legend is handed back when the reading goes away, unless it was edited or fitted in the meantime. The **min/max marks read the box** like the probe does (chips say "(box)"; the whole-part interior mark is hidden). After a §28 nested run, the **nested box is the solid outline and the first box is dashed**, because the overlay is clipped to the nested box. |
| 16 | Lifetime | **One at a time**, replaced by the next. Dropped on any input change — result selection, field kind, geometry/pose, mesh resolution, loads, material, print settings, active property set. No persistence, no `.filasim` field, no staleness UI: a refinement is a reading, not a result. |
| 17 | Authority | **Strictly nothing changes outside the card.** The dock's min SF, the export guard, the §17 SF-target goal and the §20 settings optimizer are all untouched. Wiring an unvalidated correction into a design decision is a separate feature with its own interview. |
| 18 | Execution | A **second `Model` in the existing engine worker** (new `submodel` op), reusing the cancel + progress SharedArrayBuffers and the MT/COOP context. The two runs go sequentially, so peak memory is the global grid plus one sub grid. Not an in-place grid swap on the live `Model`: a failure mid-way would destroy the session's global result. |

### 27.2 The one piece of new core API

`VoxelGrid::voxelize` takes its bounds from the whole mesh
([voxel.rs:58](crates/filasim-core/src/voxel.rs#L58)); there is no sub-box
variant. Add:

```rust
pub fn voxelize_in_box(mesh: &TriMesh, h: f64, lo: [f64; 3], hi: [f64; 3]) -> Self
```

Same `WindingBvh` inside-test, same occupancy supersampling, same
`BOUNDARY_FLOOR` solid rule — **only the extent differs**. Any convention drift
and the refinement stops being comparable to the global, which is the entire
point of the delta it reports.

Two more followed, both display-side and both in `filasim-wasm`:
`clip_tris_to_box` (Sutherland–Hodgman against the six half-spaces, then a
triangle fan) and `Model::refine_surface`. Clipping rather than selecting whole
triangles is not fussiness: tessellation has nothing to do with the box, one flat
CAD face can be two triangles spanning the whole part, and a whole-triangle test
would show an empty box — or, taking anything that touches, paint refined colour
far outside the region that was refined. Every output vertex is an original
vertex or a point on an original edge, so the drawn surface lies exactly on the
CAD surface it covers.

### 27.3 Validation — measured 2026-08-02

`crates/filasim-core/tests/localrefine.rs` (`--ignored`, ~7 s):

| Test | What it pins | Measured |
|---|---|---|
| `shipping_path_stepped_bar_fillet` | The ACTUAL product entry point (`submodel::refine` from a triangle mesh, through `assemble`, the cut-face driver and the scored read-back) on the Ansys-referenced bar. Asserts, in order of what would actually break: the driver LANDS, the cut faces AGREE, and the peak MOVES. | Driver slip **1.3 × 10⁻⁵**, cut-face agreement **13.0 %**. σ₁ at the fillet: global **−43.6 %** vs Ansys → refined **−20.3 %**, from 11 240 driven nodes on a 259 k-cell box. (Re-measured 2026-08-03 at **ν = 0.3**, matching the reference; the test ran ν = 0.35 until then, which is a defect — see §27.6. It moved the refined figure by ~1.8 points, so the original −43.4 / −22.1 stands qualitatively.) |
| `printed_walls_match_a_global_fine_solve` | The only available validation of the WALLS-RESOLVED run — the headline number, which has no external reference. A printed bar refined h/4 around a point vs the same bar solved GLOBALLY at h/4 with the same print settings. Also the guard on `classify_cells_open`: with the flag off, the box grows a fake wall across its cut faces and this drifts. | Refinement **29.182** vs global-fine **29.814** → **−2.1 %**. Attribution: walls account for **+0.3 %** over the inherit run. (Was −1.0 % / +1.4 % before the per-face `open` fix of 2026-08-03; this box shares four of its faces with the grid boundary, so it was previously solving without the part's own top and side skin.) |
| `box_faces_keep_the_parts_own_shells_and_cut_the_rest` | Which box faces are artificial cuts (dec. 5, amended). A printed block clicked on its BOTTOM face: the box runs into the grid floor, so `open = [t,t,t,t,f,t]`, the bottom sub-row must be **all shell** (the part's real bottom layers) and the z ceiling — a genuine cut mid-part — must grow **none**. Runs unignored (0.3 s). | 324 / 324 bottom cells shell; 0 / 324 at the ceiling. |
| `regbench --check` | The global path is untouched. | **PASS** — every quality metric **+0.000 %**. |
| `smoke-wasm.mjs` §27 block | The API the browser actually calls — plan / run / hull / surface / field / clear — plus the rules easy to regress from JS: the box is priced BEFORE anything is voxelized, an over-cap request is **refused** rather than silently downgraded, the drawn surface stays **inside** the box (clipped, not selected), and a box wholly inside the part reports "no part surface" so the front end can fall back to the hull. | All pass; driver slip 2.0 × 10⁻⁶, 22 812 shell cells excluded from scoring. |

Three findings, all fixed and all worth keeping in mind:

- **A box face at the grid boundary is not a cut** (found 2026-08-03, from the
  question "are top/bottom layers used in the submodel?"). The box is clipped to
  the analysis grid, and `voxelize` snaps the grid's −z plane to the part's own
  bottom face so the first element row sits flush on the plate — so any box near
  the bottom of the part *shares that plane*, and a single global `open` flag
  deleted the part's real bottom shells from it. The same for lateral faces where
  the part fills its grid exactly. Openness is now decided **per face** from
  whether `plan`'s clamp hit the grid boundary, and the classifier runs on the
  **unpadded box grid** — multigrid padding is void cells on the high side, which
  the classifier reads as the part ending there (fake shell across the +z cut,
  fake wall band at +x/+y). Cost of the bug: a box at the bottom of a part solved
  with sparse infill where solid layers are printed.

- **The fine grid sees material the coarse grid dropped.** A sub-cell at the
  surface can be solid while its parent fell below `BOUNDARY_FLOOR` and was
  voided — a large part of why refinement helps. Mapping those to `eps = 0` made
  the solver read their nodes as inactive and pin them to zero, and the driven
  face silently stopped moving (**driver slip 0.99**). Inherit therefore falls
  back to the densest parent in the 3×3×3 neighbourhood, then to fully dense.
- **`NodeProblem::prescribed` must NOT be used for the driver.** It rescales the
  convergence test by `‖b − K·u_lift‖`, which is right for a support making a
  small localized motion and catastrophically wrong for a boundary-value driver:
  the lift is non-zero only on the box surface, so `K·u_lift` is the force needed
  to hold the whole interior at zero. The solve then "converges" in ~20
  iterations with the interior barely displaced. The plain `‖b‖` scale plus the
  tight `SUB_TOL` is what case 7.13 was validated with.

**Flagged, deliberately not covered:** BC re-application (dec. 9) is the largest
new code path and ships **without** a validation case of its own — a box
containing a support or load surface, checked against a global fine solve, was
considered and declined. Area-share scaling being quietly wrong is the most
likely defect in this feature. Revisit before the refinement is ever given
authority over a reported number (dec. 17).

**Pre-existing, unrelated:** `smoke-wasm.mjs` fails three assertions on master
independently of this feature — `signed von Mises has the von Mises magnitude`,
`TI printed SF field sane`, and `printed SF field sane`. All three were
confirmed failing on a clean checkout (stash → rebuild → run), and the suite
exits on the first, so reaching the §27 block requires bypassing them. They look
like one family: zero-allowable cells in the SF field, and surface recovery
applied per-field, since the read-back-fixes merge.

**Resolved 2026-08-03 — all three; `smoke-wasm.mjs` passes 441/441.** The two SF
ones were not zero-allowable cells at all: the surface fit carried 168 of 88 428
vertices a float hair PAST `SF_CAP` (10.000116), and the assertion reads
`v <= 10`. A safety factor is now clamped back into its own documented range
after the recovery (`cell_values_opt`). `signed von Mises has the von Mises
magnitude` had the diagnosis above exactly right — recovery is applied per SCALAR
field, so `vm` was extrapolated as a magnitude and `svm` as a signed field, and
they parted company wherever the sign flips. It passes now because the painted
field no longer takes the recovery at all (V&V case 7.14): `surface_recovery`
defaults OFF, since a degree-1 fit reads a stress concentration ~28 % low on a
printed part. Should the recovery ever paint again, `svm` must be derived as
recovered `vm` × the sign of the un-recovered field.

### 27.4 Build order

**One milestone, shipped complete** (2026-08-02). Core (`voxelize_in_box`,
`submodel.rs`, `classify_cells_open`, `surface_band_where`), the wasm API
(`refine_plan` / `local_refine` / `refine_hull` / `refine_field` /
`clear_refine`), the worker + client + store plumbing, the right-click entry,
the card and the refined-hull rendering landed together.

**Follow-up from first use** (2026-08-03): the per-face `open` correctness fix
above, plus three presentation changes under dec. 15 — the overlay tracks the
legend range and the deformation, the card docks and drags instead of covering
the box, and `refine_surface` draws the refinement on the part's own surface
(`refineOverlay` replaces `refineHull` on the worker protocol, carrying
positions + values + displacements for either surface).

A box **opens on Cells** (the refined sub-grid's own hull), not on the part
surface — that is the mesh the reported number was read off, and it shows the
refinement plainly, where the clipped part surface carries the same staircase
the refinement exists to see past. The choice is sticky for the session once the
user picks the other one.

### 27.5 Non-goals

Conforming/body-fitted submodeling (breaks the one-KE matrix-free/SIMD fast
path, and the prize shrank now that voxel submodeling reaches within 7–10 %).
The plan doc's Phase 1 — geometric resolution flagging from `cut_normals`
curvature — remains unbuilt and unvalidated; nothing here depends on it. Per-step
correction tables, multiple simultaneous refinements, persistence, and any
coupling to the optimizer or export.

### 27.6 Surface-shell read-back — stress on the CAD triangles (built 2026-08-03)

**Requested as a test, and explicitly reversible.** A second way to read the
refinement box: lay constant-strain triangles on the part's *own* tessellation,
sample the hex solve's displacement field at their corners, and close the stress
state with the condition that actually holds on an outer surface. Gated to STEP
imports, offered as a **Method** picker on the refine card, default off.

**The physics, and the one correction to the request.** The ask was plane
*strain*. On a traction-free outer surface that is the wrong closure: it sets
ε_nn = 0 and so manufactures σ_nn = λ(ε_tt + ε_ss) on a face that carries no
traction, inflating σ₁ by roughly ν/(1−ν) of the in-plane sum and getting the
triaxiality — hence von Mises and SF — wrong. The shipped closure is **plane
stress**: impose σ·n = 0, which for an isotropic material collapses to the
textbook tangent-frame law with no 3×3 solve. The `uniaxial_patch_…` unit tests
pin it; plane strain would return 1.17·S where they assert S.

Two consequences worth stating plainly. (a) The closure is only valid where σ·n
really vanishes — an **outer surface**. Read the same field on a plane whose
normal has a load component and it returns ~0.35·S, correctly, because that
plane is not free; the mode is therefore never for a section cut. (b) The
elements use **solid isotropic** material (`settings.e0`) on every result kind,
per Stefan's call that the surface of a printed part is wall. That is defensible
micromechanics, not a simplification: in-plane the wall and the infill beneath
it are in PARALLEL and share the tangential strain, so `E_solid · ε` is the
stress in the actual extrusion rather than a homogenized fiction. It reads
*higher* than the cell field on an as-printed result by roughly E_solid/E_eff,
and the card says so.

| # | Topic | Decision |
|---|-------|----------|
| A | Modes | **Voxel** (the shipping re-solve, still the default), **Surface** (no solve at all — read the existing global field on the triangles), **Both** (re-solve the box, then read the surface off *its* field). |
| B | Gate | **STEP imports only** (`stepInfo !== null`). The tessellation IS the element mesh here, so a coarse or sliver-ridden STL would be differentiated as faithfully as a good one and would report the mesher's noise as stress. meshStep tessellates from the exact CAD surface with a controlled sag. `surfshell` still drops slivers by aspect ratio and reports the edge-length distribution — the gate is the first line of defence, not the only one. |
| C | Where the strain is sampled | **NOT on the surface.** Sampling on it reads the Ansys fillet **25 % HIGH off a mesh that cannot resolve the fillet at all**, for two structural reasons: a surface vertex sits in a CUT cell whose trilinear support must be renormalized over the active nodes, and the active set changes *from vertex to vertex*, so two corners of one triangle read two differently-extrapolated fields and the difference lands in the gradient as fiction; and a cut cell is an ersatz soft continuum whose strain is not the material's even after `material_factor`. So the triangle is sampled at **two depths where the support is fully active (0.5 h and 1.5 h)** and the tangential strain is linearly extrapolated back to the surface. This is F3 surface recovery's idea one derivative earlier. Linear is the right order: the extrapolation is exact for any strain linear in depth, which covers both the constant-strain patch tests and beam bending — one depth alone would shave a bending peak by d/R. |
| D | Elements | The **whole original triangles** that reach into the box, never the clipped fragments: clipping makes slivers whose CST gradient is noise. `clip_tris_to_box_parents` maps each drawn fragment back to its parent's reading, so the picture stops at the box face while the physics never runs on a sliver. |
| E | Scoring | `surfshell::scored_tris` — the surface analogue of dec. 12. Elements within 2 h of an **artificial cut** face are dropped (penalty-spring layer); a face that is not open is the part's own surface and is the thing being measured, so nothing is dropped there. The BC-singularity exclusion applies too, but **its source differs by grid**: on the sub grid it is the submodel's own `score`, because re-deriving it would mean assembling the whole part's BCs against a grid a few mm across, where a support elsewhere on the part maps to no node and fails outright (found by the smoke test). |
| F | Reported | σ₁, von Mises, SF as before, plus the **99.9th percentile beside the peak**. A per-triangle extreme over ~17 000 elements is an extreme-value statistic; the spread between the two is the surface analogue of the cell path's recovered-vs-raw band, and the card leads with the percentile when they differ by more than 5 %. |
| G | Diagnostics | A shell has no residual, so its trustworthiness is the **mesh**: scored/total elements, edge length in units of h (the honest window is ~0.2–2.5; under it the element differentiates inside one cell, over it it averages across cells and flattens the peak), slivers and unsupported drops, and the **traction residual** — which is zero BY CONSTRUCTION, kept so a tangent-frame bug cannot hide. |
| H | Presentation | The surface reading **supersedes** the cell reading when both are present, with the cell number shown underneath and labelled. Two conventions with equal billing is how a reader ends up quoting whichever is larger. In the shell modes the "Draw on" picker is **gone** and the overlay is forced to the part surface: the sub-grid hull would carry the *other* convention's numbers under one legend, which is exactly what dec. 15 exists to prevent. |
| I | Authority | Unchanged from dec. 17 — **strictly nothing** outside the card. |

#### Measured (`tests/surfshell_validate.rs`, `--ignored`, ~8 s)

**Round Ø10 × 60 cantilever in bending**, where σxx = −M·y/I is closed-form and
the surface normal sweeps every angle. Error in σxx as % of the extreme fibre
stress at that station:

| h (cells/radius) | shell, near-axis | shell, off-axis | cells, near-axis | cells, off-axis |
|---|---|---|---|---|
| 1.0 mm (5) | **3.38** | **2.98** | 23.43 | 16.07 |
| 0.5 mm (10) | **2.40** | **2.66** | 11.51 | 10.93 |

Five to seven times better than the cell read-back, and it converges under
h-refinement (the assertion that keeps it from being a coincidence). Two things
were **not** as predicted going in: the gain is not concentrated in the off-axis
bin — the cells are *worse* near a grid axis — so this is not a staircase-
orientation story but a boundary-cell story; and the shell's own error flattens
out around 2.5 %, a floor set by the voxelized geometry (a staircased cylinder
has the wrong second moment), which no read-back can remove.

**Ansys stepped bar, σ₁ at the 1 mm fillet** (case 7.12; ν = 0.3 both codes).
`shell_h_ladder_on_the_ansys_fillet` walks the mesh ladder, because a single
mesh cannot tell an answer from a zero crossing — and here it is a zero crossing:

| h (cells/r_f) | cells (7.12) | shell max | shell 99.9th | shell 99th |
|---|---|---|---|---|
| 1.0 (1) | −60.3 % | −24.8 % | −25.9 % | −28.9 % |
| 0.5 (2) | −41.1 % | **−0.4 %** | −3.4 % | −16.6 % |
| 0.25 (4) | −29.4 % | +10.4 % | +7.3 % | −8.1 % |
| 0.125 (8) | −18.0 % | +18.6 % | +11.7 % | −4.0 % |

LC3 (torsion — pure shear at the root) does not converge at all: +19.9, +24.1,
+15.9, +17.2 across the same ladder.

**Two claims made when this shipped were wrong, and the ladder is what caught
them.**

The first draft of this section read the h = 0.5 number (−2.0 % then, −0.4 %
with ν corrected) as evidence that the shell had recovered the fillet from the
coarse solve. It had not. The cell read-back converges *from below* as h shrinks;
the shell **crosses zero at h ≈ 0.5 and settles +12…+19 % high**. The excellent
number is the sequence passing through the reference on its way up, and quoting
it was the exact error `round_cantilever…`'s h-refinement assertion exists to
prevent — applied to the smooth case but not, at first, to the concentration.

The second was the framing of **Both** as "resolution and true surface
together." An h/4 box puts the shell precisely in the range where it overshoots,
so Both is the *least* trustworthy combination on a concentration, not the most.

**What survives, and it is not nothing.** Production cell sizes are set by the
print — h ≈ 0.45…0.9 on this part. In that range the cell read-back is −41…−60 %
and the shell is −25…0 %. Both err low (unconservative), and the shell errs far
less. On a SMOOTH surface (`round_cantilever…`) the shell is 2.4–3.4 % and
converges properly. So the honest statement is: **at production resolution the
shell is markedly closer on this fillet, but it is differently wrong rather than
right, and it must not be h-refined toward.**

`shell_on_a_submodel_matches_the_closed_form` still holds — the same cantilever
refined at mid-span where nothing concentrates reads 3.13 % mean, the same as
shell-on-global — so reading a *driven box* is unbiased. The overshoot belongs to
the concentration, not to the submodel driver.

#### A second concentration, and a thin wall — the generalization tests

`hole_in_a_plate_second_concentration` asks whether the overshoot is a property
of the method or of that one fillet. Ø10 hole in a 120 × 60 × 6 plate under
tension, reference = Howland `Kt_net` = 2.573 on the ligament:

| cells/radius | cells | shell |
|---|---|---|
| 5 | −28.3 % | −3.0 % |
| 10 | −10.2 % | +12.7 % |
| 20 | **−0.6 %** | **+18.1 %** |

**Same +18 %, different topology.** The bias is the method's. And note what the
cell column does that the fillet's could not: given enough cells per feature it
**converges to the reference**. At 20 cells/radius the shipping read-back is
−0.6 % and the shell is +18.1 % — so at adequate resolution the cells are right
and the shell is wrong. The fillet case only looked different because 8
cells/r_f is not adequate resolution.

`thin_wall_tube_is_honest_about_what_it_cannot_read` (V&V 7.4's geometry, Ø20 ×
2 mm) was expected to be the killer for whole-model use — two depth samples do
not obviously fit in a 2-cell wall. **It is not a problem:** 100 % element
coverage at 2, 4 and 8 cells of wall, 1.6–1.7 % error against `σ = M·y/I`,
against 1.7–5.4 % for the cells. The nodes bounding a thin wall are still
*active*, so `sample_full` keeps its support. The worry was unfounded.

Two mesh bugs in that plate builder are worth recording because the guards
caught them and nothing else would have: both vertical walls were wound
inside-out (caught by an analytic-volume assertion — a bore wound outward
voxelizes as a solid plate and no downstream number complains), and the bore was
not subdivided through the thickness, making every element an aspect-36 sliver
that `surfshell` correctly dropped, leaving nothing to read. The reference itself
was also wrong at first: the Howland polynomial is `Kt_net`, not `Kt_gross` — it
falls below 3 as the hole grows, which is impossible for a gross-referred
factor.

#### The cell-side candidate, and why the STEP gate is load-bearing

`surfstress.rs` gained two `Recovery` variants to test whether the depth
extrapolation could be done on cells, with no tessellation and therefore no gate
— which would also have fixed the interior and the reported safety factor.
**D1** (strain at 0.5 h / 1.5 h below the surface, extrapolated, solid modulus)
and **D2** (D1 + σ·n = 0). Case 7.12 LC2:

| h | mean (today) | cut+surf-rec | D1 | D2 |
|---|---|---|---|---|
| 1.0 | −60.3 % | −85.4 % | −24.3 % | −29.4 % |
| 0.5 | −41.1 % | −51.0 % | +14.6 % | +14.6 % |
| 0.25 | −29.4 % | −36.0 % | +24.0 % | +23.3 % |
| 0.125 | −18.0 % | −22.6 % | **+35.3 %** | **+35.2 %** |

They **diverge upward** — implied Kt reaches 2.14–2.55 against a true 1.58–1.86.
The reason is the thing the shell does that they cannot: a shell discards
`∂u/∂n` and replaces it with the traction condition, while D1/D2 keep the full
gradient including the component that is worst at a boundary, then amplify its
noise by the extrapolation's 1.58× lever before a max is taken. Discarding that
component needs a surface tangent frame; a tangent frame needs a tessellation.
**So the STEP gate is not incidental — it is what makes the method possible.**

Incidentally confirmed: `cut+surf-rec` (F3) is worse than the plain mean at every
mesh on this case, by 10–25 points — an independent reason for the §27.5 /
case 7.14 decision to default `surface_recovery` off.

Also gated: `regbench --check` **PASS, every quality metric +0.000 %** (the
`sf_from_stress` extraction out of `sf_cells_ti` is bit-identical), 124 core lib
tests, `tsc` clean, and `smoke-wasm.mjs` **all passed** with a new §27.6 block
covering the contract the browser depends on — `surface` costs no solve and
reports none, an over-cap box does not block it (nothing is voxelized), the
shell refuses to fake a voxel hull, `both` reports both readings, and the
drawn ≤ reported invariant survives the new convention.

#### The REAL tessellation — `roundbarwithstep.step` through meshStep

Everything above used a `revolve()` mesh built in the test: 240 even divisions,
uniform triangles, no CAD face boundaries. A real import is none of those.
`real_step_tessellation_vs_ansys` runs the actual file through the app's own
path (`web/scripts/tessellate-step.mjs` → `roundbar.bin`, 24 346 triangles, 6
CAD faces, fillet = the torus face at 1 985 elements) and compares the two
readings a user can actually obtain: **map on STL** — the shipping default (F1,
no F3, mean nodal recovery, sampled at the STL vertices, i.e. literally the
painted field) — and the shell.

| LC | h (cells/r_f) | map on STL | shell |
|---|---|---|---|
| axial | 1.0 (1) | −36.5 % | **−21.6 %** |
| bending | 1.0 (1) | −52.4 % | **−28.9 %** |
| torsion | 1.0 (1) | −34.5 % | **+9.6 %** |
| axial | 0.5 (2) | −24.3 % | **−5.2 %** |
| bending | 0.5 (2) | −35.8 % | **−11.0 %** |
| torsion | 0.5 (2) | −18.9 % | **+8.7 %** |
| axial | 0.25 (4) | −19.6 % | **−8.1 %** |
| bending | 0.25 (4) | −24.6 % | **−9.6 %** |
| torsion | 0.25 (4) | −8.0 % | +10.1 % |
| axial | 0.125 (8) | −11.7 % | **+5.3 %** |
| bending | 0.125 (8) | −16.4 % | **+5.0 %** |
| torsion | 0.125 (8) | **−1.3 %** | +6.6 % |

**On the real mesh the shell is better at 10 of 12 points, and the runaway
overshoot does not appear** — bending goes −28.9 → +5.0 % across the ladder
instead of the synthetic mesh's −24.8 → +18.6 %. Torsion sits at a stable ~+8 %
rather than +16…+24 %. At print resolution (h ≈ 0.5 here) the shell is a factor
of 2–3 closer in every load case.

`coarser_elements_lower_the_shell_peak` was written to explain that gap and
**failed to**. Coarser surface elements do lower the reading monotonically
(+18.6 % at edge/h = 0.91 → +3.1 % at 7.19, one solve, four tessellations), but
that trend is confounded with coarse elements simply not resolving where the
peak is — and, decisively, it does not fit: the synthetic mesh at edge/h = 1.82
reads +17.8 % while meshStep's at edge/h = 2.06 reads +5.0 %. Same ratio, 13
points apart. **Why a real adaptive tessellation reads better is not
established.** It matters, because every synthetic number in this section is
therefore a pessimistic bound on what the product actually does, and the two
concentration ladders above should be read in that light.

#### 27.6b Whole-model surface reading — the third viewport chip (built 2026-08-03)

`resultSurface` gains **`"surface"`** beside `stl` and `voxel`
([ViewportChips.tsx](web/src/ui/ViewportChips.tsx)), backed by
`Model::surface_field(kind)`, which runs `surfshell::shell_stress` over the whole
mesh and returns one value per soup vertex — the same layout `result_field`
produces, so the renderer is unchanged and the scene draws it on the STL
geometry.

**Gated on three conditions, all from the physics** (`surfaceResultBlockedReason`
is the single predicate the chip, the setter and the auto-fallback all use, so
they cannot drift): a STEP import; a stress or safety-factor field; and **no
section plane** — the closure is `σ·n = 0`, true on an outer surface and false on
a cut face, where it reads ~0.35× the truth. Changing the field or opening a
section while it is active falls back to `stl` in `pushScalarField`, the funnel
every such change already passes through.

**What is blanked, and why it is one rule.** Elements the shell could not read
(slivers, no fully-active support at depth) plus **every triangle carrying a load
or support** and the §17/§20 singularity zone around a rigid one. A pressure face
could in principle be projected onto its known traction (`project_traction`
takes `t̄`), but a support's traction is a REACTION, not an input — there is no
honest value there, so both get the mask-grey the criterion fields already use.
BC membership is exact (`bcs[i].tris` index the working mesh), not a geometric
radius.

**Smoothing, which the refinement overlay deliberately does not do.**
`surfshell::smooth_to_corners` area-weights the element TENSORS onto welded
vertices and derives the scalar afterwards — σ₁ and von Mises are nonlinear, so
averaging the scalar would report a state no stress tensor produces. It is
evaluated **per corner** with a 30° crease (`CREASE_COS`), so a CAD feature edge
stays sharp instead of being blurred across a real discontinuity. Follows the
global `smooth_stress` toggle; its own cache (`surfFieldCache`) is separate from
the STL one because the two hold different physical quantities on identical
geometry, and a shared cache would paint the cell field and call it the surface
reading.

**One bug worth keeping.** The first version masked AFTER smoothing, so a
support's singular stress dragged its neighbours up while itself vanishing. The
smoke test caught it on an invariant that is free to assert and hard to argue
with: **σ₁ is convex, so `σ₁(mean) ≤ max σ₁` — smoothing can never raise the
peak.** It read 21.982 against an unsmoothed 21.682. Masked elements are now
retired from the field before anything averages, which is the same rule
`refine_field` states for cells.

**The blank fringe along edges, and why the obvious fix was wrong (2026-08-04).**
Elements were reading nothing in a thin band wherever two CAD faces meet. The
obvious diagnosis — the voxel hull retreats from the CAD surface at a convex
edge (by up to `√3/2·h` at a corner), so the `DEPTH = (0.5, 1.5)` probe never
reaches full support — is **wrong**, and the ladder says so flatly:

| h = 0.5 | unread | fillet peak | vs Ansys |
|---|---|---|---|
| depth (0.5, 1.5) | 111 | 96.32 | −11.0 % |
| depth (1.0, 2.0) | 111 | 79.45 | −26.6 % |
| depth (1.5, 2.5) | 111 | 56.38 | −47.9 % |
| depth (2.5, 3.5) | 111 | 48.85 | −54.9 % |

Identical at every depth and every h — deeper probing recovers **zero** while
destroying the reading it does reach (the leading extrapolation error is
`≈ ½·ε''·d₁·d₂`, so `(2.5, 3.5)` carries 23× the truncation of `(0.5, 1.5)`).

The diagnosis that survives contact: every refused element is on a **rim**, and
the boundary refusing it belongs to the NEIGHBOURING face. An end-cap triangle
at the outer rim of the round bar has the cap's normal, so the probe travels
along the axis — away from the cap, and straight down the cylinder it is
touching. The probe runs *parallel* to the staircase that is refusing it, which
no depth escapes. Every one of the 111 sat at r ≈ 5.93 on a bar of radius 6.

The fix is therefore sideways, not deeper: [`RIM_SHIFT`](crates/filasim-core/src/surfshell.rs)
translates the element rigidly within its own tangent plane — eight directions,
quarter-cell radii, nearest hit wins. Measured on the real import: **111 → 0
unread at every h, the largest shift ever needed is 0.25 h, and the referenced
fillet peak does not move a digit** (96.32 → 96.32). Raising the cap to 2 h
changes nothing, because the search takes the nearest hit.

Two invariants make it a measurement rather than a fudge, both worth keeping:
the shift is the same for BOTH depth samples (so their difference is still
purely normal and the extrapolation is untouched), and the same for all THREE
vertices (a rigid translation — a per-vertex shift would deform the triangle and
manufacture strain, the same trap `sample_full` exists to avoid). It invents
nothing: an element with no material behind it in any direction still comes back
blank. The residual honesty cost is that a genuinely sharp convex rim reports
the value just off the edge, so an edge concentration reads slightly low — which
is why the count and the largest shift used are surfaced on the card
(`shifted` / `shiftMax`) instead of being swallowed.

**A second one, on the consuming side.** The mask is `NaN`, and `NaN` propagates
through `Math.min` — so the legend scan in [FieldServer.ts](web/src/engine/FieldServer.ts)
returned `NaN…NaN` the moment one triangle was blanked, and every vertex
normalized to the low end: a uniformly blue part with a live, correct hover
readout (the picker indexes the array directly and never sees the range). Range
scans over a maskable field must COMPARE (`if (v < min)`), never reduce with
`Math.min`; the other three scans in that file already did, and the same fix
went into `ColorManager`'s auto-range fallback. `smoke-wasm.mjs` now pins that a
comparison scan of `surface_field` reads a finite range. The surface reading
also does **not** take the volumetric widening the cell surfaces do: those
interior extremes are a different convention, and with sections blocked in this
mode they would only compress the shell scale toward a number nothing on screen
shows.

#### Verdict (2026-08-03, after the full bench)

**Where it belongs, in one line: a warning light at print resolution, never an
answer, and never whole-model.**

| regime | cells | shell | use |
|---|---|---|---|
| smooth surface, any h | 1.7–23 % | **1.6–3.4 %**, converges | shell is simply better |
| concentration on a REAL import, print h | −19…−52 % | **−5…−29 %** | shell 2–3× closer |
| concentration on a REAL import, refined | −1…−16 % | +5…+10 % | comparable; different signs |
| concentration, SYNTHETIC fine tessellation | −0.6…−18 % | +13…+19 % | cells win — but see above |

The last row is the pessimistic bound, not the product. On the geometry the app
actually imports, the shell is better at 10 of 12 measured points and never
worse than −29 %, where the painted field reaches −52 %.

What has NOT been shown is that the shell converges. It doesn't: it settles at
+5…+10 % on the real mesh and +13…+19 % on synthetic ones, while the cell path
keeps improving with h. So the shell is **better at print resolution and worse
asymptotically**, and the crossover is somewhere around 4–8 cells per feature.

On the question this bench was built to answer (2026-08-03, Stefan: "does it
make sense to use the same approach for the whole model"): **as a display option,
yes — as a replacement for the painted cell field, no.** Whole-model painting
would be markedly closer at the resolution parts are actually meshed at, which is
a real gain. But it would also disagree with the dock's safety factor, which is
read from cells, and the disagreement grows exactly where a user refines to
check. Ship it as a toggle beside the current painting, not instead of it, and
leave dec. I alone.

`Both` remains the weakest mode on the synthetic evidence, though the real mesh
softens that — its h/4 box lands near the crossover rather than deep in an
overshoot.

**Not covered, deliberately.** Anisotropic surface material (dec. B fixes it
solid by decision, so a wall printed at an angle to the surface is not modelled);
concave regions where two depth samples straddle a thin section; the real
`roundbarwithstep.step` tessellation from meshStep, which would test whether an
uneven CAD tessellation behaves like the synthetic ones here; and any printed
part against an external reference. As a test feature under dec. I it has
authority over nothing, so these bound the reading, not the design.


---

**stressbench log (2026-10-04).** The local surface-stress accuracy benchmark (spec: `reports/Local stress accuracy methods benchmark.md`) lives on branch `stressbench`; results, Stage-0 verdict and reproduction commands are in `docs/stressbench-results.md`. Headline for this document: the §27/§27.6 Ansys-bar percentages hold (Ansys agrees with an in-house extrapolated axisymmetric reference within 0.1–0.8 %); the Kirsch/T2 percentages are ~6.6 points too optimistic (plane-stress Heywood vs a thick plate). No §28 proposal until the Stage-0 decision.

**stressbench log (2026-10-05).** Stage 1 (A1) measured; details in `docs/stressbench-results.md` §10. A1 as specified (SPR-CX on clean cell-centre stresses) is rejected on the evidence; the amended A1u (equilibrated displacement recovery, bench-only) reads fillets within ≈ ±5 % from 5 cells per radius, and the §27 box read with A1u puts every benchmarked fillet within ±4.6 % from print-resolution drivers (18/18 load cases). No shipping code changed; no §28 proposal until the Stage-2 decision.

**stressbench log (2026-10-05, Stage 2 decision).** §13 (Stefan's grooved shaft) failed A1eq's −5 % floor at 4–8 box cells per radius; §14 measured the two ways forward. Stefan chose option 1, the resolution-gated deeper box (2026-10-05). The proposal follows as §28.

---

## 28. Deep probe — surface recovery and a resolution gate for the §27 box (proposal 2026-10-05)

**Why.** The stressbench programme ([docs/stressbench-results.md](docs/stressbench-results.md) §10–§14) measured what the §27 probe card reports against external or exact references on four part families. The card's headline, the raw max over the scored cells, reads **−1 … +47 %**: +3 … +47 % on Stefan's Ansys hook, up to +25 % on his grooved shaft. No reading on the card is bounded on both sides. A1eq is a surface recovery that fits a cubic displacement field to the box's nodal values: Navier-exact, σ·n = 0 collocated on the CAD triangles, curvature-adaptive patch, edge-aware at sharp CAD edges, quadratic at creases. It reads the box within **−4.4 … +5.9 %** on shaft fillets, the hook and the exact T12 bars (120 runs). On the 0.5 mm groove, though, at 4–8 box cells per radius it reads down to **−9.8 %**, which fails the programme's −5 % floor. Under-prediction is the unsafe sign. §14 then showed a second, deeper box clicked at A1eq's own peak passing all 90 groove runs (−3.1 … +2.6 % from the 0.5 mm driver). That holds **provided the hot face is tessellated with facets no longer than about one box cell**, and the app's 15° import does not do that: on the app facets the same boxes over-read by up to +11.5 %. Stefan chose this option (2026-10-05) over B5, Q2 elements in the box, which is research-only.

**Shape: three changes to the §27 probe, nothing else.**

1. **A1eq becomes the box's headline reading** on Solid results (dec. 1–3).
2. **A resolution gate.** When A1eq's own curvature estimate at its peak puts the feature radius under N box cells, one nested box refines around that peak (dec. 4–7).
3. **Per-face re-tessellation** of the CAD faces the box touches, so the box solves and reads the CAD surface rather than its facets (dec. 8–10). This needs meshStep 0.1.2 (§28.2).

### 28.1 Decisions

| # | Topic | Decision |
|---|-------|----------|
| 1 | Scope | **Solid results and the Voxel method only.** As-printed boxes keep exactly today's §27 reading. A1eq assumes one homogeneous isotropic material inside its fitting patch, and every reference in the programme is a solid part; a printed wall over infill has no validation case. The §27.6 Surface/Both shell modes are unchanged. STL imports are included: crease detection runs on the 10° segmentation patches the app already builds, and dec. 10 covers their facets. |
| 2 | Reader | **A1eq exactly as frozen in stressbench commit `a4f9781`, with no retuning.** The fit is a cubic u, nodes weighted by (mean adjacent occupancy)⁴, patch radius 0.3·ρ clamped to [2.5, 4.5] cells, Gaussian width radius/1.75, traction weight β = 1 within a 30° normal cone (collocation width 1 cell), and exact traction projection at the point. The ¾-cell tangential ring average applies where ρ ≥ 6 cells. A crease is a vertex where two CAD faces' corner normals differ by more than 20°; the curvature estimate skips samples on faces meeting the evaluation face at a sharp edge, and crease vertices are refitted with a quadratic. It is ported into core as `crates/filasim-core/src/surfrecover.rs`, and the stressbench readers switch to the port. |
| 3 | What is scored | Every corner of the box's **scored triangles**. These are triangles of the box's surface mesh (the re-tessellated one when dec. 9 applies) that meet four conditions: the centroid is inside the box; the triangle carries no BC; every corner is at least 2 driver cells from every ARTIFICIAL cut face (`plan.open`); and the centroid is outside the run's excluded cells (§27 dec. 12). The headline is the max over corners of the field kind on screen (σ₁ or von Mises), or the min for SF. SF is evaluated from the recovered tensor through `strength::sf_from_stress`. The overlay draws exactly these corner values on the scored triangles, with the rest masked grey, so `max(drawn) ≤ reported` holds by construction. **Amended 2026-10-05, before any validation run (cost, not accuracy):** A1eq is read only in the box's **hot zone**: scored triangles that have, within one cell, a scored cell whose raw value is within ½ of the box's own scored-cell extreme (SF: within 2× its minimum). The rest are drawn grey. The gate (dec. 4) reads a **coarse pass**, one corner per box cell; only the level that becomes the headline is read in full. Measured cost on the groove: a full read of a re-tessellated box made one probe take 325 s in single-threaded wasm; with these two changes it takes 28.6 s, and the readings are the same to the digit. The raw box cells read −1 … +25 % at every measured peak (stressbench §13.5), so the cells at the true peak stay well above half of the box's cell extreme. |
| 4 | Gate | ρ = A1eq's edge-aware curvature radius at the headline corner, in box cells. **ρ < N = 10 → nest.** N is fixed here, before any validation run. §10 measured A1u within ±2 % at 10 cells per radius and −4 … −9 % at 5. The groove passed at 8 only with fine facets, so 10 is the margin. The signal is purely geometric (no solve enters it): 4.0 / 8.0 on the groove at drivers 0.5 / 0.25, 89–161 on the hook (never fires), ∞ on T12. |
| 5 | Nested box | The nested box is refine 4 of the first box's cells (h/16 at the default tier) and ±8 first-box cells wide. It is centred on the headline corner and **shifted, never shrunk**, so every face stays at least 3 first-box cells (`DRIVEN_EXCL_CELLS` + 1) inside the first box's artificial cut faces. A nested face that reaches one of those cuts would read the cut as the part's own surface; that is §14's one ⚠ run. Faces the first box shares with the analysis-grid boundary stay closed, as in §27. The nested box is driven by the first box's solution through the unchanged §27 driver, inheriting the first box's material. **At most one nesting.** Its cells are counted against the same cap. |
| 6 | Under-resolved | If ρ is still under N in the deepest box, or the nested box cannot run (over the cap, or a refusal), the card shows the interval **A1eq → max(A1eq, raw cell max)**. It also says "feature under-resolved: X cells per radius — quote the upper value". On the groove the raw cell max never read more than 1.1 % low (−1.1 … +25 %) where A1eq read −9.8 … +1.2 %, so the upper end is the safe one to quote. |
| 7 | Card | The headline is A1eq. Under it go: one line "resolved at X cells per radius (ρ ≈ r mm) · box h … · refined once / twice"; the deepest box's raw cell max, labelled as such; and the facet line (dec. 10). Driver slip, face agreement and peak-near-face are shown for the deepest box; the first box's go to the log. The validated band ("−5 … +6 % on the stressbench families") appears only after §28.3 passes, and is removed if it does not. |
| 8 | Re-tessellation | **STEP imports only.** Before the first box solves, each **curved** CAD face (finite ρ_f) whose working-mesh triangles reach into the box gets a per-face meshStep override: `normalDeviation_f = clamp(h_f / ρ_f, 2°, global)` and `maxEdge_f = min(global, 40·h_f)`. The second term lifts meshStep's `maxEdge/40` floor. ρ_f is the face's smallest curvature radius inside the box, from the same estimator as dec. 4 run on the imported working mesh (geometry only, no solve). h_f is the first box's cell, or **a quarter of it** on faces with ρ_f < N·h_box. Those are the only faces that can trip the gate, so one re-tessellation per probe serves both levels. Planar faces are not touched. The 2° floor bounds the triangle count on large-radius faces: kinks of 2° every few cells. §14's 2° and 5° tessellations read the same on the two placements tried. |
| 9 | Mesh swap | The re-tessellated part (whole, watertight) **replaces the working mesh for the box only**: voxelization, BC re-application, A1eq and overlay. The global grid and solution are untouched. BCs carry over by CAD face. A BC with triangles inside the box that does not cover whole CAD faces refuses the swap; the box then runs on the imported facets, and the card says so. |
| 10 | Facet note | When the swap did not happen (STL, a meshStep without the option, or a refused swap), the card says "read on the imported facets — a deep box can over-read a faceted fillet". Over-reading is the measured direction (+5 … +12 % on the groove at 15°). |
| 11 | Grid-boundary click | `submodel::plan` clamps the click 1e-9·h inside the grid. Today a click on a face lying exactly on the grid's last node plane is refused with `OutsideGrid` (stressbench §12.5; e.g. the hook's top face at h = 0.5). This is a no-op for every interior click. |
| 12 | Authority | Unchanged (§27 dec. 17): strictly nothing outside the card. |
| 13 | Cost | **When the gate fires:** one more box (≈ 0.3–0.6 M cells, roughly 20 s in wasm, an estimate) and one meshStep pass over the whole STEP. That pass takes about the import's time, and it is spent whether or not the gate fires. **Every probe:** the A1eq read (≈ 1–4 s). **Measured 2026-10-05** (Node, single-threaded wasm; Stefan's groove, driver h 0.5, 100 MPa pull, gate firing): **13.3 s** for the whole probe on the imported facets, **28.6 s** re-tessellated. The re-tessellation itself took 1.0 s: 3 faces, 401 k triangles, watertight. On that one placement it read +8.0 % on the imported 15° facets against +3.0 % re-tessellated, the direction §14 predicted. One placement is not evidence; §28.3 is. Also seen there: the face-radius estimate read 1.36 mm on a Ø12 cylinder (true 6 mm) that meshStep had meshed as a sliver band. It errs fine, which costs triangles but not accuracy. |

### 28.2 meshStep 0.1.2: per-face overrides

`importStep(src, { faceOverrides })`, with `faceOverrides: Record<stepEntityId, { normalDeviation?, maxEdge?, surfaceDeviation? }>`. Each overridden face's mesher runs with that face's values. The edge pass already samples every B-rep edge once, at the finest target of its adjacent faces (`edgeMaxLen`); it now includes the overrides, so a shared edge stays one polyline and the mesh stays watertight. **Default output must stay bit-identical** (`test/char.ts`).

InFEAll pins `meshstep@0.1.1` from npm, so the app feature-detects the option and falls back to dec. 10 until 0.1.2 is published and the pin is moved. Publishing is Stefan's step.

### 28.3 Validation (pre-registered 2026-10-05, before any run of the production path)

**Entry point.** The core function the wasm probe calls, driven by stressbench. The global solve uses the app's tessellation; the box uses dec. 8's re-tessellation, made with the meshStep source carrying the 0.1.2 option, through the app's `stepConvert` path. The face set and ρ_f come from the production code. Rotated placements rotate the re-tessellated mesh with the part.

**Seen families:**

* **T7/T8 shaft fillets:** 18 cases at their §10.6 configurations, σ₁.
* **Hook:** 15 placements × drivers 0.5 / 0.25, von Mises against Ansys.
* **T12:** sharp and chamfer30 sections, LC-A / LC-C, 9 placements × 0.5 / 0.25, σ₁ exact.
* **Groove:** 15 placements × 2 drivers × 3 load cases, von Mises against the axisymmetric reference.

**Held-out part: a U-notched shaft, new, never run before this entry.**

* **Geometry:** Ø16 × 50 mm along x, with a U-notch at x = 25: depth 2 mm (root Ø12), root radius 0.4 mm, parallel flanks 0.8 mm apart, sharp 90° mouth edges.
* **Material and support:** steel, E 200 GPa, ν 0.3, fixed at x = 0.
* **Load cases:**
  * LC1: 100 N transverse on the x = 50 face;
  * LC2: 100 MPa axial pull on the x = 50 face;
  * LC3: 5000 N·mm torque about x on that face.
* **Reference:** the in-house axisymmetric-harmonic Q9 ladder on an exact-arc block mesh, with GCI reported; von Mises at the root, σ₁ alongside.
* **Model:** the STEP is written by a script (no CAD kernel is installed) and imported through meshStep like the groove.
* **Runs:** 15 placements (the 8 sub-cell offsets and 7 rotations of §13.5) × drivers 0.5 / 0.25 × 3 load cases = 90 runs.

**Pass rule.** On **every** run of every family, at the default tier (refine 4, ±8, clicked at that placement's painted max), the deep-probe headline must read within **−5 … +6 %** of the reference, in each family's own field kind as listed above. Reported beside it: how often the gate fired, the cells per radius reached, the cells, and the time.

**Port fidelity.** On the §12 / §13 inputs (same mesh, no re-tessellation, gate off) the core port must reproduce the bench reader within 0.1 points.

**Shipping-path guards.**

* `regbench --check` at +0.000 %.
* `node scripts/preflight.mjs` green after `npm run wasm`.
* smoke-wasm gains the deep-probe contract:
  * the Solid headline is A1eq;
  * drawn ≤ reported;
  * the nested box stays inside the first box's cuts;
  * the gate stays off on a flat bar;
  * As-printed is unchanged.

**If the held-out part fails, nothing is tuned against it.** The result is reported here, and work stops for Stefan's decision, as it did after §13.

### 28.4 Build order

1. Core port (`surfrecover.rs`) and the port-fidelity check.
2. Core probe orchestration: the gate, the nested box, the face-ρ request and the BC face mapping.
3. meshStep `faceOverrides`, in its own repo: local commit, version 0.1.2, not published.
4. Wasm API, worker, store and card; smoke test.
5. Validation per §28.3 → `docs/stressbench-results.md` §15, with the measured numbers written back here.

### 28.5 Validation outcome (2026-10-06): the held-out part fails at the coarse driver. STOP.

Run as pre-registered in §28.3 (`stressbench s28`; details in [docs/stressbench-results.md](docs/stressbench-results.md) §15).

**Seen families: 210 of 210 runs pass, −3.3 … +5.5 %.**

* Shaft fillets: −0.8 … +5.0.
* Hook: −0.7 … +4.8, the gate never fires.
* T12: −2.6 … +5.5.
* Stefan's groove: −3.3 … +3.1 at both drivers. This is the case that failed in §13, at −9.8 %.

**Held-out U-notched shaft: driver 0.25 passes all 45 runs (−3.7 … +1.0); driver 0.5 fails 31 of 45, down to −48.9 %.** The reader is not the cause. The 0.8 mm notch gap is 1.6 global cells wide, and at most placements the global voxel model bridges it: the gap cells are kept at 32 % occupancy. The global model is then 6 % too stiff, and the box is driven by the displacements of an almost un-notched shaft.

The failure is **silent**. The cut-face agreement reads 8–9 %, under dec. 14's 15 % limit. Today's §27 card fails the same way (−18 … −23 %), and the deep probe reads 4–12 points lower than it, because nothing over-reads to offset the driver error. So the band in dec. 7 is **not** shown on the card.

Options for Stefan, each needing its own pre-registered test on a new held-out part:

* (a) Detect a bridged gap: compare the box's fine material with the global, or check the CAD for opposite surfaces closer than 2 global cells. Lead the card with "refine the global resolution". An exploratory face-pair detector catches every axis-aligned bridge but misses the diagonal ones.
* (b) Run the deep probe only where the global model resolves the feature's neighbourhood.
* (c) Keep the deep probe off by default (`deep: true` opt-in) until (a) or (b) is validated.

Code state: on branch `stressbench` only, nothing pushed. meshStep 0.1.2 (`faceOverrides`) is on meshStep's branch `face-overrides` and unpublished.

**stressbench log (2026-10-06).** §28 built and validated; seen families pass and the held-out U-notch fails at driver 0.5 (driver bridges the notch gap). `docs/stressbench-results.md` §15. STOP for Stefan's decision.

### 28.6 Thin-gap flag (Stefan's decision 2026-10-06; pre-registered before any run)

**Why.** Stefan chose option (a) of §28.5, in this form: **flag the gap, don't fix the simulation.** Bridging sub-cell gaps is wanted: it is how an assembly of touching or nearly touching bodies analyzes as one part. So the voxel model stays as it is. A scan finds gaps the analysis grid cannot resolve, and the card and the result notice say so. The scan only changes what is displayed.

| # | Topic | Decision |
|---|-------|----------|
| 14 | Gap scan | Geometry checked against the analysis grid's cell h. The working mesh is sampled at ≤ h spacing: each triangle is split into k² sub-triangles, k = ⌈longest edge / h⌉, with one sample at each centroid carrying its area. From each sample, a segment of length W = 3h is cast both ways along the triangle normal. The first hit on another triangle, at distance w, is a **gap site** when two conditions hold. (i) The generalized winding number at the segment's midpoint is < 0.5, i.e. the segment crosses empty space. (ii) The hit triangle faces the ray: \|n_hit · d\| ≥ 0.5, so the walls are within 60° of facing each other and grazing hits on rims and edges are dropped. Casting both ways and testing the winding number make the scan independent of facet orientation (STL files with flipped facets). A round-bottomed groove, a fillet and a notch opening wider than 60° give no sites, because their walls never face each other across less than W. A small hole does give sites (diameter < W). |
| 15 | Width rule | **Narrow = fewer than 3 cells across** (w < W = 3h), **whether or not this particular grid bridges it.** Behind the 3: the U-notch, which is seen data and not validation, passes every run at 3.2 cells across its gap and fails 31 of 45 at 1.6. At 1.6 cells, the placements where the grid happened to leave the gap open still read down to −7.9 % (LC1). |
| 16 | Bodies | A **shell** is a connected component of the welded working mesh (the union-find of `segment::body_count`). A site whose two walls belong to one shell is a **narrow gap in a body**: a notch, slot, slit or small hole. That is the case that misleads, and the only one that is flagged. A site whose walls belong to different shells is a **narrow gap between bodies**: the assembly case. It is information only. |
| 17 | Bridged | A site is **bridged** when every analysis-grid cell along its open segment is solid; the segment is sampled every h/4. This is reported beside the flag and never decides it (dec. 15). |
| 18 | Card | A refine result is **flagged** when in-body sites with midpoints inside the first box (`plan.lo … plan.hi`) carry at least h² of wall area. On a flagged card:<br>(i) the number stays, labelled "likely reads low";<br>(ii) the "resolved at X cells per radius" line is dropped, and dec. 7's band is never shown;<br>(iii) the card leads with "The analysis grid has N.N cells across a w mm gap here (and bridges it); the box is driven by a model that does not resolve it", followed by the fix: "voxel size ≤ w/3 mm resolves it", where w is the narrowest in-body gap in the box.<br>This applies to every refine result: Solid, Voxel and As-printed, with or without the deep probe. |
| 19 | Result notice | After every solve, if in-body sites anywhere in the part carry ≥ h² of wall area, the result notice says: "The analysis grid has fewer than 3 voxels across a gap inside a body (narrowest w mm near x, y, z; bridged / open). Stresses near it read low; voxel size ≤ w/3 mm resolves it." Sites between bodies go to the log only: the area bonded across narrow gaps, and the narrow-gap area that stays open at this voxel size. |
| 20 | Authority | Display only. No solve, voxelization, BC, optimizer or export path reads the scan. `regbench --check` stays at +0.000 %. |
| 21 | Cost | One scan per (mesh, grid), cached. The time is measured in smoke-wasm and reported. |

### 28.7 Flag validation (pre-registered 2026-10-06, before any run)

**Held-out part: a V-notched shaft, new, never run before this entry.**

* **Geometry:** Ø20 × 50 mm along x, with a V-notch at x = 25.
  * Depth 3 mm (root Ø14), root radius 0.5 mm.
  * The flanks open at 20°, each 10° off the radial plane; sharp mouth edges.
  * The gap is 0.98 mm across between the root tangent points and 1.90 mm at the mouth.
  * The flanks are cones and the root is a torus.
* **Material, support and loads:** as the §28.3 U-notch. Steel, fixed at x = 0. On the x = 50 face:
  * LC1: 100 N transverse;
  * LC2: 100 MPa axial pull over πR²;
  * LC3: 5000 N·mm torque.
* **Reference:** the axisymmetric Q9 ladder on the U-notch block mesh with tilted flanks. Before the reference runs, the tilted mesher at 0° must reproduce the U-notch reference to the printed digit.
* **STEP:** written by the U-notch script, extended with the flank angle, and imported through meshStep. At 0°, the script's output must stay byte-identical.
* **Runs:** 15 placements × drivers **0.5 / 0.3** × 3 LCs = 90 runs. Each uses the deep probe at the default tier, clicked at the placement's painted max, with the flag computed by the production scan on that run's own global mesh, grid and first box.
* **Expected flags, from geometry alone:** driver 0.5 flagged (the root gap is 2.0 cells across); driver 0.3 not flagged (3.3 cells).

**Pass rule.**

1. **Every unflagged held-out run within −5 … +6 %** of the reference (von Mises). If fewer than 30 held-out runs are unflagged, the test is **inconclusive** and is reported as such.
2. **Bodies:** a Ø6 pin through the Ø6.4 bore of a Ø20 × 20 mm sleeve (two bodies, 0.2 mm radial clearance) at h 0.5. It must give zero in-body narrow-gap area and a non-empty set of between-body sites.

**Reported, not pass/fail:**
* the error spread of the flagged runs;
* the flags on the seen families, from a re-run of `s28` with a flag column. Any flag on a seen family is a false positive. The U-notch is expected to be flagged on all 45 driver-0.5 runs and on none at 0.25;
* the scan time.

**If it passes,** dec. 7's band ("−5 … +6 % on the stressbench families") appears on unflagged deep-probe cards. **If it fails,** nothing is tuned against it; the result is reported here, and work stops for Stefan's decision.

**Build order.**

1. Core `thingap.rs`, plus a segment query on `WindingBvh`. Unit tests: slot, small hole, round groove, fillet, two bodies, flipped facets.
2. Bench:
   * the tilted mesher and its 0° check;
   * the V-notch profile and STEP;
   * the reference;
   * the bodies check;
   * the flag column in `s28`.
3. Wasm, worker, store, card and notice; smoke-wasm.
4. Validation per §28.7 → `docs/stressbench-results.md` §16, with the outcome written back here.

### 28.8 Flag validation outcome (2026-10-06): PASS

Run as pre-registered in §28.7 (`stressbench s28 --fam vnotch`; details in [docs/stressbench-results.md](docs/stressbench-results.md) §16).

* **Reference checks.** The tilted mesher at 0° reproduces the U-notch reference to the printed digit. V-notch reference, von Mises: LC1 / LC2 / LC3 = 25.887 / 705.387 / 34.355 MPa, GCI ≤ 0.024 %. The STEP volume is −0.13 % against the exact value.
* **Held-out V-notch.** The flags fell exactly as predicted from geometry: 45 of 45 at driver 0.5, 0 of 45 at 0.3.
  * **Rule 1:** the 45 unflagged runs read −3.6 … +0.8 %, none outside the band. **Pass.**
  * **Rule 2:** the pin in the bore gives 779.1 mm² between bodies and 0 in a body. **Pass.**
* **Reported, not graded.** The flagged runs read −5.6 … +0.4 %, so 43 of 45 would have passed. On this 20° V every flagged site is open (not bridged), so the flag is conservative here. Scan cost: 0.02–0.03 s native per run; 67 ms in single-threaded wasm on the smoke bar.
* **Implementation note, made before any held-out run.** Dec. 14's k² split was replaced by rows along the triangle's two short edges at ≤ h. The spacing is the same, without the quadratic count on sliver facets.
* **Consequence (as pre-registered).** Dec. 7's band shows on unflagged deep-probe cards. It is restricted to readings made the way the validation made them: resolved, cut faces agreeing, and read on re-tessellated faces or facets already finer than the box.
* **Seen families with the flag column (results §16.4):**
  * shafts, hook, T12 and groove: 0 of 210 runs flagged;
  * U-notch: 45 of 45 flagged at driver 0.5, which includes all 31 of its failures; 0 of 45 at 0.25.
  * Across both tests, 300 runs are unflagged and none reads outside −5 … +6 %.

**stressbench log (2026-10-06).** §28.6 thin-gap flag built (display only) and validated: the held-out V-notch passes both rules; the result-legend switches "material stress" and "surface recovery" were removed at Stefan's request. `docs/stressbench-results.md` §16.

## 29. Surface shell on STL imports — conditioned elements and a quality gate (pre-registered and run 2026-10-07: no gate exists, see §29.5)

**Why.** The §27.6 surface shell is the only reading that computes stress *on* the outer surface at print resolution: the viewport "Surface" chip (§27.6b) and the refine card's Surface/Both methods. Measured 2–3× closer than the painted cell field at h ≈ 0.5 (roundbar fillet −5 … −11 % against −19 … −36 %). It is gated to STEP imports (§27.6 dec. B) because the triangles ARE the element mesh, and an STL's quality is unknown. Most users bring STLs, so the reading is unavailable to them.

The question (Stefan, 2026-10-07): can an STL be **conditioned** into an acceptable element mesh, and can a **measured quality gate** replace "STEP only"? It is answered by a benchmark before any app change.

**Facts this plan builds on (checked 2026-10-07):**
- **Normal.** The shell already uses each triangle's OWN plane for the depth direction and the σ·n = 0 closure (`surfshell.rs`, `shell_stress`), on STEP too. meshStep's triangles are flat facets as well. A smoothed vertex normal is *not* an option: a constant-strain element only knows the in-plane strain, and closing on a tilted plane needs ∂u/∂n, the noisy component the shell exists to discard. The normal error is therefore bounded by the faceting angle θ: at most θ/2.
- **Shape.** The STL working mesh is a 1→4 barycentric split to diag/60 (`subdivided_with_parents`). That keeps every sliver a sliver. STEP gets longest-edge bisection with an aspect cap of 2.5 (`capped_edges`). The shell drops elements above aspect 20 (`MAX_ASPECT`). Its honest size window is edge/h ≈ 0.2–2.5 (§27.6 dec. G).
- **Jacobian.** Constant per linear triangle (2·area), so it only detects degeneracy. It is not a quality signal here.
- **Global solve.** STL and STEP agree. The hook with identical loads, `stressbench s28stl`: deep probe and box cells within ≈ 1 % between imports at six hot spots. Facet sag at print h is far below a cell: a 1 mm fillet at 15° sags ≈ 0.009 mm.

### 29.1 Decisions

| # | Topic | Decision |
|---|-------|----------|
| 1 | Scope | The §27.6 shell only: the whole-model chip and the refine card's **Surface** method. **Both** is excluded, because an h/4 box puts the shell in its known overshoot range (§27.6). An optional, report-only arm runs the §28 deep probe on the same conditioned surface (dec. 8). |
| 2 | Normal | The facet's own normal, unchanged. Vertex-normal variants are not run (see above). |
| 3 | Conditioning | A **shell-only element mesh**: longest-edge bisection with aspect cap 2.5 and a target edge of 1·h (floor h/4), `capped_edges` semantics. It is applied to the triangles the shell reads: the whole surface for the chip, the box region for the card. Each child inherits its parent's BC membership and patch. **The working mesh, voxelization and solve are untouched**, so regbench and the STL/3MF paths stay byte-identical (§18 dec. 3). |
| 4 | Quality metrics | Computed over the elements the reading is taken from (scored, after conditioning). **Q1** fraction with edge/h in [0.2, 2.5]. **Q2** aspect distribution, the shell's own `emax²/((4/√3)·A)`. **Q3** facet angle θ between edge-adjacent elements whose dihedral is under the 30° crease (`CREASE_COS`), i.e. smooth regions only; θ/2 bounds the normal error. **Q4** sag/h ≈ L·θ/(8h) on those edges. **Q5** mesh defects: open and non-manifold edges. All are reported per run, whether or not they enter the gate. |
| 5 | Gate | Thresholds on Q1–Q5 are **fitted on the seen set (stage A) and frozen in §29.3 with a commit BEFORE stage B runs.** The gate is a per-reading predicate ("this region's elements are fit to read"), not a per-file one. A part can be readable at its fillet and not at a coarse boss. |
| 6 | Baseline | The **STEP shell** (meshStep auto tessellation, today's gated path) at the same part, load case, h and placement. "No worse than what ships" is the bar. Error against the reference is reported for both. |
| 7 | BCs on STL arms | STL-like variants are produced from the STEP, so the bench knows their CAD faces. It uses them **only** to place loads and supports and to define the scored scope. The arm under test never sees them; it gets 10° patches like the app. Real exporter STLs get faces by proximity to the STEP (`s28stl::faces_by_proximity`). |
| 8 | Deep-probe arm (report only) | §28 deep probe on raw STL, on the conditioned STL as the box surface, and on STEP. It feeds the open hook-STL observation (A1eq 12.67 MPa where cells read 20.30 and Ansys 19.8; Stefan's project file still to come). It is not part of the pass rule. |
| 9 | Sliced arm (**added 2026-10-07, before any run**; Stefan's decision) | Found while building step 1: dec. 3's bisection **cannot remove slivers**. Longest-edge bisection never improves a triangle's smallest angle (Rivara). A needle keeps its apex angle down to the h/4 floor, and a right-triangle sliver, i.e. half of a long quad split on its diagonal (what CAD exports put on cylinders and extrusions), reproduces itself at every level. Measured on a 60 × 1.3 mm strip at h 0.5: median shell aspect 5.1, p95 40, 11 % of elements above `MAX_ASPECT`, 40 % of the area at aspect ≤ 3 (`bisection_keeps_the_smallest_angle`). Stefan: **keep dec. 3 graded** (P1 and the gate stay on it), and **add a reported arm** `surfshell::condition_sliced`. Each facet is cut by lines perpendicular to its longest edge, spaced at the local facet height clamped to [h/4, h]. Each line is divided at about that spacing (never over h), a steep stretch of facet boundary between two lines is divided in proportion to its slope, and neighbouring lines are joined on the shorter diagonal. A facet already within h and aspect 2.5, or under h/4, passes through. On the same strip it gives median aspect 1.76 and 99.9 % of the area at aspect ≤ 3; only acute tips under 0.27 h stay thin (`slicing_removes_slivers`, `conditioners_tile_random_facets`). It shares the conditioned arm's solve, BCs, scope, readers and Q1–Q5, and the frozen gate is evaluated on it for information. It is **not** in the deep-probe arm. |

**Implementation notes, fixed before any run (2026-10-07):**

1. **What is conditioned.** Both conditioners start from the **imported triangles** (`mesh_orig`), not the STL working mesh. The 1→4 barycentric split divides a sliver's short edge by the same n as its long one, so conditioning after it would start from needles n times thinner. `Model::from_import` avoids that split on STEP for the same reason.
2. **Where Q1–Q5 are measured.** Q1 and Q2 are measured on the elements the reading is taken from. Q3–Q5 are measured on the **imported facets under them**. Every arm's element mesh is bisected (`capped_edges` on STEP, barycentric on STL, both conditioners), so it carries T-junctions that would read as open edges and hide folds. Bisection never changes the geometry, and adjacency is taken over the whole import, so a region's own boundary is not an open edge. `surfshell::mesh_quality_in(tris, keep, h)`.
3. **Metric definitions.**
   * **Q1:** the element's longest edge over h.
   * **Q3:** fold angles over the manifold edges whose dihedral is under the crease, with the same comparison `smooth_to_corners` makes; folds under 0.1° (coplanar) are left out. Reported: p95 and max.
   * **Q4:** L·θ/(8h), with L the two facets' mean height over the shared edge (2A/e), i.e. the facet width across the fold. It reproduces the polygonal cylinder's exact sagitta within 1 %.
   * **Q5:** edges with one incident facet (open) or more than two (non-manifold).
4. **The gate's fit, declared before stage A.**
   * **Statistics:** one per metric: 1 − Q1, aspect p99 (Q2), θ max (Q3), sag/h max (Q4), open + non-manifold edges (Q5).
   * **Gate form:** accept when every statistic is at or under its threshold.
   * **Pass:** a seen reading passes when both its max and its 99.9th percentile are within ±3.0 points of T0.
   * **Search:** exhaustive over thresholds at the observed values (plus "off").
   * **Rule:** maximize the accepted passing readings with **no failing reading accepted**. Then tighten every threshold to the worst value among the accepted readings, which leaves the seen partition unchanged and is the conservative end.
5. **"No max edge"** is `maxEdge` 1000 mm. meshStep's own docs describe a CAD export doing the same; `Infinity` would break its `maxEdge/40` floors.
6. **Round cantilever.**
   * **Geometry and load:** Ø10 × 60 mm, clamped at x = 0, pure bending (a moment on the x = 60 cap), so σ₁ = 4M/(πR³) along the whole band.
   * **Scope:** the cylinder band x ∈ (18, 39).
   * **T0:** 72 divisions × 0.5 mm stations. That is meshStep auto's own choice for this bar: chord tolerance 0.005 mm gives 5.1°, and max edge 0.5.
   * **S5 / S15 / S30:** 72 / 24 / 12 divisions, each one full-length strip (no max edge).
   * **SC:** coincides with S15 on this bar (15° binds at 24 divisions), so it is not run separately.
7. **Readings.** A reading is (part, load case, h, placement, variant, reader). P1 is graded on all three readers and both statistics:
   * **chip:** flat shell, max and 99.9th percentile over the scope elements that are not masked (BC triangles plus the §20 exclusion), as `surface_field` masks;
   * **chipS:** the same over the smoothed corners;
   * **card:** §27.6's Surface method. Elements whose box reaches the §27 box (refine 4, ±8) are scored by `scored_tris` (no cut faces, the BC exclusion); the 99.9th percentile follows the card's index rule.

   Each reading's gate is evaluated on its own region: the chip's scope, or the card's box. A reading where T0 reads nothing is reported and left out; one where the arm reads nothing and T0 does fails.
8. **Click and solves.** Each solve clicks its own painted max over the scope. Raw, conditioned and sliced share the STL solve and its click; T0 has its own. In stage B, the offset placements put every arm's grid origin at the STEP's lower bound − d·h, so the STL and STEP grids coincide.
9. **Field kinds and references.**
   * σ₁ for the cantilever (closed form) and the shafts (§10.6 axisymmetric references).
   * von Mises for the hook (Ansys extrapolated 11.556 MPa, throat-wall scope), the groove and the notches (§13 / §28 axisymmetric references, levels 0–3).
10. **Deep-probe arm.**
    * **STEP:** its working mesh with CAD faces, not re-tessellated, as in `s28stl`.
    * **Raw STL:** the STL working mesh with 10° patches.
    * **Conditioned (dec. 3):** that mesh, with patches and BCs inherited.

    Each reports A1eq's deepest value at the same click rule.

### 29.2 Benchmark (pre-registered 2026-10-07)

**Command.** `stressbench s29`; outputs `docs/stressbench-out/s29_*.md` and results `docs/stressbench-results.md` §17.

**Seen set (stage A; fits the gate):**
- Round cantilever: synthetic revolve; facet angle set by the division count (72 / 24 / 12 = 5° / 15° / 30°); closed-form σ = M·y/I.
- Roundbar fillet, `roundbarwithstep.step`: verification-manual §7.12 Ansys, LC1–3.
- T8 shaft fillets r 0.5 / 1 / 2: E0.1 references.
- Grooved shaft, `shaftWithGroove.step`: axisymmetric reference, three load cases.
- Hook, `CNCKTestHook.step`: Ansys extrapolated 11.556 MPa von Mises on the throat wall.

**Held-out (stage B; gate frozen first):**
- U-notch (`unotchShaft.step`) and V-notch (`vnotch.step`), with their §28 axisymmetric references. The shell has never been run on them.
- **Real-exporter STLs:** `hook5 v3.stl` (Ansys SpaceClaim export) plus default exports of two or three reference parts from Stefan's CAD. Their tessellations are new even where the geometry is seen. **Fixed 2026-10-07, before any run** (Stefan's exports in `testparts/`, all closed and manifold, in the STEP's frame):
  * the 0.5 mm groove at three export settings: `roudnbarwithnotchcoarse.stl` (410 triangles), `roundbarwithnotch_medium.stl` (1 396) and `roundBarWithNotch.stl` (21 600). T0 is `shaftWithGroove.step`; `testparts/roundBarwithNotch.step` is the same file but for its timestamp. Three load cases, as the groove.
  * the hook at two settings: `CNCKTestHook_coarse.stl` (1 006) and `CNCKTestHook_fine.stl` (4 168). T0 is the repo's `CNCKTestHook.step`, whose entity ids the bench binds; the STLs share its frame. The Ansys load case, as the hook.
  * **a new part:** `shaftWithGroove (1).stl` (12 096) with its STEP. It is Ø12 × 50 with a U-notch at x = 25: 0.4 mm wide, 2 mm deep, root radius 0.2. Fixed at x = 0, the U-notch's three load cases on x = 50. The reference is the axisymmetric ladder (`UNotch { r 6, rg 0.2, depth 2 }`), and faces are found by geometry. The slot is 0.8 / 1.6 cells wide at h 0.5 / 0.25, so the global model bridges it (§28.6). P1 is relative to T0, which reads the same field, so the run still counts.

  Every real export is read at both h and all three placements, against T0.

**Tessellation variants per STEP** (`scripts/stressbench/tess-variants.mjs`, cached under `target/s29/geom`):
- **T0:** meshStep auto, the STEP arm.
- **S5, S15, S30:** normalDeviation 5° / 15° / 30°, no max edge, surfaceDeviation 0.01 mm.
- **SC:** "CAD default": normalDeviation 15°, surfaceDeviation 0.1 mm, no max edge, giving long slivers on developable faces.

**Arms per variant:**
- **raw:** the app's STL working mesh, i.e. barycentric split to diag/60 and 10° patches.
- **conditioned:** dec. 3.
- **sliced:** dec. 9 (added before any run). Reported, not graded.
- **T0:** the baseline.

**Resolution:** h 0.5 and 0.25 at the app grid. Stage B adds the offsets (0.5, 0, 0)·h and (0.25, 0.25, 0.25)·h.

**Readers:**
- Chip: shell max and 99.9th percentile over the scored scope, as on the card; smoothed shellS as with the chip's smooth toggle.
- Card: Surface method in a §27 box (refine 4, ±8) clicked at the painted max.

**Pass rule (stage B):**
- **P1.** On every held-out run the frozen gate **accepts**, the conditioned STL shell reads within **±3.0 points** of the T0 shell, for both the max and the 99.9th percentile.
- **P2.** No failure is tuned against. If P1 fails, the result is reported in §17 and work stops for Stefan's decision, as after §13 and §28.5.

**Reported, not graded:**
- The gate's acceptance rate per variant and on the real exports. If it rejects every realistic export, the feature is useless whatever P1 says, and that is Stefan's call.
- The raw arm, expected to fail on slivers: it shows why conditioning is needed.
- The deep-probe arm.

### 29.3 Gate thresholds: fitted on stage A and frozen (2026-10-07). The fit accepts nothing.

**Stage A** (`stressbench s29 --stage A`; tables in [docs/stressbench-out/s29_seen.md](docs/stressbench-out/s29_seen.md)).

* **Parts:** five seen parts: the round cantilever, the T7 fillet, T8 r 0.5 / 1 / 2, the groove and the hook.
* **Runs:** h 0.5 and 0.25 at the app grid; variants S5 / S15 / S30 / SC (the cantilever has no SC).
* **Readers:** chip, chipS and card, giving 330 graded readings per arm.

| arm | within ±3.0 points of T0, max and 99.9th | worst Δ max |
|---|---|---|
| raw (the STL working mesh) | 110 of 330; 18 read nothing (the cantilever's strips, all above `MAX_ASPECT`) | +26.2 |
| **cond** (dec. 3, graded) | **64 of 330** | +95.7 |
| sliced (dec. 9, reported) | 55 of 330 | +29.8 |

**The fit (implementation note 4) returns the empty gate.**
* Every one of the 64 passing cond readings has a failing reading at or below it on all five statistics. This was checked exactly, not only on the search grid. So no thresholds on 1 − Q1, aspect p99, θ max, sag/h max and open + non-manifold accept a passing seen reading without also accepting a failing one.
* Example: T7 LC1, h 0.5, S15, chip. It fails at −14.2 points, yet its statistics are as clean as any pass: Q1 = 1, aspect p99 3.0, θ max 15.4°, sag/h 0.07, no defects.

**Frozen: `s29::GATE = [−∞; 5]`, accept nothing.**
* Stage B cannot accept a reading. P1 is therefore **vacuous** there, and the acceptance rate is 0 % by construction.
* Stage B still runs as pre-registered, for the reported numbers.

**Why, measured after the fit and not used by it** (exploratory; `s29_seen_decomp.md`).

Each Δ splits into two shares:
* the **solve's** share, T0x − T0: T0's own elements read on the STL solve's field, against T0's own reading;
* the **element mesh's** share, arm − T0x: an arm's elements against T0's elements on that same field.

| share (points of the reference, chip and card max; median per part and variant) | medians | within ±3 |
|---|---|---|
| solve, T0x − T0 | −1.0 … +1.9 on S5 / S15 / S30, except the groove's S30 (−7.8) and the 30° cantilever (+12.5); SC +2.7 … +17.1 | 145 of 220 |
| element mesh, raw − T0x | −6.7 … +15.5 | 96 of 208 |
| element mesh, cond − T0x | −3.0 … **+65.1** (T8 r 0.5 S5) | **60 of 220** |
| element mesh, sliced − T0x | −2.5 … +26.4 | 54 of 220 |

* **The element mesh at the hot spot dominates, in both directions.** It does not vary monotonically with anything Q1–Q5 measures. Medians over the non-synthetic parts:
  * **At h 0.5,** S15 and S30 read 5 … 10 points *below* T0's elements, the same in all three arms. At a 1 mm fillet the 15–30° STL facets are already under h, so every conditioner passes them through unchanged: the facets themselves are the elements, and they read the peak lower.
  * **At h 0.25,** splitting those facets reads *higher*: sliced +14 … +16 on S5 / S15 / S30, cond +3 … +20, raw −1 … +5.
  * The slivers dec. 3 leaves add noise on top: cond S5 at h 0.25 reads +19.6, with 0 of 26 within ±3.
* **It is not a size offset against T0.** In the scored regions T0's own elements are the smallest: median region max edge 0.56 h at h 0.5, against 0.76–0.87 h for the arms.
* **The solve** contributes little, except where the facets are coarse:
  * SC at a fillet voxelizes differently, +12 … +30;
  * the 30° cantilever is a 12-gon prism, whose own bending stress is about 13 % above the round bar's.
* **The obstacle is not a recognisable bad STL.** At a concentration, the shell's peak is **not invariant to the element mesh at the ±3-point level**, even for well-shaped elements on an identical field. T0 is one tessellation among several that read differently, and Q1–Q5 cannot tell them apart because all of them are "good" meshes.

**Determinism.** A rerun reproduces every pre-registered reading. 17 of 1 074 rows differ in the 6th–7th significant digit (the hook at h 0.25, at most 0.0003 points); no pass flag or gate statistic moves.

Committed before any stage-B run: **`17d2889`** (gate and §29.3). The amendment, core and bench were committed in `84c9aa1`, the pre-registration in `7839f56`.

### 29.4 Build order

1. **Core:** `surfshell::condition(tris, h) -> (tris, parent)`, and `surfshell::mesh_quality(tris, h) -> MeshQuality` (Q1–Q5). Unit tests: a sliver is split to aspect ≤ 2.5; a planar patch keeps its area exactly; Q3/Q4 on a known polygonal cylinder; open and non-manifold counts on a cut mesh. No change to `shell_stress`. **Built 2026-10-07**, plus `mesh_quality_in` (a kept region, adjacency from the whole mesh) and dec. 9's `condition_sliced`. "Split to aspect ≤ 2.5" holds in `capped_edges`' own terms (edge ratio, or under the h/4 floor); `bisection_keeps_the_smallest_angle` pins what that leaves. Both conditioners tile 3 000 random facets (area, plane, winding). `regbench --check` +0.000 %.
2. **Bench:** `stressbench s29` per §29.2. Reuse `readers.rs` "shell" / "shellS", `s28stl.rs` (face mapping, STL working mesh) and the §28 reference loaders. **Built 2026-10-07** (`stressbench/s29.rs`, `--stage A|B`, `--no-deep`). It was committed with dec. 9 and the implementation notes before any run. Readings go to `target/s29/<out>.tsv`.
3. **Stage A** on the seen set. Fit the gate, write §29.3, commit. **Done** (`17d2889`): the fit accepts nothing.
4. **Stage B** on the held-out set. Write `docs/stressbench-results.md` §17 and §29.5 here. **Done** (§29.5).
5. **Stop for Stefan's decision.** ← here.
6. **Only if approved, app integration (M3):** the shell reads the conditioned mesh; the STEP-only predicate (`surfaceRefinable`, `surfaceResultBlockedReason` in `web/src/store.ts`) becomes the gate, evaluated in wasm per reading and with a reason string. Overlay mapping from conditioned elements to drawn triangles is decided then. Guards: `regbench --check` at +0.000 %, smoke-wasm gains the STL shell contract, and `node scripts/preflight.mjs` green after `npm run wasm`.

### 29.5 Outcome (2026-10-07): no gate exists; P1 is vacuous. STOP.

Run as pre-registered (`stressbench s29 --stage A` and `--stage B`). Details are in [docs/stressbench-results.md](docs/stressbench-results.md) §17.

* **Stage A (seen, 330 graded readings per arm), within ±3.0 points of T0:**
  * raw: 110;
  * cond (dec. 3): 64;
  * sliced (dec. 9): 55.

  The pre-declared fit finds **no** thresholds on Q1–Q5 that accept a passing reading without a failing one: every pass has a failure at or below it on all five statistics. Frozen gate: accept nothing (§29.3).
* **Stage B (held out: U-notch, V-notch and seven real exports, both h, three placements; 702 graded readings per arm):**
  * **P1 is vacuous.** The gate accepts 0 of 702 readings, so the acceptance rate is 0 % on every variant and every real export.
  * Without a gate, within ±3 of T0: raw 237, cond 131, sliced 136.
  * cond reads far above T0 on the real exports: median +4.6 (`hook5 v3.stl`) … +65.5 points (the groove's fine export), up to +202.
* **Why** (exploratory decomposition, after the fit and not used by it). T0's own elements were read on each STL solve's field.
  * The **solve** share is small except on coarse facets: within ±3 on 145 of 220 seen pairs.
  * The **element-mesh** share is not small: cond within ±3 on 60 of 220, sliced on 54.
  * On one identical displacement field, well-shaped element meshes of the same surface read a concentration 5 … 65 points apart, in both directions. It is not a size offset (T0's elements are the smallest), and not something Q1–Q5 can see, because every one of these meshes is "good".
  * T0 is one of those meshes, not a reference.
  * A grid origin shared between the STL and STEP solves does not shrink the solve share either.
* **Reported, not graded:**
  * **The raw STL working mesh** is the arm closest to T0: 34 % within ±3 held out, against 19 % for each conditioner. Conditioning makes the STL reading worse.
  * **The deep probe** on `hook5 v3.stl` reads the throat wall within about a point of STEP at every h and placement. The open hook-STL under-read does not reproduce with the bench's click rule; it needs Stefan's project file. On coarse STL facets the probe scatters −33 … +27 % on the raw working mesh the app uses (−33 … +46 % with dec. 3 conditioning): §28 dec. 10's facet note, measured, in both directions.

**Consequence (as pre-registered):** the feature is useless whatever P1 says, and that is Stefan's call. Step 6 is not started; `web/` and `filasim-wasm` are untouched. The core additions (`condition`, `condition_sliced`, `mesh_quality_in`) are additive and unused outside the bench.

**Decision (Stefan, 2026-10-07): step 6 is not built.** The surface shell stays STEP-only, and the app instead tells users that STEP is recommended for stress analysis:
* the Model step's subtitle says so before a file is chosen. It is always visible, because the app boots with the sample part. The drop hint and the empty-viewport drop card say it too;
* after an STL/3MF import, the Model step shows a note: the Surface stress reading needs the exact CAD surface, and Local refinement is only validated on it;
* the Surface buttons' blocked reason now gives §29's reason (the reading depends on how the file was triangulated, and no check of the triangles can tell when it is right) and points to STEP;
* the deep probe's facet note on a mesh file replaces §28 dec. 10's "can over-read" with the measured spread (−33 … +27 % on coarse facets) and the same pointer. STEP imports keep dec. 10's wording.

**stressbench log (2026-10-07).** §29 run as pre-registered, with the sliced arm added before any run at Stefan's decision. No Q1–Q5 gate separates good from bad STL shell readings on the seen set; the frozen gate accepts nothing, and P1 is vacuous on the held-out set. `docs/stressbench-results.md` §17. STOP.

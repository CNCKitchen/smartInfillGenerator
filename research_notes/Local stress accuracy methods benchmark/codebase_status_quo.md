# InFEAll / filaSim — status quo of the FEA pipeline for LOCAL SURFACE STRESS accuracy

Compiled 2026-10-04 from the repository at `C:\Users\stefa\Desktop\Coding\smartInfillGenerator`
(Rust crates `crates/filasim-core`, `crates/filasim-wasm`, web app `web/`) and the separate
`C:\Users\stefa\Desktop\Coding\meshStep` repo. Read-only survey; no files in either repo were
modified. All paths below are repo-relative unless stated; `file:LINE` references were taken
from the working tree on this date (uncommitted edits exist in `surfshell.rs`, the three
surface tests, `filasim-wasm/src/lib.rs`, `smoke-wasm.mjs` and several `web/src` files — see
`git status` — so line numbers may drift by a few lines).

Primary written sources, in the order they were read: `DESIGN.md` §27 (L1929–2455),
`docs/theory-manual.md`, `docs/verification-manual.md`, `docs/feature-resolution-and-submodeling.md`,
then the core sources and tests listed per section.

---

## 1. Status quo mesh & element

### 1.1 Mesh = uniform axis-aligned voxel grid, no body fitting

- `VoxelGrid { nx, ny, nz, h: f64, origin: [f64;3], scale: Vec<f32> }`
  (`crates/filasim-core/src/voxel.rs:13-26`). ONE f32 per cell (`scale` = occupancy in [0,1],
  0 = void); index `(cz*ny + cy)*nx + cx`. Cubic cells of edge `h` (mm). No tet meshing, no
  mesh-quality metrics, no node coordinates stored anywhere — node positions are implied by
  `origin + i*h` (theory-manual §6.1 L365-370).
- `VoxelGrid::voxelize(mesh, h)` (`voxel.rs:58`): grid sized to the mesh bbox (ceil), centred
  in x/y, **z-origin snapped to the part's bottom face** (first row sits flush on the build
  plate — relevant trap for submodel boxes, §5 below). `voxelize_in_box(mesh, h, lo, hi)`
  (`voxel.rs:~92`) is the §27 sub-box variant: same kernel, only extent differs, counts
  ROUNDED not ceiled so a nesting box stays exact.
- Inside test: generalized winding number (Barill dipole BVH, `bvh.rs`), `|w| ≥ 0.5` ⇒ inside;
  robust to soup/holes/inverted normals (theory §6.2).
- **Cut-cell (Finite-Cell / ersatz) occupancy** (`voxel.rs` `voxelize_extent`, theory §4.5
  L242-258, §6.3): boundary cells (centre disagrees with any of 6 neighbours) are 3×3×3 = 27
  supersampled winding tests; `occ = inside/27`; a cell is SOLID iff `occ ≥ BOUNDARY_FLOOR =
  0.15` (const inside `voxelize_extent`, ≈`voxel.rs:128`). This INCLUDES centre-outside cells the
  surface cuts (inflation) and DROPS sub-floor slivers. Interior cells are exactly 1.0.
  Stiffness, mass, infill weights, element-density plot and hull display all scale by
  occupancy. Convention chosen by the 8-case `tests/meshbench.rs` ("inflate-derate + 0.15
  floor"): volume bias ≈ 0, phase wobble CoV 0.009 %, fillet Kt within ~1–3 % on RAW cell
  stress where binary conventions over-read 12–28 % (verification-manual §4 L158-184).
- Resolution presets (theory §6.4 L387-402): Preview ~100 k, Normal ~300 k (default), Fine
  ~1 M active cells, Custom `h`. `pick_voxel_size` (`voxel.rs:~291`) sizes `h` from the solid
  volume, optionally snaps `h = wall/k`; **`HARD_CAP_CELLS = 4_000_000`** (total grid incl.
  void). UI warns when a feature spans < 3 cells. In production **`h` is set by the print
  (line width / layer height), not by stress accuracy** — e.g. the §27 problem statement
  (DESIGN L1931-1935): 1–2 cells per fillet radius ⇒ peak σ₁ 25–47 % low.
- Display/analysis triangle mesh: STL/3MF/STEP soup `TriMesh { tris: Vec<[f32;9]> }`
  (`mesh.rs:9`); on import it is refined so edges ≤ bbox-diag/60, capped at 160 000 triangles
  (`filasim-wasm/src/lib.rs:1072-1081`, `mesh.rs` `capped_edges` L136 / `subdivided_with_parents`
  L52). This refinement is NON-conforming (T-junctions). STEP meshes arrive pre-tessellated from
  meshStep via `Model::from_mesh(positions, indices, face_of_tri, solid_of_tri, name)`
  (`lib.rs:1157`).
- Active nodes: a node is active iff it touches ≥ 1 solid cell (`solve::active_nodes`,
  `solve.rs:146`); inactive DOFs are masked (kept zero). Grid is PADDED per axis so each axis
  halves `k` times (`pad_for_levels`, `solve.rs:113`; padding is void on the high side).
  Live-set fact: on a 3DBenchy only **18 %** of padded nodes are live, flat plate ~25 %
  (`mg.rs` `build_live`, memory `solver-perf-2026-07`).

### 1.2 Element = ONE fully-integrated trilinear HEX8, scaled per cell

- Single element type: 8-node isoparametric hex, 3 DOF/node, 24 DOF/element (≈ ANSYS SOLID185 /
  Abaqus C3D8), **full 2×2×2 Gauss**, no reduced integration, no hourglass control, no
  incompatible/EAS modes (theory §5.1-5.2 L312-340). Node order `NODE_SIGNS`/`NODE_OFFSETS`
  (`fem.rs:10-32`), `ke_hex(e, nu, h)` (`fem.rs:37`), `ke_hex_aniso(e, nu, [hx,hy,hz])` (L48, brick
  for semicoarsened levels), `ke_hex_c(c6x6, hv)` (L71, arbitrary material tensor — used by the
  transverse-isotropic infill overlay, DESIGN §22).
- Because all cells are identical cubes, `J = (h/2)·I`, `|J|·w = (h/2)³`, and **KE scales
  linearly with `h`** (theory §5.2) — this is what multigrid rediscretization exploits.
- Shear locking: fully-integrated HEX8 is over-stiff in bending on coarse meshes; the engine
  relies on refinement (FE/Timoshenko 0.984 → 0.991 → 0.993 at 8/16/32 cells; rule ≥ 4–6 cells
  across a bending member) (theory §5.3 L342-361). First-order stress accuracy, staircase
  boundary, singularities don't converge (ibid.).

### 1.3 Per-cell stiffness = scalar `eps` × canonical KE (the "one-KE fast path")

- `eps[c] = occupancy × material_factor` (`eps.rs`): `grid_eps` (`eps.rs:20`) = `EMIN_REL +
  (1−EMIN_REL)·occ` with `EMIN_REL = 1e-6` (L17); `build_eps` (L37) = `occ·(f + (1−f)·e_infill)`
  where `e_infill = coeff·x^exponent` capped at 1 (Gibson–Ashby); `build_eps_ti` (L76) splits
  into solid and infill shares for the two-tensor TI kernel. `material_factor(grid, eps)`
  (`eps.rs:246`, re-exported as `stress::material_factor`) divides occupancy back out for
  stress display.
- With a TI overlay (`mg.rs` `TiOverlay` L80-100) a cell is `eps·KE_solid + ti.eps·KE_infill`
  — two scalars × two canonical matrices, still no per-cell matrix.
- DESIGN.md:111 records the deliberate rejection of body-fitted/snapped boundary nodes:
  "legitimate isoparametric FEM but it breaks the one-KE-scaled matrix-free/SIMD fast path for
  boundary cells and needs heavy element-quality guards; revisit only if surface SF noise still
  bites after recovery." §27.5 (DESIGN L2089-2096) repeats it for conforming submodeling.

---

## 2. Stiffness / matvec / MG assumptions any mesh change must respect

### 2.1 Operator and matvec (`mg.rs`)

- Matrix-free `y = K x`: loop over active cells, gather 24 DOFs, `yl = eps[c] · KE · xl`,
  scatter-add (`apply_cell`/`apply_cell64`, `mg.rs:~760-830, 976-1030`). Two precisions: f32
  `apply` (L819, smoother/V-cycle) and f64 `apply64`/`apply64_eps` (L1032/1042, outer CG,
  takes the EXACT eps). Inner 24×24 kernel is column-axpy on x86 and row-dot on wasm32
  (`KERNEL_COLUMN`, L55-62; measured 1.53× / 1.26× respectively — "re-measure BOTH targets
  before changing").
- Race-free scatter: cells grouped into z-slabs, two-phase (even/odd slabs) parallel sweep
  (`slabs`, `build_slabs` L~470-510). Depends only on the void set.
- Exact cut-cell element matrices CAN be attached (`Level::set_cut`, `mg.rs:967`;
  `MgSolver::set_cut` L1632; `SolverCache::set_cut` `solve.rs:428`) — **finest level only**, the
  coarse levels keep the `occ·KE` ersatz, outer CG stays exact. Measured verdict: correct but
  no user-visible gain (§5.3 below).
- Penalty springs `(node, dir, k)` and rank-6 rigid couplings are post-passes after the hex
  scatter (`springs`, `rigid` fields, L160-170); rigid is finest-level only (MG pass-through).

### 2.2 Multigrid hierarchy (`mg.rs`, theory §8.3 L595-613)

- **Rediscretization, not Galerkin**: coarse `eps` = child average (`eps::average_coarse_eps`),
  coarse KE re-integrated for the coarse cell size (`Level::coarsen`, `mg.rs:401-470`).
  **Semicoarsening**: each axis halved only while even and ≥ 4 cells (`splittable` L393);
  coarse cells become BRICKS whose KE is `ke_hex_aniso` (NOT a scalar multiple of the cube
  KE). `max_levels = 5` default.
- Transfer: trilinear prolongation `P`, restriction `R = Pᵀ` (`restrict` L1405+), masked at
  constrained/inactive DOFs; fine Dirichlet flags injected at coincident coarse nodes;
  springs moved to nearest coarse node.
- Smoother: Chebyshev degree `NU1 = NU2 = 3` over block-Jacobi 3×3 node blocks (`dinv`,
  symmetric-packed 6 f32/node, L151-158); interval `[λmax/8, λmax]` (`CHEB_EIG_RATIO = 8`),
  `λmax` by power iteration (8 cold / 3 warm iters) × `CHEB_LMAX_SAFETY = 1.1`. **NU1 must equal
  NU2** (asymmetric V-cycle is not SPD ⇒ CG stalls).
- Coarsest level: block-Jacobi PCG ≤ 800 iters, tol 1e-8.
- **Preconditioner contrast clamp** `PC_EPS_FLOOR = 0.20` (`mg.rs:1611`): inside the V-cycle
  only, non-void cells floored to 0.2 relative stiffness; outer CG uses exact eps
  (`MgSolver.eps_exact`, L1592-1608).
- Mixed precision is mandatory: outer CG + operator f64, V-cycle f32 (theory §8.4 L615-624;
  cancellation `K·u` ~E·u vs 10⁴× smaller load; pure-f32 caps accuracy, worsening as κ ∝ (L/h)²).
- Convergence defaults (`solve.rs:34-62`): `tol = 1e-5` rel. residual ‖r‖/‖f‖, `max_iter =
  2000` (theory table says 600; code says 2000 sized from Benchy 172/249/286 iters at
  preview/normal/fine), `max_levels = 5`, `e0 = 2400 MPa`, `nu = 0.35`. Submodel solve uses
  `SUB_TOL = 1e-8`, `SUB_MAX_ITER = 3000` (`submodel.rs:64-65`). Hitting the cap is reported,
  not fatal.
- `SolverCache` (`solve.rs:392-440`): reuses colours/masks/dinv/levels/λ estimate across
  solves when grid, (e0, nu, h), BC set and the VOID PATTERN of eps are unchanged; eps VALUE
  changes ride `update_eps`; last `u` warm-starts. **Any mesh change that varies topology
  per solve invalidates the cache.**

### 2.3 What a mesh change must preserve (derived)

1. Every cell must be addressable by `(cx,cy,cz)` with implicit node positions — there is no
   node coordinate array anywhere (`Solution.node_pos` computes `origin + i·h`, `solve.rs:251`).
2. Element stiffness must be `scalar × canonical KE` (or two scalars × two KEs). Any per-cell
   matrix (snapped nodes, tets, cut-cell exact) breaks the SIMD kernel and the memory budget:
   `cutcell.rs` measured **82 MB** of 24×24 f32 matrices at 322 k solid cells (2 304 B per
   boundary cell) and +5–30 % solve time (`cutcell.rs:60-70`).
3. The coarse operator is built by child-averaging `eps` and re-integrating a cube/brick KE —
   a non-uniform fine mesh has no defined coarse rediscretization in this code.
4. Trilinear transfer assumes 2:1 geometric nesting of nodes.
5. Dead-DOF invariant: all inactive DOFs are identically zero for the whole solve (live-set
   skip, `debug_assert!`-guarded).
6. The 8-colour/two-phase scatter needs cells that share nodes to be ≥ 2 cells apart in z
   between same-phase slabs — true only on the regular grid.
7. Memory per cell/node (estimated from `Level`/`Workspaces` fields, `mg.rs:103-200, 1518-1528`;
   not measured in docs): per cell `eps` 4 B + `slabs` 4 B (+ 4 B TI, + 4 B `grid.scale`); per
   node `dinv` 24 B + `eigvec` 12 B + `pi_t`/`pi_w` 24 B + `constrained` 3 B ≈ 63 B, plus
   Workspaces `r,z,t,t2,d` 5×12 = 60 B/node/level, plus outer-CG f64 vectors (≥ `r` at
   `mg.rs:~1823`, `u`, `b`, `p`) ≈ 72–120 B/node, plus `Solution.u` 12 B/node. Order of
   magnitude **~0.2–0.3 kB per padded node ⇒ ~250 MB at 1 M cells** (padded). Exact cut-cell
   adds 2.3 kB per boundary cell. The web `REFINE_CELL_CAP = 8_000_000` (`web/src/store.ts:292`)
   and the tests' `CELL_CAP = 12_000_000` bound sub-grids.

### 2.4 Solver performance (measured, for budgeting)

- `PHASE1_RESULTS.md`: 1.05 M cells / 3.26 M DOF solid cantilever **0.88 s** native 16 threads
  (8 MGCG iters); **4.95 s** single-thread wasm+SIMD. Voxelize 4.66 M cells 0.76 s native
  (6.1 Mcells/s), 5.06 s wasm.
- theory §8.7 L653-666 (2026-06 round, Ryzen 7 9800X3D): 1 M-cell solid 7.1 s ST wasm →
  **1.26 s** threaded (×16); 3DBenchy ~300 k cells 12.9 → **6.3 s**.
- Iteration counts: 8–9 on solids 130 k→1 M (mesh-independent); thin-shell/high-contrast parts
  170–290 iterations, **proven geometry-limited** (`mg.rs:1361-1403` negative-result list).
- Cost split (Benchy, 16 threads): ~65 % Chebyshev smoother, 12 % residual, 9 % f64 operator,
  5 % transfers, 3 % coarse solve; finest level ≈ 88 % of MG work (`mg.rs:22-27`).
- Tier-7 refinement study costs (verification §6b): `surf_kirsch_h_refinement` h = 1 → 0.125
  took **~107–111 min and ~13 GB** (four meshes × three read-backs); case 7.12 global
  h = 0.125 = 4.4 M cells; reaching 16 cells/r_f globally on the Ansys bar ≈ 35 M cells
  (feature-resolution doc §3), ~15 cells/r_f ≈ 69 M cells (`surfstress.rs:2086-2090`).

---

## 3. Stress recovery & display today

### 3.1 Cell-centre stress (`stress.rs`)

- Strain at the cell centre (superconvergent point), `dN/dx = s/(4h)` (`cell_field_cut`,
  `stress.rs:824-900`); isotropic law with per-cell `E = e0·factor`. Strain carries no `eps`.
- `FieldKind` (L19): vm, svm, sxx…szx, s1/s2/s3 (closed-form eigenvalues, `principals` L100,
  sorted by value), evm, exx…gzx. Safety factors live in `strength.rs` (`sf_from_stress` L263,
  `SF_CAP = 10` L58).
- **Material stress (default)**: `factor = material_factor(grid, eps)` = eps ÷ occupancy, so a
  cut cell reports true material stress (removes occupancy staircase stripes; theory §11.1
  L781-810). Toggle `Model::set_material_stress` (`lib.rs:1449`). SF identical either way.
- **F1 directional occupancy decoupling** (`cut_normals` L158 — outward normal from −∇occ over
  6 neighbours; `decouple_traction` L219): the traction block on the cut face keeps NO `1/occ`,
  the in-plane block keeps it. Fixes a +108 % far-field over-read on a 0.5-occupancy column cut
  ⊥ to the stress (case 7.11; error tracked `1/occ − 1` exactly). No-op at occ = 1 and a no-op
  on every stress-concentration peak measured. Shipping path: `cell_field_cut(.., Some(cut))`.

### 3.2 Nodal recovery and surface sampling (what is painted)

- `recover_nodal` (`stress.rs:249`): each node = plain mean of its ≤ 8 adjacent solid cells
  (ZZ-style); void-only nodes = NaN. Nonlinear fields (vm, SF, σ₁) are averaged **as scalars,
  not tensors** (theory §11.3 L829-845) — displayed σ₁ ≠ Tier-7's `Kt(σ₁)` (which recovers six
  components then takes principals).
- Display evaluation: trilinear interpolation of nodal values at STL vertices, weights
  renormalized over valid nodes with nearest-cell fallback; exact nodal values on the voxel
  hull (DESIGN L100-107). `kirschbench.rs:152-240` carries verbatim copies of the two app
  samplers (`sample_cell_values` nearest-cell 3-ring search, `sample_nodal_values`).
- Shipping read-back order (feature-resolution doc §6; `lib.rs:3423` `cell_values_opt`):
  `cell_field_cut(Some(cut))` → (optional) `recover_surface_material` → `recover_nodal`.

### 3.3 F3 surface recovery — computed always, painted OFF by default (since 2026-08-03)

- `recover_surface` / `recover_surface_material(grid, cells, factor)` (`stress.rs:352, 393`):
  replace every boundary cell by a degree-1 LSQ fit over "clean" cells (occ = 1 and all six
  neighbours occ = 1) within `SURFACE_PATCH_CELLS = 2` (5×5×5 box), evaluated at the SURFACE
  `(occ − ½)` cells along the cut normal, restricted to cells within `MATERIAL_STEP = 1.25×`
  of the boundary cell's stiffness share, rank-truncated per direction (`FIT_RANK_TOL = 0.20`
  cell²), inverse-variance blended against `RAW_NOISE = 0.15`.
- `surface_band(grid, raw, recovered)` (L605) → `SurfaceBand { peak (recovered), bound (raw,
  ≥ peak), band, quality, at }`; `MeshQuality` buckets `BAND_RESOLVED = 0.08`, `BAND_MARGINAL
  = 0.20` (L552-553), calibrated on `bin/kirschbench`: band < 8 % ↔ peak error +2…+4 %, 8–20 %
  ↔ −10…+5 %, > 20 % ↔ −25…−52 %. Rule: quote `bound` unless `resolved`. Exposed as
  `Model::field_uncertainty(kind)` (`lib.rs:3631`).
- Why it does not paint (V&V case 7.14, verification L537-633; `tests/printed_surface.rs`): a
  degree-1 fit cannot see curvature → reads a concentration LOW: hook bore 52.6 MPa raw vs
  **38.4 MPa recovered (−28 %)**; Kirsch 5 cells/radius −16.6 % raw → −27.4 % recovered. Sign
  rule: F3 only ever biases downward; helps where the raw peak over-reads (≥ ~15–20 cells/
  radius on Kirsch), hurts below. On the Ansys fillet it loses at EVERY mesh (−85.4 % at h = 1,
  −22.6 % at h = 0.125 vs raw −60.3 %/−18.0 %, DESIGN L2244-2250).
- Toggle: `Model::set_surface_recovery` (`lib.rs:1456`); the `sf…` criterion fields never
  take it.

### 3.4 SPR (built, measured, OFF)

- `spr.rs`: quadratic (10-term) LSQ over a 4×4×4 patch per node (`recover_nodal_spr` L174) +
  closed-form pointwise traction projection `project_traction` (L290, `Δ = r nᵀ + n rᵀ −
  (r·n) n nᵀ`, ~20 flops, makes σ·n = t̄ exact at the point). Verdict (header L45-60): SPR is a
  SHARPENING filter — cantilever 3.8 % → 4.7 % (worse), Kirsch −24 % → −22 % (axis) / −11 %
  (45°), fillet staircase peak +9/+14 % → +14/+20 % (worse). Traction residual exactly 0.
  "The remaining error is in the cell-centre stress itself." Not wired to display.

### 3.5 Measured accuracy envelope (verification §10 L706-795, condensed)

| Quantity | Demonstrated | Source |
|---|---|---|
| Patch test | < 1e-8 | 1.4 |
| Beam deflection ≥ 8 cells thick | 1.6 % → 0.7 % (8→32 cells) | 1.7 |
| Kt, RAW cell-centre, hole/fillet | ~1–3 % | 2.4, 2.6 |
| Kt, raw DISPLAYED (hole) | −16.6 % @5 c/r, −7.6 % @10, −0.8 % @20, **+4.6 % @40, non-convergent** | 7.2/7.6 |
| Kt, F3-recovered (hole) | −27.4 / −9.5 / +0.1 / +4.1 % (re-measured 2026-08-03) | 7.2/7.6 |
| Smooth free surface (round cantilever, tube) | 0.6–1.3 % thin, 1.7–3.8 % solid RMS | 7.1/7.4 |
| Far-field cut column ⊥ stress | with F1 −1.7…+6.2 %; without up to +108 % | 7.11 |
| Traction residual ‖σ·n‖/σ_ref | 0.5–2 % smooth, 5–16 % at a raiser; raw MAX flat ~11 % over 8× refinement; recovered MAX 17.1 → 6.5 % | 7.1–7.6 |
| Printed composite-beam stiffness | ~10 % | 3.1/3.2 |

Caveats in §10: "Quoting the ~1–3 % figure for what a user reads on screen overstates the
accuracy by roughly 3×"; Kt is on σ₁ not vM (~8 points on Kirsch); case 2.6 (flat-bar fillet
vs 2-D Peterson) is NOT usable as a gate (+4.9 → +14.6 % divergent raw) until a 3-D reference
exists.

---

## 4. Local refinement (§27) & surface shell (§27.6): what was built, what was measured

### 4.1 Voxel submodeling — `submodel.rs` (shipped 2026-08-02, DESIGN §27 L1929-2097)

Pipeline (`submodel::refine`, `submodel.rs:1052`): `plan` (L242; box centred on the clicked
cell, half-width `half_cells` global cells default 8, refine 2/4/8 default 4, clipped to grid,
`open: [bool;6]` per face = did the clamp hit the grid boundary) → `build_grid` (L520,
`voxelize_in_box`, refuses over `cell_cap`) → `clip_bcs` (BCs re-applied natively, surface
loads scaled by in-box area share; rigid/remote-mass boxes refused) → driver: trilinear
`sample_u` (L354; skips inactive nodes, renormalizes) of global `u` on ARTIFICIAL cut-face nodes
only (`continues_outside` four-probe test), imposed as penalty springs `k = SPRING_FACTOR(300)
· e0 · h_sub` + forces `k·u_d` → `solve_nodes` at `SUB_TOL 1e-8` → read-back identical to
global. Two runs: `SubMaterial::Inherit` (parent eps with occupancy re-applied, fallback to
densest 3×3×3 parent then fully dense) and `Rederive` (skin band rebuilt on sub grid; the
headline). Scoring (`RefineRun.score`): exclude `DRIVEN_EXCL_CELLS = 2` shell at driven faces +
`strength::bc_exclusion` (`strength.rs:408`); warn if peak within `PEAK_NEAR_FACE_CELLS = 3`.
Diagnostics (L216): `driver_slip` (max|u_sub − u_driver| / max|u_d|), `face_stress` (one-cell
shell inside driven faces vs interpolated global; `FACE_DISAGREE = 0.15` demotes to provisional),
`excluded_cells`, `scored_cells`.

Measured (DESIGN §27.3 L1999-2010, `tests/localrefine.rs`, `--ignored`, ~7 s):

| Test | Result |
|---|---|
| `shipping_path_stepped_bar_fillet` (L373): Ansys bar, h_g = 0.5, box ±8 cells, h/4, 259 k-cell box, 11 240 driven nodes | slip **1.3e-5**, cut-face agreement **13.0 %**; σ₁ fillet **−43.6 % → −20.3 %** vs Ansys 108.23 MPa (ν = 0.3; was −43.4/−22.1 at ν = 0.35). Asserts refined > 1.15× global and −35 % ≤ err ≤ +15 % |
| `printed_walls_match_a_global_fine_solve` (L497) | refinement 29.182 vs global-fine 29.814 → **−2.1 %**; walls attribution +0.3 % |
| `box_faces_keep_the_parts_own_shells_and_cut_the_rest` (L226, un-ignored 0.3 s) | 324/324 bottom cells shell, 0/324 at ceiling |
| `regbench --check` | every quality metric +0.000 % |
| `smoke-wasm.mjs` §27 block (L1646-1903) | pass; slip 2.0e-6; 22 812 shell cells excluded |

Harness results that motivated it (verification §6b, `surfstress.rs` 7.9/7.10/7.13;
feature-resolution doc §3): Kirsch ±3a box at 20 c/r driven from 5 c/r global → **−3.7 % in 21 s**
vs −3.2 % in 548 s global; driven from 10 c/r reproduces fine answer exactly (2.904 vs 2.904).
Box-size sweep (7.10): from ≥ 5 c/r driver box size barely matters (±1.25a −3.1 % … ±4a −3.7 %,
196 k cells vs 8.31 M global = 42×); from a 2.5 c/r driver (−56.1 % alone) bigger is
monotonically better (−10.0 → −5.8 %). Rule: ±1.5× feature from ≥ 5 c/r driver, ±3× below.
Ansys bar: global h = 0.25 (4 c/r_f, 1.05 M cells) −20.6…−10.9 % → submodel h = 0.0625 (16 c/r_f,
+6.2 M cells) **−9.5 … +1.2 %** across axial/bending/torsion; `sub h=0.125 from h=0.5`
reproduces global h = 0.125 to 0.2 / 1.5 / 0.0 points.

Product constraints (§27.1): as-printed + solid results only, live load step only, one at a
time, transient (no persistence), **authority over nothing** (dec. 17 — dock min-SF, export
guard, §17/§20 untouched). Drawn inside the box on the GLOBAL legend range, excluded cells
greyed, invariant `max(drawn) ≤ reported` pinned by smoke test.

### 4.2 Surface-shell read-back — `surfshell.rs` (built 2026-08-03, DESIGN §27.6 L2098-2455)

Method (`shell_stress`, `surfshell.rs:287-470`): per CAD triangle (whole original triangles
reaching into the box, never clipped fragments; slivers dropped at `MAX_ASPECT = 20`), sample
`u` with `sample_full` (refuses unless ALL 8 trilinear nodes active) at the three vertices
displaced inward by `DEPTH = (0.5 h, 1.5 h)`, form the constant-strain in-plane gradient at
each depth, linearly extrapolate ε_t to depth 0, close with **plane stress** σ·n = 0 (plane
strain would read 1.17·S) at SOLID modulus `settings.e0` (even on printed results — wall and
infill in parallel share tangential strain). `RIM_SHIFT = 1.0 h`: rigid in-plane nudge (8
directions, ¼-cell steps, nearest hit) for rim elements whose probe runs parallel to a
neighbouring face's staircase; measured 111 → 0 unread on the real import, peak unchanged
96.32 → 96.32 MPa, max shift ever used 0.25 h. `ShellQuality` (L172): tris_ok, skipped
unsupported/sliver, shifted/shift_max, edge/h min/mean/max (honest window ~0.2–2.5),
traction_residual (zero by construction). `smooth_to_corners` (L493) averages TENSORS
area-weighted per corner with a 30° crease (`CREASE_COS`). `scored_tris` (L576) drops elements
within 2 h of an OPEN face and in `bc_exclusion` cells (on a sub grid use `run.score`, never
re-derive). Whole-model variant `Model::surface_field(kind)` (`lib.rs:3713`), third viewport chip
`"surface"`; gated to STEP imports, stress/SF fields, no section plane; BC triangles masked NaN.

Measured (`tests/surfshell_validate.rs`, `--ignored`, ~8 s; E0 = 2400, **ν = 0.3**):

Round Ø10 × 60 cantilever, σxx error as % of extreme fibre (DESIGN L2145-2148):

| h (c/radius) | shell near-axis | shell off-axis | cells near-axis | cells off-axis |
|---|---|---|---|---|
| 1.0 (5) | 3.38 | 2.98 | 23.43 | 16.07 |
| 0.5 (10) | 2.40 | 2.66 | 11.51 | 10.93 |

Ansys bar LC2 bending, synthetic `revolve(240, 64)` mesh, σ₁ at fillet (L2162-2170):

| h (c/r_f) | cells (7.12) | shell max | shell 99.9th | shell 99th |
|---|---|---|---|---|
| 1.0 (1) | −60.3 % | −24.8 % | −25.9 % | −28.9 % |
| 0.5 (2) | −41.1 % | −0.4 % (zero crossing!) | −3.4 % | −16.6 % |
| 0.25 (4) | −29.4 % | +10.4 % | +7.3 % | −8.1 % |
| 0.125 (8) | −18.0 % | +18.6 % | +11.7 % | −4.0 % |

LC3 torsion shell: +19.9, +24.1, +15.9, +17.2 (no convergence).

Plate Ø10 hole 120×60×6, Howland `Kt_net = 2.573` (L2206-2210):

| c/radius | cells | shell |
|---|---|---|
| 5 | −28.3 % | −3.0 % |
| 10 | −10.2 % | +12.7 % |
| 20 | **−0.6 %** | **+18.1 %** |

Thin tube Ø20 × 2 mm: 100 % coverage at 2/4/8 cells of wall; shell 1.6–1.7 % vs cells 1.7–5.4 %.

Cell-side analogue D1/D2 (depth-extrapolated strain without triangles, `surfstress.rs`
`Recovery::NormalStrain[Projected]`, case 7.12 LC2; L2244-2250): −24.3/+14.6/+24.0/**+35.3 %**
at h = 1/0.5/0.25/0.125 — diverges upward; "the STEP gate is load-bearing" (tangent frame needs a
tessellation).

**REAL meshStep tessellation** `roundbarwithstep.step` → `roundbar.bin` (24 346 tris, 6 CAD
faces, fillet torus face = 1 985 elements) (`real_step_tessellation_vs_ansys`, L1129; DESIGN
L2282-2295):

| LC | h (c/r_f) | map on STL (shipping) | shell |
|---|---|---|---|
| axial | 1.0 (1) | −36.5 % | −21.6 % |
| bending | 1.0 | −52.4 % | −28.9 % |
| torsion | 1.0 | −34.5 % | +9.6 % |
| axial | 0.5 (2) | −24.3 % | −5.2 % |
| bending | 0.5 | −35.8 % | −11.0 % |
| torsion | 0.5 | −18.9 % | +8.7 % |
| axial | 0.25 (4) | −19.6 % | −8.1 % |
| bending | 0.25 | −24.6 % | −9.6 % |
| torsion | 0.25 | −8.0 % | +10.1 % |
| axial | 0.125 (8) | −11.7 % | +5.3 % |
| bending | 0.125 | −16.4 % | +5.0 % |
| torsion | 0.125 | **−1.3 %** | +6.6 % |

Shell better at 10 of 12 points; 2–3× closer at print resolution (h ≈ 0.5). Why the real
adaptive tessellation reads so much better than the synthetic one is **not established**
(`coarser_elements_lower_the_shell_peak`: synthetic edge/h = 1.82 → +17.8 % vs meshStep
edge/h = 2.06 → +5.0 %).

Depth sweep on the real import at h = 0.5 (L2365-2370): depths (0.5,1.5)/(1.0,2.0)/(1.5,2.5)/
(2.5,3.5) → 111 unread at every depth, fillet peak 96.32/79.45/56.38/48.85 MPa (−11.0 → −54.9 %);
extrapolation error ≈ ½·ε''·d₁·d₂.

Verdict table (DESIGN L2420-2425): smooth surface any h: cells 1.7–23 %, shell **1.6–3.4 %**
converging; concentration on a REAL import at print h: cells −19…−52 %, shell **−5…−29 %**;
refined real import: cells −1…−16 %, shell +5…+10 %; synthetic fine tessellation: cells
−0.6…−18 %, shell +13…+19 % (pessimistic bound). "A warning light at print resolution, never an
answer, never whole-model [as a replacement]"; crossover ~4–8 cells per feature. `Both` (shell
on an h/4 box) is the weakest mode on synthetic evidence.

---

## 5. Known failure modes, traps, negative results

### 5.1 Submodel traps (DESIGN L2011-2045; memory `local-refinement-design`)

0. **A box face at the analysis-grid boundary is NOT a cut.** `voxelize` snaps −z to the
   part's bottom; a global `open` flag deleted real bottom shells. Now per-face `BoxPlan.open`
   (order −x,+x,−y,+y,−z,+z) and the classifier runs on the UNPADDED box grid (MG padding =
   void on the high side ⇒ fake shell/wall band).
1. **`NodeProblem::prescribed` must NOT drive cut faces**: it rescales the convergence test by
   `‖b − K·u_lift‖`; with a lift only on the box surface the solve "converges" in ~20 iterations
   with slip 0.99. Plain ‖b‖ scale + `SUB_TOL` is what 7.13 validated.
2. **The fine grid sees material the coarse grid dropped** (sub-cell solid, parent < 0.15 →
   void). Mapping to eps = 0 pins nodes and freezes the driven face. Inherit falls back to the
   densest 3×3×3 parent, then 1.0.
3. Cut-face diagnostic must be measured on the INHERIT run and on macroscopic (ersatz) stress;
   on the re-derive run it reads ~50 % on every healthy printed box.
4. Only artificial faces may be driven — constraining the part's own free surface silently
   changes the geometry (bit twice in Tier 7: round-bar x-cut, Kirsch z-faces).
5. **BC re-application (area-share scaling) ships with NO validation case** — "the most likely
   defect in this feature" (DESIGN L2040-2045).
6. §8 untested: a box cut through a region with its own gradients (only guarded by the
   face-agreement diagnostic). Drivers so far are uniform far fields.

### 5.2 Read-back traps

- Nonlinear fields node-averaged as scalars (theory §11.3); svm must be derived as recovered
  vm × sign if recovery ever paints again (DESIGN L2062-2066).
- F3 recovery per material only (`MATERIAL_STEP`), rank-truncated — material-blind fit on a
  15 % gyroid part produced plateaus and a peak 51 % ABOVE the raw bound (7.14a).
- SF clamp after recovery (`SF_CAP` float hair, 10.000116) broke smoke assertions.
- `NaN` masks propagate through `Math.min` in legend scans — compare, never reduce
  (`web/src/engine/FieldServer.ts`, `ColorManager.ts`).
- Shell sampling ON the surface reads the fillet +25 % off a mesh that cannot resolve it
  (renormalized trilinear support changes vertex-to-vertex → fictional gradient).
- Peterson 2-D chart is not a valid reference for a thick section (case 2.6).
- Howland polynomial is `Kt_net`, not `Kt_gross`; ν must match the reference (E is free).
- "One mesh is never evidence" — always ladder `h` (the −2.0 % shell headline was a zero
  crossing).
- `cell_field` defaults `cut = None` and nothing calls `recover_surface` implicitly —
  harnesses must opt in to see F1/F3.
- Raw displayed MAX does not converge: boundary corners grow like 1/h so a max over them rises
  (p90 1.001 → 1.051, max 1.022 → 1.075 after the median has settled at 1.00; 7.6/7.7). Standoff
  control: effect lives within ~⅓ cell of the rim.

### 5.3 Rejected alternatives with numbers

- **Exact cut-cell elements** (`cutcell.rs:1-105`): 27 geometric moments per cell (108 B) +
  27 fixed 24×24 material matrices; correct (24–67 % closer element matrices), MGCG iterations
  unchanged, but displayed σ on a thin tube **unchanged** (0.6–1.3 %), cantilever 3.8 → 3.3 %,
  Kirsch −7.6 → −5.8 %, traction residual 2–3× better; cost +5–30 % solve, 0.4–2.4 s setup,
  82 MB at 322 k cells. OPT-IN and OFF. Open cheap experiment (feature-resolution §8): exact
  operator on a 7.13 submodel box.
- **SPR** — sharpening filter, worse on spurious staircase peaks (`spr.rs` header table).
- **D1/D2 cell-side depth extrapolation** — diverges to +35 % (needs tangent frame).
- **Deeper shell probes** — recover zero rim elements, destroy the peak.
- **Body-fitted/snapped nodes** — considered and deferred twice (DESIGN L109-113, L2091).
- **Solver-side**: hierarchy depth saturated at 5 (3/4/5/6/7/8 levels → 205/222/223/223/223/223
  iters); extra coarse smoothing loses on wall clock; NU ≠ 3 worse overall; Chebyshev ratio
  4/8/12/20/30 → 244/223/215/211/214; λmax headroom monotonically worse; eps contrast not the
  limit (flooring 1e-4…0.2 changes ≤ 1 iter); flexible CG no change; FMG start −5…12 % only;
  Galerkin two-grid ceiling 1.45× (205 → 142); transfer renormalization and exact coarse solve
  nil (`mg.rs:1361-1403, 1882`).

---

## 6. Available test models & references

| File (repo root) | Geometry | Reference | Current measured error |
|---|---|---|---|
| `roundbarwithstep.step` (6.4 kB) → `roundbar.bin` (KRSH, 24 346 tris, 6 faces) | D = 12 over x∈[0,30], concave fillet r_f = 1 over [30,31], d = 6 over [31,60]; fixed at x = 0, load on x = 60 | **Ansys Mechanical**, ν = 0.3: LC1 axial 1000 N → SEQV 59.50 / S1 **65.83**; LC2 bending 50 N → 98.16 / **108.23**; LC3 torsion 1000 N·mm → 51.82 / **29.92**; implied Kt(σ₁) 1.86/1.58/1.27 vs Peterson ~1.85/~1.55–1.60/~1.25–1.30; LC3 S1/SEQV = 1/√3 exactly. Caveat: Ansys mesh convergence at the 1 mm fillet NOT independently established (verification §6b, feature-resolution §8) | map-on-STL −52.4 % (h = 1) … −16.4 % (h = 0.125) bending; shell −28.9 … +5.0 %; local refinement −43.6 → −20.3 %; submodel 16 c/r_f −9.5…+1.2 % (tables §4) |
| `KischPlateWHole_quater.step` (9.4 kB) | quarter of 50×50×4 plate, hole Ø5 (R = 2.5), x∈[−25,0], y∈[0,25], z∈[0,4]; frictionless on x = 0, y = 0, one z face; −1 MPa on x = −25 | Kirsch + Heywood `Kt_net = 2 + (1−d/W)³`, `Kt_gross = 3.032`; ligament profile `σ/2·(2 + (r/y)² + 3(r/y)⁴)` (`kirschbench.rs:1-62`) | raw −12.9 % @5 c/r, −0.7 % @10; recovered −29.1 / −10.2 %; band calibration: worst unconservative bound −0.7 % on "trustworthy" meshes |
| `CNCKTestHook.step` (169 kB; sample model, DESIGN §25) ≡ `hook5 v3.step/.stl` (bbox 35×70×9 mm, 17 658 STL tris; body name "hook5 v3") | strap-hook test part; canned loads: elastic 100 N/mm³ on face entity 1787, 250 N −Y on face 1826 (eye bottom flat); PLA defaults max|u| 2.48 mm | none external; V&V 7.14 used `hook5 v3.stl` at h = 0.30, wall 0.9 mm (3 skin layers), 15 % infill, 250 N | bore peak raw 52.6 MPa vs recovered 38.4 (−28 %); ~7.7 % staircase mottling (p95 15.5 %) |
| `testHook_V2.stl` | same 35×70×9 envelope, 3 516 tris | — | — |
| `MicHolder_Inserts.step/.stl` | 40×30×162 mm, 13 406 tris | — (solvebench fixture `michol`) | — |
| `surface.step/.stl` | 25×25×14.5 mm, 732 tris | — (solvebench `surface`) | — |
| `3dbenchy.stl` (11 MB) | 60×31×48 mm, 225 154 tris; thin-shell worst case | — (perf fixture: 172/249/286 MGCG iters preview/normal/fine; 18 % live nodes) | — |
| Synthetic in tests | `revolve()` stepped bar (240 × 64), tube Ø20×2, plate 120×60×6 Ø10, round cantilever Ø16/Ø10 × 60–100, Kirsch hw = 50 t = 8 a = 5 | closed forms (Timoshenko, Kirsch σ_θθ, Howland, M·y/I) | see §4 |

`web/public/sample/CNCKTestHook.mesh` is a pre-tessellated cache (FSMCACHE container,
`web/src/engine/stepMeshCache.ts`) with per-face metadata (entity ids, type, area, normal,
origin/axis/radius). meshStep's own repo root holds further STEP/STL pairs (cube, cylinder,
cone, sphere, cylinderWithHole, roundedCube, splineThing, everything, chamferFillet, GoPro
handle, Insta360 case, Voron tensioner, ETA movement, Tapered Collet Insert, plus `abc_0000/0001`
and `largeCheck`, `newTestModels`, `sourceModels` corpora).

---

## 7. Existing harnesses & how a new "stressbench" would plug in

### 7.1 Harness inventory

| Harness | Run | Reports | Reference encoding |
|---|---|---|---|
| `tests/validation.rs`, `phase2.rs`, `phase3.rs`, `printed.rs`, `printed_surface.rs`, `ti_kernel.rs`, `threemf_golden.rs` (Tier 1/3/4 + 7.14) | `cargo test -p filasim-core` (< ~1 min, CI) | assertions | closed forms inline (tolerances are the acceptance criteria, verification §3 L93-157) |
| `tests/meshbench.rs` (Tier 2) | `cargo test -p filasim-core --test meshbench -- --ignored --nocapture` | printed tables per cut-cell convention (5 conventions × 8 cases), one CI assertion (2.8) | analytic volume/beam/Kirsch/Peterson consts inline |
| `tests/surfstress.rs` (Tier 7, 2 523 lines) | `cargo test -p filasim-core --test surfstress -- --ignored --nocapture [--skip surf_kirsch_h_refinement]` | per-case tables: normal-angle-binned error, traction residual RMS/MAX, Kt(σ₁), implied Kt, per `Recovery` mode (`Mean`, `Spr`, `SprProjected`, `Cut`, `CutSurface`, `NormalStrain`, `NormalStrainProjected`, L113-150) side-by-side on ONE solve | geometry as exact indicator functions (`voxelize_production`, L55); Ansys numbers inline (L2136-2140); Kirsch `kirsch_stt` L1141 |
| `tests/surfshell_validate.rs` (1 780 lines) | `cargo test --release -p filasim-core --test surfshell_validate -- --ignored --nocapture` (~8 s) | shell vs cells tables, h ladders, percentile columns, edge/h, unread counts | inline consts (`ANSYS_S1 = 108.23`), Howland, M·y/I; reads `roundbar.bin` via `load_krsh` (L1243; skips if absent) |
| `tests/localrefine.rs` (670 lines) | `cargo test --release -p filasim-core --test localrefine -- --ignored --nocapture` (~7 s) | driver slip, face agreement, scored/excluded, global vs refined peak vs Ansys | inline |
| `bin/kirschbench.rs` | `node web/scripts/tessellate-step.mjs KischPlateWHole_quater.step kirsch-q.bin && cargo run --release -p filasim-core --bin kirschbench -- --mesh kirsch-q.bin --h 1.0,0.7,0.5,0.37,0.25,0.2,0.125` | four app samplers × material_stress on/off × σ₁/σ_eqv per h; `surface_band`/`MeshQuality` calibration | Heywood/Kirsch inline; CAD faces classified geometrically (L96-146) |
| `bin/regbench.rs` | `cargo run --release -p filasim-core --bin regbench -- --save/--check baseline.tsv [--big] [--tol 0.005]`; baseline `crates/filasim-core/tests/regbench-baseline.tsv` | Q (quality, fails > 0.5 %) and I (info: timings, iterations) rows | TSV baseline; invoked by `node scripts/preflight.mjs` |
| `bin/solvebench.rs` | `cargo run --release -p filasim-core --bin solvebench -- [benchy hook michol surface beam plate<N>] --cells 100k,300k,1M --profile --kernel --occ --hist --trace --nested --epsfloor` | iterations/wall time vs h, cost split, live/dead census | disk-cached grids `target/solvebench-cache` |
| `bin/bench.rs` | `cargo run -p filasim-core --release --bin bench [--small]` | voxelize throughput, 131 k / 1.05 M cantilever Timoshenko ratio | inline |
| `smoke-wasm.mjs` | `node smoke-wasm.mjs` (after `npm run wasm`) | 441 assertions over the wasm `Model` API incl. §27/§27.6 blocks | inline |
| `web/scripts/tessellate-step.mjs` | `node web/scripts/tessellate-step.mjs in.step out.bin` (Node ≥ 23.6) | writes KRSH (`"KRSH"`, u32 ntri, u32 nface, ntri×9 f32, ntri u32 dense face id, nface f32 area) + prints face table (dense id, entity id, type, tris, area, centroid, normal, radius) | same path the browser uses (`web/src/engine/stepConvert.ts`) |

### 7.2 Core API a stressbench can call today (all `pub`, `filasim_core::…`)

- Geometry: `TriMesh::from_stl / from_triangles / subdivided / capped_edges / bounds / volume`;
  `VoxelGrid::voxelize / voxelize_in_box / solid_box / surface_mesh[_where] / solid_volume`;
  `pad_for_levels`; `solve::active_nodes / boundary_nodes`.
- BCs: `attach::{BcSpec{kind, tris}, BcKind::{Fixed, Frictionless, Displacement, Cylindrical,
  Elastic, Force, Pressure, Bearing, Moment, …}, assemble(mesh, grid, bcs, body, settings) →
  Assembled{problem: NodeProblem,…}, check_problem}` (`attach.rs:33-171`); or build `NodeProblem
  { fixed, springs, forces, rigid, prescribed }` directly (`solve.rs:206`); `solve_static` with
  `BoxRegion`s.
- Solve: `solve_nodes(grid, levels, &np, &SolveSettings) → Solution{u, mx,my,mz, active,
  iterations, rel_residual, converged, residuals}`; `solve_nodes_cached` / `SolverCache::build`
  / `solve_cached(_rhs)`; `SolverCache::set_cut(CutStiffness)` + `cutcell::{CutGeometry::build,
  CutStiffness::build}` for the exact-cut operator.
- Read-back: `stress::{cell_field, cell_field_cut, cut_normals, decouple_traction, material_factor,
  recover_nodal[_where], recover_surface[_material], surface_band[_where], principals, FieldKind}`;
  `spr::{recover_nodal_spr, project_traction}`; `strength::{bc_exclusion, sf_from_stress}`.
- Submodel: `submodel::{plan, refine, sample_u, build_grid, RefineRequest, BoxPlan, RefineRun,
  Diagnostics}`.
- Shell: `surfshell::{shell_stress, ShellOpts::new(e0, nu, strength), ShellField::{values,
  extreme}, scalar_of, scored_tris, smooth_to_corners, corner_values, DEPTH, RIM_SHIFT}`.
- Harness idioms worth copying: `surfstress.rs::SurfaceStress::sigma` (active-aware trilinear
  tensor sampler, probe standoff 0.30 h), `surfshell_validate.rs::VoxelRead::shipping` (the
  literal painted field), `tris_where(mesh, pred)` face pickers, `load_krsh`, the
  `revolve(profile, nt)` builder (duplicated in two tests on purpose), the h-ladder + percentile
  pattern, the analytic-volume assertion that catches inside-out meshes.

### 7.3 How a new "stressbench" would plug in (observations, not decisions)

- Geometry should enter through `tessellate-step.mjs` → KRSH so the bench runs the browser's
  exact triangles and CAD face ids; `load_krsh` already exists; face identification should be
  geometric (fillet = torus face in x∈[29.9,31.1]) not by dense id.
- A new method should be expressed as a `Recovery`-style enum variant (surfstress) or as a new
  reader beside `VoxelRead`/`shell_stress` so every method reads the SAME solve, and as an
  h-ladder (1.0/0.5/0.25/0.125 are the established rungs) with max + 99.9th + 99th percentile.
- Metrics already used: error vs reference at the feature's peak face, RMS/MAX of
  ‖σ·n‖/σ_ref on traction-free surfaces (reference-free), Richardson limit and observed order,
  within-triangle spread, deviation from a 1.5 mm local mean (mottling), cost (cells, s, GB).
- Alternative discretizations (tets, snapped nodes, p-FEM) have NO entry point in
  `filasim-core`: `Level::new` takes `(nx, ny, nz, h, eps, e0, nu, fixed, springs, rigid)`
  only. They would have to be prototyped as a separate solver (dense/sparse direct) inside the
  test crate or an external code, with the voxel path as the control.
- Gates to keep green: `regbench --check` (quality +0.000 %), `cargo test`, `smoke-wasm.mjs`,
  `node scripts/preflight.mjs` (`scripts/preflight.mjs:19-20, 63-75`).

---

## 8. meshStep capabilities for exact-surface projection

Source: `C:\Users\stefa\Desktop\Coding\meshStep` (README.md, DESIGN.md, `src/index.ts`,
`src/geom/surfaces.ts`, `src/mesh/attributes.ts`, `src/mesh/face-info.ts`, `src/step/measure.ts`),
version `0.1.1` (`src/version.ts`), pure TypeScript, zero deps, AGPL-3.0-only, same owner.

**What the public `importStep()` result exposes** (`src/index.ts:193-232`):
- `mesh: IndexedMesh { positions: Float64Array (mm), indices: Uint32Array }` — watertight per
  body, consistently outward.
- `faceOfTri: Uint32Array`, `solidOfTri`, `instanceOfTri` — STEP entity record numbers per
  triangle (stable across versions for identical bytes; triangulation is NOT stable across
  releases — persist entity ids only).
- `faces: Map<faceId, FaceInfo>` — `type` (plane/cylinder/cone/sphere/torus/bspline/revolution/
  extrusion/offset/other), `surface: SurfaceInfo { kind, origin?, axis?, radius?, semiAngle? }`
  (part-local), `area`, `meanNormal`, `triangleCount` (`src/mesh/face-info.ts:15-33`).
- Opt-in `vertexNormals: true` → `normals: Float32Array` exact per-vertex normals evaluated from
  the B-rep (crease-averaged at edges); `parameterUVs: true` → `uv` per corner + `faceUV`
  ranges/periods. Both computed by a post-pass that **projects every welded vertex back onto
  its face's exact surface** (`computeSurfaceAttributes`, `attributes.ts:46`, with an on-surface
  tolerance `tol`).
- Opt-in `measureGeometry: true` → `measure: MeasureGeometry` with exact per-edge curve identity
  (circle centres/radii/axes) and boundary polylines coincident with the mesh (B-spline edges as
  kind "other"; > 250 k edge instances ⇒ stride-decimated, `truncated` flag).
- `diagnostics { ok, openEdges, nonManifoldEdges, facesDropped, facesSkipped, warnings[] }`.
- Tessellation controls (`ImportOptions`, `index.ts:157-191`): `surfaceDeviation` (chord, mm,
  default 0.01), `normalDeviation` (deg, default 15), `maxEdge` (mm, default 1.0, a pure upper
  cap), `remesh` (isotropic, default off — "measurably degrades" the raw pipeline),
  `remeshIterations`, `trace`, `onProgress`, `signal`. Size-adaptive defaults via
  `estimateStepSize(src)` + `autoTessellation(diag)` (`measure.ts:159-167`: dev = diag·1e-4 up
  to 100 mm then 0.01·2^log10(diag/100), clamped 0.001–0.1; maxEdge = diag·1e-2 clamped
  0.1–100). **No per-face density control** ("request per-face tessellation density if ever
  needed, don't design around it" — memory `meshstep-project`).

**Internal geometry kernel (exists, but NOT exported from `index.ts`)**: `Surface` interface
(`src/geom/surfaces.ts:11-36`) with `evaluate(u,v): Vec3`, **`project(p, hintU?, hintV?): [u,v]`**
(analytic surfaces exact/closed-form; B-spline Newton from hint or seed grid), `normal(u,v)`,
`curvatureRadius(u,v)` (smallest principal radius), periodicity/seam/domain metadata;
`makeSurface(table, id, scale)` builds one from a STEP entity; `BrepModel` (`brep/build.ts:169`,
`buildBrep(src)`) gives `solids[].faces[] { faceId, surfaceId, surfaceKind, sameSense, loops }` and
`brep.edges`. `index.ts` exports only the TYPES `BrepModel`, `SurfaceInfo`; `makeSurface`,
`buildBrep`, `tessellate` and `computeSurfaceAttributes` are imported there but **not re-exported**.
Principal curvatures/second fundamental form are not exposed as such (only the min radius).

**Feasibility of "snap boundary nodes onto the exact CAD surface"**: the mathematics is present
(closest-point `project` + `evaluate` + `normal` per face, exact for analytic faces, Newton for
NURBS) and is already used in production inside meshStep for `vertexNormals`/`uv`/`remesh`
reprojection. It is NOT reachable from the InFEAll Rust/wasm side: InFEAll only receives
`positions/indices/faceOfTri/solidOfTri/faceEntityIds` + per-face analytic summaries
(`StepMeshPayload`, `web/src/engine/StepImporter.ts:47-105`; `stepConvert.ts`). Exposing
projection would need either (a) a small meshStep API addition (export `buildBrep`/`makeSurface`
or a `projectToFace(faceId, p)` helper — same owner, trivial licence-wise), evaluated in the JS
import worker and shipped to wasm as per-node data, or (b) Rust-side closed forms for the
analytic face classes already delivered (`origin/axis/radius/semiAngle` cover plane, cylinder,
cone, sphere, torus — i.e. everything on `roundbarwithstep.step` and the Kirsch plate) with
`faceOfTri` to pick the face; B-spline faces would fall back to the triangle mesh. Note `rigid.rs`
/ `attach.rs` already fit cylinders (`fit_selection_cylinder`, `attach.rs:752`) on the Rust side.

**Mesh quality facts relevant to using the tessellation as an element mesh**: curated corpus
< 2 % slivers, within ~0.5 % of OCCT reference; ABC chunk 0000 97.2 % watertight; fillets get
"ruling-aligned anisotropy" (so fillet triangles are deliberately NOT isotropic unless
`remesh: true`); every edge is sampled once (shared polyline reused verbatim by both faces);
no geometry healing.

---

## 9. Licensing & runtime constraints

**Licensing** (`LICENSE` = AGPL-3.0-only; `COMMERCIAL.md`; `CONTRIBUTING.md`; `deny.toml`;
`.github/workflows/license-check.yml`):
- Project is AGPL-3.0-only with commercial exceptions; single copyright holder via CLA; the
  name/logo are trademarks; measured calibration data licensed separately.
- Allowed in core (Rust + web): MIT, Apache-2.0 (incl. LLVM exception), BSD-2/3, ISC, Zlib,
  CC0-1.0, MPL-2.0, Unicode-3.0 / Unicode-DFS-2016 (`deny.toml` allow list, confidence 0.93,
  `all-features = true`); npm additionally 0BSD, Unlicense, CC-BY-4.0, BlueOak-1.0.0
  (`license-check.yml:54`).
- **Never**: GPL any version, LGPL ("everything here links statically — wasm/Rust"), third-party
  AGPL, SSPL, BSL/FSL, non-commercial, JSON licence, unlicensed code, Stack Overflow snippets
  (CC BY-SA). If needed: isolate behind a process/network boundary as optional, buy a licence,
  or write our own. New source files carry `// SPDX-License-Identifier: AGPL-3.0-only`.
- First-party exception: `meshstep@0.1.1` (exact pin, excluded by version in the npm job;
  a bump fails CI once by design). Any filaSim commercial exception must bundle a meshstep
  exception (DESIGN §18 dec. 8).
- Consequences for benchmarking alternatives: gmsh (GPL), OCCT-based tools (LGPL), CalculiX
  (GPL) etc. may be used as OFFLINE REFERENCE generators but never linked into core; tet
  meshers/p-FEM libraries must be permissively licensed or written in-house; clean-room rule
  applies (meshStep's `SEAM_PROJECTION_BRIEF.md` constraint 2: algorithms free, source
  expression not).

**Runtime / browser**:
- wasm32 with `+simd128` always (`.cargo/config.toml`); threaded build needs nightly +
  `-Z build-std`, `--shared-memory --import-memory --max-memory=4294967296` (4 GiB)
  (`web/scripts/build-wasm.mjs:53-59`); host must send COOP/COEP (SharedArrayBuffer) or the app
  silently falls back to single-thread (theory §8.7, DESIGN §3).
- Cell caps: global `HARD_CAP_CELLS = 4 M` (voxel.rs), refinement `REFINE_CELL_CAP = 8 M`
  (`store.ts:292`; over-cap is refused, never auto-downgraded), tests 12 M. Default presets 100 k /
  300 k / 1 M active cells.
- Typical solve times: 1 M solid cells 1.26 s threaded wasm, 7.1 s single-thread; thin-shell
  300 k cells 6.3 s threaded. Submodel adds one (solid) or two (printed) extra solves on a
  ≤ 8 M-cell box inside the same engine worker (sequential, peak memory = global + one sub grid).
- Display mesh ≤ 160 k triangles; CAD-face segmentation uses `faceOfTri`; the engine's display
  refinement is non-conforming (feature edges must come from meshStep's welded mesh, never the
  working mesh).

---

## 10. Open questions I could not resolve from the repo

1. **Ansys reference convergence**: whether the 65.83/108.23/29.92 MPa values are
   mesh-converged at the 1 mm fillet is "not independently established" (verification §6b,
   feature-resolution §8). Every fillet error in §4 inherits that uncertainty.
2. **Why the real meshStep tessellation reads 13 points better than the synthetic one** at the
   same edge/h — explicitly unexplained (DESIGN L2303-2312). Candidates not tested: ruling-aligned
   anisotropy on the torus face, element placement relative to the peak, vertex count per fillet.
3. **Memory per cell** is not stated anywhere in docs; §2.3 item 7 is my estimate from struct
   fields. The §27 "measured, not guessed" cap (DESIGN dec. 4) is implemented as a fixed
   `REFINE_CELL_CAP = 8 M` in `store.ts`; I found no runtime footprint measurement.
4. Whether `Level`'s `cut: Option<CutStiffness>` path has ever been run on a SUBMODEL box
   (feature-resolution §8 lists it as the cheap open experiment) — no test does so.
5. BC re-application in submodels (area-share scaling) — unvalidated by decision.
6. Theory manual §8.5 says `max_iter = 600`; `SolveSettings::default()` says 2000. The code is
   authoritative; the doc is stale.
7. Theory manual §6.6 still says STEP is "tessellated via the `truck` CAD kernel"; truck was
   deleted 2026-07-24 (meshStep replaced it) — doc is stale.
8. Whether meshStep's `project()` for B-spline faces is robust enough for node snapping near
   seams is unknown; `SEAM_PROJECTION_BRIEF.md` documents historical seam-projection failures
   on periodic B-splines (OpenVessel) that were being fixed on a branch.
9. No whole-model "field vs reference" on a PRINTED part against an external reference exists
   (DESIGN L2449-2455: "any printed part against an external reference" is listed as not covered).
10. The §27 dec. 7 "infill peak is a homogenized-continuum value" caveat means any surface-stress
    method comparison on as-printed results has no ground truth below the infill period.

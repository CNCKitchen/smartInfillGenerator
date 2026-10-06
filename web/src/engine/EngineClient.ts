// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 Stefan Hermann (CNC Kitchen) <stefan@cnckitchen.com>

// Promise wrapper around the engine worker.

import type { Bc, CheckReport, CylFit, SolveStats, VoxelInfo } from "../types";
import { EngineError } from "./EngineProtocol";
import type {
  BcPayload,
  EngineRequests,
  EngineResponses,
  EngineWorkerMessage,
  LoadedModelData,
  Op,
  CriterionSfResult,
  OrientationSweepResult,
  ReactionForce,
  RefineMode,
  RefineOverlay,
  RefinePlan,
  RefineRetessFace,
  GapReport,
  RefineResult,
  RefineSurface,
  SectionVolume,
  SettingsSweepOptions,
  SettingsSweepProgress,
  SettingsSweepResult,
  SweepProgress,
} from "./EngineProtocol";

interface Pending {
  // Method syntax on purpose: the map stores one entry per in-flight op, so a
  // specific op's resolve is held as the all-ops union (bivariance applies).
  resolve(v: EngineResponses[Op]): void;
  reject(e: EngineError): void;
  onProgress?(
    data: unknown,
    density?: Float32Array,
    skelPositions?: Float32Array,
    skelIndices?: Uint32Array,
    skelDensity?: Float32Array
  ): void;
}

/** Capacity of the live residual buffer (f32 slots). Caps the streamed
 *  preview length; the final exact trace comes back in the solve stats and is
 *  not limited by this. 2048 covers the 2000-iteration MGCG cap. */
const PROGRESS_CAP = 2048;

export class EngineClient {
  private worker: Worker;
  private nextId = 1;
  private pending = new Map<number, Pending>();
  /** Cancellation flag shared with the worker — settable while the worker
   *  is blocked inside a solve (a postMessage could never arrive mid-call).
   *  Needs cross-origin isolation (same requirement as threaded wasm). */
  private cancelFlag: Int32Array | null = null;
  /** Live MGCG residual trace shared with the worker, written DURING a solve
   *  (same mid-call constraint as the cancel flag). `progressCount[0]` is the
   *  number of valid residuals; `progressData[0..count]` are the relative
   *  residuals. Null without cross-origin isolation — the plot then just
   *  appears at the end as before. */
  private progressCount: Int32Array | null = null;
  private progressData: Float32Array | null = null;

  constructor() {
    this.worker = new Worker(new URL("../worker/engine.worker.ts", import.meta.url), {
      type: "module",
    });
    if (typeof SharedArrayBuffer !== "undefined" && self.crossOriginIsolated) {
      const buf = new SharedArrayBuffer(4);
      this.cancelFlag = new Int32Array(buf);
      void this.call({ op: "setCancelBuffer", buf });
      // count (i32) + up to PROGRESS_CAP residuals (f32); the worst-case MGCG
      // iteration count (~290 at the fine preset) fits with room to spare.
      const pbuf = new SharedArrayBuffer(4 + PROGRESS_CAP * 4);
      this.progressCount = new Int32Array(pbuf, 0, 1);
      this.progressData = new Float32Array(pbuf, 4, PROGRESS_CAP);
      void this.call({ op: "setProgressBuffer", buf: pbuf });
    }
    this.worker.onmessage = (ev: MessageEvent<EngineWorkerMessage>) => {
      const msg = ev.data;
      const p = this.pending.get(msg.id);
      if (!p) return;
      if ("progress" in msg) {
        p.onProgress?.(msg.data, msg.density, msg.skelPositions, msg.skelIndices, msg.skelDensity);
        return;
      }
      this.pending.delete(msg.id);
      if (msg.ok) p.resolve(msg.data);
      else p.reject(new EngineError(msg.error));
    };
  }

  private call<O extends Op>(
    msg: { op: O } & EngineRequests[O],
    transfer: Transferable[] = [],
    onProgress?: Pending["onProgress"]
  ): Promise<EngineResponses[O]> {
    const id = this.nextId++;
    return new Promise<EngineResponses[O]>((resolve, reject) => {
      // One type-erasure point: the map holds every op's entry, so the
      // op-specific resolve widens to the union here (call sites stay typed).
      this.pending.set(id, { resolve, reject, onProgress } as Pending);
      this.worker.postMessage({ id, ...msg }, transfer);
    });
  }

  /** True when stop/cancel is available (cross-origin isolated context). */
  get canCancel(): boolean {
    return this.cancelFlag !== null;
  }

  /** Request the running solve/optimization to stop at its next checkpoint
   *  (each CG iteration polls the flag). The pending call rejects with
   *  "cancelled". No-op outside cross-origin isolation. */
  cancel() {
    if (this.cancelFlag) Atomics.store(this.cancelFlag, 0, 1);
  }

  /** Clear the live residual trace. Called on the main thread just before a
   *  solve starts (synchronously, before polling begins) so the plot never
   *  shows the previous solve's curve. */
  private resetProgress() {
    if (this.progressCount) this.progressCount[0] = 0;
  }

  /** Snapshot of the residual trace streamed so far by the running solve, or
   *  null when live streaming is unavailable (no cross-origin isolation).
   *  Poll this while a solve is in flight to animate the convergence plot. */
  readSolveProgress(): number[] | null {
    if (!this.progressCount || !this.progressData) return null;
    const n = Math.min(this.progressCount[0], this.progressData.length);
    return n > 0 ? Array.from(this.progressData.subarray(0, n)) : [];
  }

  load(bytes: ArrayBuffer, name: string): Promise<LoadedModelData> {
    return this.call({ op: "load", bytes, name }, [bytes]);
  }

  /** Pre-tessellated import (STEP via the meshStep worker, DESIGN §18):
   *  indexed mesh + dense CAD-face/solid ids. `bytes` = the original file,
   *  kept worker-side for project save. All buffers transfer. */
  loadMesh(
    positions: Float32Array,
    indices: Uint32Array,
    faceOfTri: Uint32Array,
    solidOfTri: Uint32Array,
    bytes: ArrayBuffer,
    name: string
  ): Promise<LoadedModelData> {
    return this.call({ op: "loadMesh", positions, indices, faceOfTri, solidOfTri, bytes, name }, [
      positions.buffer,
      indices.buffer,
      faceOfTri.buffer,
      solidOfTri.buffer,
      bytes,
    ]);
  }

  resegment(angle: number): Promise<{ patchIds: Uint32Array; patchCount: number }> {
    return this.call({ op: "resegment", angle });
  }

  /** Original (pre-refinement) triangle soup, following the current pose —
   *  the conforming mesh viewport edge detection runs on. */
  originalPositions(): Promise<Float32Array> {
    return this.call({ op: "originalPositions" });
  }

  /** ORIGINAL tri index per working-mesh tri (display-refinement parents;
   *  identity when unrefined) — the exact display→source identity the
   *  assembly bookkeeping (BC remap, body membership) is built on. */
  refinementParents(): Promise<Uint32Array> {
    return this.call({ op: "refinementParents" });
  }

  /** Switch surface patches to the STEP file's exact BREP faces. No-op (returns
   *  the current patches) for STL/3MF models. */
  useCadFaces(): Promise<{ patchIds: Uint32Array; patchCount: number }> {
    return this.call({ op: "useCadFaces" });
  }

  /** Rigid-transform the part (matrix = [r00..r22 row-major, tx, ty, tz]).
   *  Patches and BCs survive; grid/results drop. Returns the moved display
   *  mesh and its new bbox. */
  transform(matrix: number[]): Promise<{ positions: Float32Array; bbox: number[] }> {
    return this.call({ op: "transform", matrix });
  }

  setMaterial(
    e0: number,
    nu: number,
    density: number,
    strength: number,
    strengthZ: number,
    shearStrengthZ?: number
  ): Promise<void> {
    return this.call({ op: "setMaterial", e0, nu, density, strength, strengthZ, shearStrengthZ });
  }

  setResolution(cells: number): Promise<void> {
    return this.call({ op: "setResolution", cells });
  }

  /** Custom resolution: pin the analysis cell size to exactly `h` mm. */
  setVoxelSize(h: number): Promise<void> {
    return this.call({ op: "setVoxelSize", h });
  }

  /** Snap the voxel size to wall/k so the skin is k cell layers (0 = off). */
  setSnapWall(wall: number): Promise<void> {
    return this.call({ op: "setSnapWall", wall });
  }

  /** Composite skin: surface cells the wall only partially covers get a
   *  blended (part-wall, part-infill) stiffness instead of rounding the
   *  skin to whole voxel layers — thin walls stay representable on coarse
   *  grids. Off = legacy whole-layer skin. */
  setCompositeSkin(on: boolean): Promise<void> {
    return this.call({ op: "setCompositeSkin", on });
  }

  /** Smoothed stress display: result fields are volume-averaged to the grid
   *  nodes and evaluated at the true surface, instead of painting each
   *  cell's center value flat — removes the staircase checkerboard. Pure
   *  post-processing; the solution is untouched. */
  setSmoothStress(on: boolean): Promise<void> {
    return this.call({ op: "setSmoothStress", on });
  }

  /** Material (occupancy-decoupled) stress display: report the TRUE material
   *  stress at finite-cell cut cells instead of the occupancy-scaled value —
   *  removes the curved-skin staircase stripes. Pure post-processing; the
   *  solution and the safety factor are untouched. */
  setSurfaceRecovery(on: boolean): Promise<void> {
    return this.call({ op: "setSurfaceRecovery", on });
  }

  setMaterialStress(on: boolean): Promise<void> {
    return this.call({ op: "setMaterialStress", on });
  }

  setBcs(bcs: Bc[]): Promise<void> {
    // Copy tri arrays: the originals stay with the UI.
    const payload: BcPayload[] = bcs.map((bc) => ({
      kind: bc.kind,
      tris: new Uint32Array(bc.tris),
      force: bc.force,
      pressure: bc.pressure,
      stiffness: bc.stiffness,
      axes: bc.axes,
      disp: bc.disp,
      cylDof: bc.cylDof,
      moment: bc.moment,
      accel: bc.accel,
      massGrams: bc.massGrams,
      point: bc.point,
      behavior: bc.behavior,
    }));
    return this.call(
      { op: "setBcs", bcs: payload },
      payload.map((b) => b.tris.buffer)
    );
  }

  /** Fit a triangle selection to a cylinder (for bearing-load validation).
   *  Returns the axis/radius and a cylindricity `ok` flag. */
  fitCylinder(tris: Uint32Array): Promise<CylFit> {
    const copy = new Uint32Array(tris);
    return this.call({ op: "fitCylinder", tris: copy }, [copy.buffer]);
  }

  voxelInfo(): Promise<VoxelInfo> {
    return this.call({ op: "voxelInfo" });
  }

  check(): Promise<CheckReport> {
    return this.call({ op: "check" });
  }

  solve(): Promise<{ stats: SolveStats; displacements: Float32Array }> {
    this.resetProgress();
    return this.call({ op: "solve" });
  }

  /** Re-solve the optimized design under the CURRENT BCs (DESIGN §13): the
   *  per-step pass that evaluates one multi-load design under every load step.
   *  Reuses the optimized stress eps, so it's a cheap RHS swap when the step
   *  shares fixtures. Requires a prior optimize(). */
  solveOptimized(): Promise<{ stats: SolveStats; displacements: Float32Array }> {
    this.resetProgress();
    return this.call({ op: "solveOptimized" });
  }

  /** Analyze the part AS PRINTED: solid skin + uniform infill through the
   *  calibrated pattern law. Same fields as solve() plus print-mass stats. */
  solvePrinted(
    opts: PrintedOptions
  ): Promise<{ stats: PrintedStats; displacements: Float32Array }> {
    this.resetProgress();
    return this.call({ op: "solvePrinted", opts });
  }

  /** FDM build simulation (inherent strain): warping + bed peel. Leaves the
   *  chosen state (released/bonded) as the live solution, so the returned
   *  displacements deform the real mesh in the existing deformed view.
   *  `onProgress(p, displacements)` fires per activated layer — `p` is the
   *  layer count (done/total) for the progress bar, `displacements` is the
   *  accumulating warp on throttled frames (length 0 on progress-only frames). */
  buildSim(
    opts: BuildSimOptions,
    onProgress?: (
      p: { done: number; total: number; maxU: number },
      positions: Float32Array,
      mags: Float32Array
    ) => void
  ): Promise<{ stats: BuildSimStats; displacements: Float32Array }> {
    this.resetProgress();
    return this.call({ op: "buildSim", opts }, [], onProgress as Pending["onProgress"]);
  }

  /** Constrained undamped modal analysis: the lowest `numModes` natural
   *  frequencies + mode shapes on the CURRENT supports (the store sets these to
   *  the first load case). Stashes each mode as `modal::mode-i` and leaves mode
   *  0 live, returning its mesh displacements for the deformed view. */
  modalAnalysis(
    opts: ModalOptions,
    onProgress?: (p: ModalProgress) => void
  ): Promise<{ result: ModalAnalysisResult; displacements: Float32Array }> {
    this.resetProgress();
    return this.call(
      { op: "modalAnalysis", opts },
      [],
      onProgress ? (data: unknown) => onProgress(data as ModalProgress) : undefined
    );
  }

  /** Flip the saved build-sim result between on-bed and released without a
   *  re-solve; returns the new max displacement + the re-mapped mesh
   *  displacements for the deformed view. */
  setBuildState(
    state: "released" | "bonded"
  ): Promise<{ stats: { maxDisplacement: number }; displacements: Float32Array }> {
    return this.call({ op: "setBuildState", state });
  }

  /** Orientation sweep (DESIGN §15): min layer-adhesion SF per pitch/roll
   *  pixel over the ±90° hemisphere, folding `ids` result stashes worst-case
   *  ([] = current solution). `onProgress` fires per row chunk. */
  orientationSweep(
    ids: string[],
    stepDeg: number,
    onProgress?: (p: SweepProgress) => void
  ): Promise<OrientationSweepResult> {
    return this.call(
      { op: "orientationSweep", ids, stepDeg },
      [],
      onProgress ? (data: unknown) => onProgress(data as SweepProgress) : undefined
    );
  }

  /** Settings Optimizer sweep (DESIGN §20): the lightest uniform print
   *  settings that still clear the safety-factor target. `onProgress` fires
   *  once per solved candidate. */
  settingsSweep(
    opts: SettingsSweepOptions,
    onProgress?: (p: SettingsSweepProgress, field?: Float32Array) => void
  ): Promise<SettingsSweepResult> {
    return this.call(
      { op: "settingsSweep", opts },
      [],
      onProgress
        ? (data: unknown, field?: Float32Array) =>
            onProgress(data as SettingsSweepProgress, field)
        : undefined
    );
  }

  /** Criterion SF (DESIGN §17 dec. 4 + §20 dec. 5) of whatever result is LIVE,
   *  plus where it binds. Read-only: no solve, no BC push, nothing invalidated
   *  — so it can verify a delivery without destroying the result it measures. */
  criterionSf(measure: "material" | "layer" | "both"): Promise<CriterionSfResult> {
    return this.call({ op: "criterionSf", measure });
  }

  /** Per-vertex layer-adhesion SF for one build direction — the heatmap
   *  click preview recolor. Folds the same result set as the sweep.
   *  `surface` "voxel" samples the voxel hull per cell, with constraint-ring
   *  cells NaN (painted grey). */
  layerSfField(
    dir: [number, number, number],
    ids: string[],
    surface: "stl" | "voxel"
  ): Promise<Float32Array> {
    return this.call({ op: "layerSfField", dir, ids, surface });
  }

  /** Toggle the shear term of the layer criterion (sfz/sf fields, sweep,
   *  preview — display-side derived, the solution stays valid). */
  setLayerShear(on: boolean): Promise<void> {
    return this.call({ op: "setLayerShear", on });
  }

  /** Run the optimization pipeline. `onProgress` receives BOTH message kinds:
   *  per-iteration `OptProgress` (with the live density/skeleton buffers) and
   *  buffer-less `OptPhase` pushes narrating the silent stages (assembly,
   *  verification, baseline solves, region extraction) — discriminate with
   *  `"phase" in p`. */
  optimize(
    opts: OptimizeOptions,
    onProgress: (
      p: OptProgress | OptPhase,
      density?: Float32Array,
      skelPositions?: Float32Array,
      skelIndices?: Uint32Array,
      skelDensity?: Float32Array
    ) => void
  ): Promise<OptimizeOutput> {
    return this.call({ op: "optimize", opts }, [], onProgress as Pending["onProgress"]);
  }

  /** Exposed-face hull + cell edges of the analysis voxel grid. */
  voxelMesh(): Promise<{ hull: Float32Array; edges: Float32Array; info: VoxelInfo }> {
    return this.call({ op: "voxelMesh" });
  }

  /** Voxel mesh with a per-vertex element DENSITY (0..1: skin = 1, interior
   *  = its infill ratio — optimized densities when available, composite
   *  cells blended), optionally cut by a plane — cells on the dropped side
   *  vanish entirely (voxel-true section). Plane in three.js convention:
   *  kept side is normal·p + constant ≥ 0. */
  voxelMeshCut(
    plane: { normal: [number, number, number]; constant: number } | null,
    wall: number,
    topBottomMm: number,
    infillPct: number
  ): Promise<{ hull: Float32Array; density: Float32Array; edges: Float32Array; info: VoxelInfo }> {
    return this.call({ op: "voxelMeshCut", plane, wall, topBottomMm, infillPct });
  }

  /** Isosurface of the final continuous density field at `threshold` (0..1). */
  densityShape(
    threshold: number
  ): Promise<{ positions: Float32Array; indices: Uint32Array; density: Float32Array }> {
    return this.call({ op: "densityShape", threshold });
  }

  /** Re-smooth the extracted regions live (affects display + exports). */
  resmoothRegions(iters: number): Promise<{ regions: OptRegion[] }> {
    return this.call({ op: "resmooth", iters });
  }

  /** Re-extract the exported geometry at a new isosurface density (Part Topo /
   *  binary). Returns the new regions for display; affects later exports. */
  setIsoThreshold(threshold: number, smoothIters: number): Promise<{ regions: OptRegion[] }> {
    return this.call({ op: "setIsoThreshold", threshold, smoothIters });
  }

  /** Stress/strain scalar per surface vertex (kind: vm|sxx|...|gzx). */
  resultField(kind: string): Promise<Float32Array> {
    return this.call({ op: "resultField", kind });
  }

  /** DESIGN §27.6 — the same field read on the CAD surface itself (traction-free
   *  closure) instead of sampled off the cells. Same length and layout as
   *  `resultField`, so the renderer is unchanged. */
  surfaceField(kind: string): Promise<Float32Array> {
    return this.call({ op: "surfaceField", kind });
  }

  /** Support reactions of the live analysis solution, in `setBcs` push order
   *  (`null` entries are loads). Read-only — no solve, nothing invalidated. */
  reactionForces(): Promise<(ReactionForce | null)[]> {
    return this.call({ op: "reactionForces" });
  }

  /** DESIGN §27 — what a refinement box would cost. No voxelization, no solve,
   *  so the card can re-price live while the size slider moves. */
  refinePlan(
    at: [number, number, number],
    halfCells: number,
    refine: number,
    cellCap: number
  ): Promise<RefinePlan> {
    return this.call({
      op: "refinePlan",
      x: at[0],
      y: at[1],
      z: at[2],
      halfCells,
      refine,
      cellCap,
    });
  }

  /** DESIGN §27 — run the refinement. In the solving modes this is long: two
   *  solves on a grid routinely bigger than the global one, so it goes through
   *  the same cancel buffer as every other solve. `mode: "surface"` (§27.6)
   *  solves nothing and returns immediately. */
  localRefine(
    at: [number, number, number],
    halfCells: number,
    refine: number,
    cellCap: number,
    kind: string,
    mode: RefineMode,
    printed: PrintedOptions | null
  ): Promise<RefineResult> {
    return this.call({
      op: "localRefine",
      x: at[0],
      y: at[1],
      z: at[2],
      halfCells,
      refine,
      cellCap,
      kind,
      mode,
      printed,
    });
  }

  /** §28 dec. 8 — the per-face re-tessellation a probe at this point needs. */
  refineRetess(
    at: [number, number, number],
    halfCells: number,
    refine: number,
    normalDev: number,
    maxEdge: number
  ): Promise<RefineRetessFace[]> {
    return this.call({ op: "refineRetess", x: at[0], y: at[1], z: at[2], halfCells, refine, normalDev, maxEdge });
  }

  /** §28 dec. 9 — hand over a re-tessellation for the next `localRefine`. The
   *  buffers are TRANSFERRED (the caller's copies are emptied). */
  setRefineSurface(positions: Float32Array, indices: Uint32Array, faceOfTri: Uint32Array): Promise<void> {
    return this.call(
      { op: "setRefineSurface", positions, indices, faceOfTri },
      [positions.buffer, indices.buffer, faceOfTri.buffer]
    );
  }

  /** A copy of the loaded model's STEP bytes, or null for a mesh import. */
  stepSource(): Promise<Uint8Array | null> {
    return this.call({ op: "stepSource" });
  }

  /** DESIGN §28.6 — the thin-gap scan over the whole part (cached per grid). */
  gapReport(): Promise<GapReport> {
    return this.call({ op: "gapReport" });
  }

  /** DESIGN §28.6 — centres (xyz per cell) and size of the cells that leave
   *  the in-body gaps unresolved. */
  gapCells(): Promise<{ centers: Float32Array; h: number }> {
    return this.call({ op: "gapCells" });
  }

  /** The refined box drawn in place — the part surface clipped to the box, or
   *  the sub grid's own voxel hull — with its field and its displacements. */
  refineOverlay(kind: string, surface: RefineSurface): Promise<RefineOverlay> {
    return this.call({ op: "refineOverlay", kind, surface });
  }

  /** Drop the live refinement (§27 dec. 16 — any input change clears it). */
  clearRefine(): Promise<void> {
    return this.call({ op: "clearRefine" });
  }

  /** Volumetric section payload (nodal field over the full solution grid +
   *  nodal displacements + interior extremes) for the capped section view.
   *  Kinds as in `resultField`, plus "u"|"ux"|"uy"|"uz" (disp-only). */
  sectionVolume(kind: string): Promise<SectionVolume> {
    return this.call({ op: "sectionVolume", kind });
  }

  /** Build-sim bed-peel traction per surface vertex: "peel" = upward lift,
   *  "peelshear" = bed shear. MPa, mesh-independent, uncalibrated indicator. */
  peelField(kind: "peel" | "peelshear"): Promise<Float32Array> {
    return this.call({ op: "peelField", kind });
  }

  /** Build-sim bed-peel as a flat heatmap on the plate: triangle-soup positions
   *  over the footprint + a per-vertex traction (lift or shear, MPa). */
  peelMap(
    kind: "peel" | "peelshear"
  ): Promise<{ positions: Float32Array; values: Float32Array }> {
    return this.call({ op: "peelMap", kind });
  }

  /** Inherent-strain preview: the voxel hull up to build layer `layerMax`, with
   *  a per-vertex source value (0..1 normalised) + edges, peak (MPa) and the
   *  layer count `nz`. */
  inherentStrainVoxels(
    layerMax: number,
    shrinkXy: number,
    shrinkZ: number
  ): Promise<{ hull: Float32Array; values: Float32Array; edges: Float32Array; max: number; nz: number }> {
    return this.call({ op: "inherentStrainVoxels", layerMax, shrinkXy, shrinkZ });
  }

  /** Voxel hull with exact nodal displacements (results-on-voxel-mesh view).
   *  `solidBody` masks it to the Part Topo retained cells — results display
   *  on the optimized shape instead of the original envelope. */
  voxelResults(solidBody = false): Promise<{
    positions: Float32Array;
    displacements: Float32Array;
    edges: Float32Array;
    edgeDisplacements: Float32Array;
  }> {
    return this.call({ op: "voxelResults", solidBody });
  }

  /** Result field per voxel-hull vertex (owning cell's value, flat per cell).
   *  `solidBody` must match the `voxelResults` fetch so values align. */
  voxelResultField(kind: string, solidBody = false): Promise<Float32Array> {
    return this.call({ op: "voxelResultField", kind, solidBody });
  }

  /** Snapshot the current solution under `id` for the Results-view switcher. */
  stashResult(id: string): Promise<void> {
    return this.call({ op: "stashResult", resultId: id });
  }

  /** Make a stashed result the live solution; returns its per-soup-vertex
   *  displacements so the viewport can re-deform in one round-trip. */
  activateResult(id: string): Promise<Float32Array> {
    return this.call({ op: "activateResult", resultId: id });
  }

  /** Drop every stashed result (geometry/grid change — all stale). */
  clearResults(): Promise<void> {
    return this.call({ op: "clearResults" });
  }

  /** Drop all registered multi-load optimization cases (DESIGN §13). */
  clearLoadCases(): Promise<void> {
    return this.call({ op: "clearLoadCases" });
  }

  /** Snapshot the CURRENT BCs as a weighted load case for the multi-load
   *  optimizer. Call after `setBcs` has pushed this step's effective BCs. */
  addLoadCase(weight: number): Promise<void> {
    return this.call({ op: "addLoadCase", weight });
  }

  /** Cumulative orientation transform since import (for project save). */
  transformMatrix(): Promise<number[]> {
    return this.call({ op: "transformMatrix" });
  }

  /** Assemble a `.filasim` project zip (model + manifest + design + results). */
  exportProject(manifest: string, modelEntry: string, includeResults: boolean): Promise<Uint8Array> {
    return this.call({ op: "exportProject", manifest, modelEntry, includeResults });
  }

  /** Phase 1 of open: extract the manifest + rebuild the Model from the embedded
   *  file. STEP-model projects return `stepModel` (the embedded bytes) instead —
   *  the caller tessellates via the meshStep worker and calls `loadMesh`, then
   *  proceeds identically. Either way the caller then pushes settings/
   *  orientation/BCs and calls openProjectRestore. */
  openProjectModel(bytes: ArrayBuffer): Promise<EngineResponses["openProjectModel"]> {
    return this.call({ op: "openProjectModel", bytes }, [bytes]);
  }

  /** Phase 2 of open: restore the design + result buffers into the configured
   *  Model. Returns which results came back. */
  openProjectRestore(): Promise<{ restoredResults: string[]; hasDesign: boolean }> {
    return this.call({ op: "openProjectRestore" });
  }

  /** Final binned density per soup vertex (Density view) — standalone fetch
   *  for restoring a project's design without re-optimizing. */
  vertexDensity(): Promise<Float32Array> {
    return this.call({ op: "vertexDensity" });
  }

  /** Project 3MF in the chosen slicer's flavor. `thumbnail` (PNG bytes) becomes
   *  the plate preview; null falls back to an embedded placeholder. */
  exportThreeMf(slicer: SlicerFlavor, thumbnail?: Uint8Array | null): Promise<Uint8Array> {
    return this.call({ op: "exportThreeMf", slicer, thumbnail: thumbnail ?? null });
  }

  /** Standalone colored 3MF of the active result field, painted into `steps`
   *  discrete Bambu/Orca filament bands. `kind` is the on-screen field, `lo`/`hi`
   *  the active contour min/max, `colors` the per-band `#RRGGBB` ramp (low first). */
  exportColorThreeMf(
    kind: string,
    lo: number,
    hi: number,
    steps: number,
    colors: string[],
    thumbnail?: Uint8Array | null
  ): Promise<Uint8Array> {
    return this.call({
      op: "exportColorThreeMf",
      kind,
      lo,
      hi,
      steps,
      colors,
      thumbnail: thumbnail ?? null,
    });
  }

  /** Modifier-free project 3MF: the part on the plate in the orientation the
   *  analysis ran in, with the walls/shells/infill it assumed. `optimized`
   *  ships the Part Topo body instead of the imported part. */
  exportPositionedThreeMf(
    slicer: SlicerFlavor,
    opts: { baseDensity: number; perimeters: number; topBottomLayers: number; optimized: boolean },
    thumbnail?: Uint8Array | null
  ): Promise<Uint8Array> {
    return this.call({
      op: "exportPositionedThreeMf",
      slicer,
      thumbnail: thumbnail ?? null,
      ...opts,
    });
  }

  exportStls(): Promise<Uint8Array> {
    return this.call({ op: "exportStls" });
  }

  /** Solid topology mode: the single optimized body as one binary STL. */
  exportSolidStl(): Promise<Uint8Array> {
    return this.call({ op: "exportSolidStl" });
  }
}

/** Target slicer for the project 3MF export. "bambu" maps the rectilinear
 *  pattern value to Bambu Studio's renamed "zig-zag"; "prusa" writes the
 *  PrusaSlicer volume/config format. */
export type SlicerFlavor = "orca" | "bambu" | "prusa";

/** Mirrors the wasm PrintedOpts (serialized to JSON in the worker). */
export interface PrintedOptions {
  /** Uniform interior infill in percent — the slicer setting. */
  infillPct: number;
  /** Calibrated pattern law E/E₀ = coeff·ρ^exponent. */
  exponent: number;
  coeff: number;
  perimeters: number;
  lineWidth: number;
  /** Solid top/bottom shells: layers × layer height; 0 = none. */
  topBottomLayers: number;
  layerHeight: number;
  /** Model sparse infill as transversely isotropic (DESIGN §22): stiffer in
   *  the layer plane than along Z, from the measured cubic tensor. False =
   *  the pre-§22 isotropic kernel, bit-for-bit. */
  anisotropic: boolean;
  /** The active infill property set's five TI constants (DESIGN §24).
   *  Omitted = the frozen built-in cubic, bit-for-bit. Ignored when
   *  `anisotropic` is false. */
  tiRatios?: { ezEp: number; gzEp: number; nuP: number; nuPz: number };
}

/** solve() stats plus the as-printed extras. */
export interface PrintedStats extends SolveStats {
  /** Part mass at these print settings (solid skin + infill interior). */
  massGrams: number;
  /** Mass if the part printed fully dense. */
  massSolidGrams: number;
  skinCells: number;
  interiorCells: number;
  /** Cell layers the skin is modeled with. Legacy mode: rounded, minimum 1.
   *  Composite mode: exact wall/h — fractional (and < 1) values are real
   *  and handled by blending. */
  skinLayers: number;
  /** True when the solve used the composite (blended) skin model. */
  compositeSkin: boolean;
}

/** Live per-outer-iteration progress of a modal run. */
export interface ModalProgress {
  outer: number;
  maxOuter: number;
  /** Current Ritz frequency estimates (Hz) for the requested modes. */
  freqs: number[];
}

/** Mirrors the wasm ModalOpts (serialized to JSON in the worker). */
export interface ModalOptions {
  /** Number of natural frequencies / mode shapes to compute (1–20). */
  numModes: number;
  /** true = solid reference (E₀ + full density); false = as-printed. */
  solid: boolean;
  /** Free-free: run unconstrained (soft-anchored), discarding the 6 rigid-body
   *  modes — for a part with no supports. false = constrained. */
  free: boolean;
  /** As-printed model params (ignored when `solid`) — mirror PrintedOptions. */
  infillPct: number;
  exponent: number;
  coeff: number;
  perimeters: number;
  lineWidth: number;
  topBottomLayers: number;
  layerHeight: number;
}

/** Result of a modal run: one entry per computed mode + convergence info. */
export interface ModalAnalysisResult {
  converged: boolean;
  outerIters: number;
  /** Total inner MGCG iterations (≈ multigrid V-cycles) — the dominant cost. */
  totalInnerIters: number;
  seconds: number;
  /** Per mode: the stash id (`modal::mode-i`) and natural frequency in Hz,
   *  ascending. The store builds one ResultEntry per mode from this. */
  modes: { id: string; freqHz: number }[];
}

/** Mirrors the wasm BuildSimOpts (serialized to JSON in the worker). */
export interface BuildSimOptions {
  /** In-plane (XY) per-layer shrink fraction (negative = shrink). */
  shrink: number;
  /** Through-layer (Z) per-layer shrink fraction (transverse isotropy). */
  shrinkZ: number;
  /** Which state to deform the mesh by: off-bed sprung shape or held on bed. */
  state: "released" | "bonded";
  /** Display exaggeration baked into the live preview hull positions. */
  exaggeration: number;
  /** Material yield stress (MPa); >0 enables the plastic step so the released
   *  warp depends on infill density. 0/omitted = pure-elastic (density-blind). */
  yieldStrength?: number;
  /** Locking temperature (°C): Tg amorphous / Tc semi-crystalline. All four
   *  temperatures must be present to enable the temperature ladder; omitting
   *  any keeps the legacy uniform-shrink behavior. */
  tLock?: number;
  /** Bed temperature (°C). */
  tBed?: number;
  /** Chamber/ambient temperature (°C). */
  tChamber?: number;
  /** Final (room) temperature (°C) after removal from the bed. */
  tFinal?: number;
  /** Bed heat-penetration depth in mm (engine default 3.0). */
  decayMm?: number;
}

/** Build-sim stats. `maxDisplacement` is the shown state; bonded/released give
 *  both states' peak, peak* are the bed-peel TRACTION maxima (MPa, uncalibrated). */
export interface BuildSimStats {
  maxDisplacement: number;
  bondedMax: number;
  releasedMax: number;
  peakLift: number;
  peakShear: number;
  layers: number;
  itersMax: number;
  itersMean: number;
  cells: number;
  seconds: number;
  /** True when the sim used the optimized as-printed infill density; false = solid hull. */
  densityAware: boolean;
  /** Coarse build-grid dimensions (distinct from the analysis grid). */
  nx: number;
  ny: number;
  nz: number;
  h: number;
}

/** Mirrors the wasm OptimizeOpts (serialized to JSON in the worker). */
export interface OptimizeOptions {
  /** Target mean interior infill density in percent. */
  budgetPct: number;
  /** Calibrated pattern law E/E₀ = coeff·ρ^exponent — used for evaluation. */
  exponent: number;
  coeff: number;
  perimeters: number;
  lineWidth: number;
  smoothIters: number;
  nBins: number;
  /** Printable density band in percent. */
  floorPct: number;
  capPct: number;
  /** Manual level override in percent; null = auto placement. */
  levelsPct: number[] | null;
  /** Binary (hollow/solid) mode — optimizer runs SIMP-penalized (p=3). */
  binary: boolean;
  /** Solid topology mode — material removal (no skin); budget = retained
   *  volume fraction; output is one optimized shape. Overrides `binary`. */
  solid: boolean;
  /** Solid mode: keep the cells under loads/supports solid (default true). */
  retainBc: boolean;
  /** Self-supporting overhang filter. */
  selfSupport: boolean;
  /** Overhang angle from horizontal in degrees for the self-supporting filter. */
  overhangDeg: number;
  /** Per-modifier sparse_infill_pattern for the export (binary mode). */
  solidPattern: string | null;
  /** "budget" = stiffest at the given mean infill; "match" = lightest design
   *  as stiff as a uniform print at budgetPct (secant on the budget);
   *  "strength" = lightest design whose safety-factor criterion SF_crit (the
   *  lowest smoothed scored cell) meets `sfTarget` on every included load
   *  step (DESIGN §17); "frequency" = stiffest-sounding design at the given
   *  mean infill — maximize the fundamental natural frequency f1 (DESIGN §26).
   *
   *  "frequency" spends the SAME budget as "budget", it just optimizes a
   *  different thing, so it takes one pass and no secant. It is force-free:
   *  only the FIRST load case's supports enter, and forces are ignored. */
  goal: "budget" | "match" | "strength" | "frequency";
  /** Strength goal: required SF_crit (advisory design aid — §17 dec. 8). */
  sfTarget?: number;
  /** Strength goal SF measure: material / layer adhesion / both (§17 dec. 2). */
  sfMeasure?: "material" | "layer" | "both";
  /** Planar symmetry constraint: [nx, ny, nz, c] of the plane n·p = c
   *  (world mm). null = unconstrained. */
  symmetry: number[] | null;
  /** Solid top/bottom shells: layers × layer height; 0 = none. */
  topBottomLayers: number;
  layerHeight: number;
  /** Minimum member size in mm (printability length scale) driving the
   *  density-filter radius; 0 = off (numerical floor only). Resolved from the
   *  store's auto/override before the call. */
  minMemberMm: number;
}

/** Buffer-less status push from the optimize pipeline: which silent stage is
 *  running. Keys mirror the wasm adapter's phase map (filasim-wasm optimize). */
export interface OptPhase {
  phase:
    | "assemble"
    | "reference"
    | "preflight"
    | "sf_eval"
    | "optimize_pass"
    | "binning"
    | "verify"
    | "uniform"
    | "solid_ref"
    | "stress"
    | "regions"
    | "smoothing"
    | "finalize";
  /** Secant pass context (optimize_pass only). */
  pass?: number;
  passes?: number;
}

export interface OptProgress {
  iteration: number;
  maxIter: number;
  /** Outer pass (stiffness-match mode runs several warm-started passes). */
  pass: number;
  passes: number;
  /** Budget the current pass is running at (0..1). */
  budgetNow: number;
  /** Compliance estimate from the (inexact, warm-started) inner solve.
   *  0 under the "frequency" goal, which solves no static case — read `f1Hz`. */
  compliance: number;
  /** Fundamental frequency (Hz) of the current iterate under the "frequency"
   *  goal (DESIGN §26); 0 for every other goal. The live headline there. */
  f1Hz: number;
  /** Total mass fraction of solid (skin + interior). */
  massFrac: number;
  /** Mean infill density over the interior cells. */
  meanInfill: number;
  /** Max per-cell density change of this design update. */
  change: number;
  /** Mean per-cell density change (the convergence signal, threshold 0.005). */
  meanChange: number;
  /** MGCG iterations the inner solve spent this iteration. */
  innerIters: number;
  /** Relative residual the inner solve reached. */
  innerRes: number;
}

export interface OptRegion {
  density: number;
  positions: Float32Array;
  indices: Uint32Array;
}

export interface OptSummary {
  iterations: number;
  converged: boolean;
  bins: { density: number; cells: number }[];
  baseDensity: number;
  regionCount: number;
  massGrams: number;
  massSolidGrams: number;
  massFrac: number;
  /** Achieved mean infill of the binned layout (0..1) — the uniform-print
   *  percentage the comparison references ("vs X% uniform, same weight"). */
  meanInfill: number;
  /** Requested infill budget after printable-floor/cap clamping (0..1). */
  targetInfill: number;
  stiffnessVsSolid: number;
  gainVsUniform: number;
  maxDisplacement: number;
  /** Max |u| of the equal-mass uniform + fully-solid baseline solves (the
   *  optimizer already solved them) — for the Results-view switcher. Present
   *  only when `hasBaselines` (infill modes). */
  uniformMaxDisp?: number;
  solidMaxDisp?: number;
  /** Infill modes expose the uniform + solid baselines as selectable results. */
  hasBaselines?: boolean;
  /** DESIGN §16 dec. 10: an acceleration/gravity step was active, so each design
   *  (optimized / uniform / solid) carries its OWN self-weight in the comparison —
   *  the fully-solid baseline is heavier and sags more. Drives a fine-print note. */
  selfWeight?: boolean;
  /** True when the run was binary (hollow/solid) mode. */
  binary: boolean;
  /** True when the run was solid topology (material-removal) mode. */
  solid: boolean;
  /** Optimization goal of the run. */
  goal: "budget" | "match" | "strength" | "frequency";
  /** Outer passes executed (1 for budget mode). */
  passes: number;
  // ---- frequency mode only (DESIGN §26) ----
  /** Fundamental natural frequency (Hz) of the DELIVERED binned design — the
   *  number to show. */
  f1Hz?: number;
  /** f1 (Hz) of an equal-mass UNIFORM print: what the same material already
   *  bought without optimizing. The gain is only meaningful against this. */
  f1UniformHz?: number;
  /** f1 (Hz) of the optimizer's continuous field, before binning. Unprintable
   *  — diagnostic only. */
  f1DesignHz?: number;
  /** `f1Hz / f1UniformHz − 1`. Can be negative (binning gave back the gain). */
  f1GainVsUniform?: number;
  /** Share of the continuous design's f1 lost to quantization. Large ⇒ more
   *  density levels would help. */
  f1BinningLoss?: number;
  /** Load cases the modal eigenproblem ignored (it is force-free and takes one
   *  support set). > 0 ⇒ the UI must say so. */
  f1IgnoredLoadCases?: number;
  // ---- strength mode only (DESIGN §17) ----
  /** Required SF_crit of the run. */
  sfTarget?: number;
  /** SF_crit of the delivered design (min over included load steps). */
  sfAchieved?: number;
  /** SF_crit of the all-at-cap pre-flight — the best any layout can do. */
  sfBest?: number;
  /** False = target unreachable even at the cap; the delivered design IS the
   *  all-at-cap design and `sfBest` is the honest ceiling (§17 dec. 6). */
  sfFeasible?: boolean;
  /** SF measure the run enforced. */
  sfMeasure?: "material" | "layer" | "both";
  /** Per-step SF_crit of the delivered design (primary step first). */
  sfPerStep?: number[];
  /** Cells below the target on the delivered design (binding region size). */
  bindingCellCount?: number;
  /** Volume share of the binding region in SKIN cells: ≳0.5 reads
   *  "skin-limited — infill can't fix this", else "interior at cap". */
  bindingSkinShare?: number;
  /** Cells the BC singularity exclusion took OUT of the criterion (§20 dec.
   *  5/7) — > 0 means the binding view should show the greyed criterion
   *  field, and that the number ignores the clamp corner on purpose. */
  bcExcludedCells?: number;
  sfTrace?: { budget: number; sf: number }[];
  // ---- match mode only ----
  /** Reference uniform infill the stiffness was matched to (percent). */
  refUniformPct?: number;
  targetCompliance?: number;
  achievedCompliance?: number;
  /** achieved/target − 1; positive = slightly more compliant than target. */
  matchDeviation?: number;
  /** Mass of the uniform reference print (same skin, ref% interior). */
  massUniformRefGrams?: number;
  passTrace?: { budget: number; compliance: number }[];
  seconds: number;
}

export interface OptimizeOutput {
  summary: OptSummary;
  regions: OptRegion[];
  vertexDensity: Float32Array;
  displacements: Float32Array;
}

export const engine = new EngineClient();

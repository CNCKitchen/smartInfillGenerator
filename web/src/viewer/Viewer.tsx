// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 Stefan Hermann (CNC Kitchen) <stefan@cnckitchen.com>

import { useEffect, useRef, useState } from "react";
import { useShallow } from "zustand/shallow";
import { SceneManager } from "./SceneManager";
import {
  sceneEvents,
  useStore,
  refinableResult,
  resultStale,
  type ResultEntry,
  type ProvVal,
} from "../store";
import { RESULT_FIELDS } from "../types";
import { cssBands, cssGradient, jet, ramp } from "./colormaps";
import {
  format,
  unitLabel,
  convertFromCanonical,
  convertToCanonical,
  type QuantityKind,
} from "../units";
import { KIND_DOT } from "../ui/bcmeta";

function union(a: Uint32Array, b: Uint32Array): Uint32Array {
  const s = new Set<number>(a as unknown as number[]);
  for (const t of b) s.add(t);
  return Uint32Array.from(s);
}

function subtract(a: Uint32Array, b: Uint32Array): Uint32Array {
  const s = new Set<number>(a as unknown as number[]);
  for (const t of b) s.delete(t);
  return Uint32Array.from(s);
}

export function Viewer() {
  const canvasRef = useRef<HTMLCanvasElement>(null);
  const wrapRef = useRef<HTMLDivElement>(null);
  const sceneRef = useRef<SceneManager | null>(null);
  const [fps, setFps] = useState(0);

  const tool = useStore((s) => s.tool);
  const brushRadius = useStore((s) => s.brushRadius);

  useEffect(() => {
    const scene = new SceneManager();
    sceneRef.current = scene;
    // Dev-only automation hook: e2e scripts inspect the live scene.
    if (import.meta.env.DEV) {
      (window as unknown as { __sceneMgr: SceneManager }).__sceneMgr = scene;
    }
    scene.onFps = (f) => setFps(f);
    scene.init(canvasRef.current!, {
      onPickPatch: (tris, additive) => {
        const st = useStore.getState();
        const bc = st.bcs.find((b) => b.id === st.activeBcId);
        if (!bc) return;
        st.updateBcTris(bc.id, additive ? union(bc.tris, tris) : subtract(bc.tris, tris));
      },
      onBrush: (tris, erase) => {
        const st = useStore.getState();
        const bc = st.bcs.find((b) => b.id === st.activeBcId);
        if (!bc) return;
        st.updateBcTris(bc.id, erase ? subtract(bc.tris, tris) : union(bc.tris, tris));
      },
      onBrushRadius: (r) => {
        useStore.getState().setBrushRadius(r);
      },
      onPlaceFace: (normal) => {
        void useStore.getState().applyPlaceOnFace(normal);
      },
      onPickDir: (normal) => {
        useStore.getState().applyPickedDir(normal);
      },
      onAutoScale: (autoScale) => {
        useStore.setState({ autoScale });
      },
      onResultRange: (min, max) => {
        // Signed displacement component range → the legend's auto bounds.
        useStore.setState({ fieldRange: { min, max } });
      },
      onSectionMoved: (normal, constant) => {
        useStore.getState().onSectionPlaneMoved(normal, constant);
      },
      onSymmetryMoved: (normal, c) => {
        useStore.getState().onSymmetryPlaneMoved(normal, c);
      },
      onContextLost: (lost) => {
        // The GPU reset (driver hiccup, power event) blanks the viewport for a
        // moment; three.js auto-recovers, so just explain the flash and clear it
        // once back. Guard the clear so a notice raised meanwhile isn't stomped.
        const msg = "Graphics were reset — restoring the 3D view (reload the page if it stays blank).";
        if (lost) useStore.setState({ notice: msg });
        else if (useStore.getState().notice === msg) useStore.setState({ notice: null });
      },
      onLog: (msg) => {
        useStore.getState().logNote(msg);
      },
    });

    sceneEvents.onModelLoaded = (m) => scene.setModel(m);
    sceneEvents.onOrientationPreview = (d) => scene.setOrientationPreview(d);
    sceneEvents.onPatchIdsChanged = (ids) => scene.setPatchIds(ids);
    sceneEvents.onBcsChanged = (bcs, active, inactive) => scene.setBcs(bcs, active, inactive);
    sceneEvents.onAnimateMode = (mode) => scene.setRbmMode(mode);
    sceneEvents.onDisplacements = (d, stats) => scene.setDisplacements(d, stats);
    sceneEvents.onVertexDensity = (d) => scene.setVertexDensity(d);
    sceneEvents.onRegions = (r) => scene.setRegions(r);
    sceneEvents.onViewState = (mode, scale) => scene.setViewState(mode, scale);
    sceneEvents.onVoxelMesh = (hull, edges, density) => scene.setVoxelMesh(hull, edges, density);
    sceneEvents.onBuildGhost = (p) => scene.setBuildGhost(p);
    sceneEvents.onBuildActive = (p, m) => scene.setBuildActive(p, m);
    sceneEvents.onPeelMap = (p, v, max) => scene.setPeelMap(p, v, max);
    sceneEvents.onMeshDensity = (on) => scene.setMeshDensity(on);
    sceneEvents.onMeshFieldColor = (on) => scene.setMeshFieldColor(on);
    sceneEvents.onWireframe = (on) => scene.setWireframe(on);
    sceneEvents.onSmoothShading = (on) => scene.setSmoothShading(on);
    sceneEvents.onFeatureEdges = (on) => scene.setFeatureEdges(on);
    sceneEvents.onCadColors = (c) => scene.setCadColors(c);
    sceneEvents.onBodyHighlight = (tris) => scene.setBodyHighlight(tris);
    sceneEvents.onHiddenBodies = (tris) => scene.setHiddenBodyTris(tris);
    sceneEvents.onBodyGhost = (p) => scene.setBodyGhost(p);
    sceneEvents.onCadEdges = (seg, faceIds) => scene.setFeatureEdgeSegments(seg, faceIds);
    sceneEvents.onOriginalMesh = (p) => scene.setOriginalMesh(p);
    sceneEvents.onEdgeAngle = (deg) => scene.setEdgeAngle(deg);
    sceneEvents.onVoxelCutActive = (on) => scene.setVoxelCutActive(on);
    sceneEvents.onAnimateDeformed = (on) => scene.setDeformAnimate(on);
    sceneEvents.onModalAnim = (on) => scene.setModalAnim(on);
    sceneEvents.onOptShape = (p, i, d) => scene.setOptShape(p, i, d);
    sceneEvents.onResultSolid = (solid) => scene.setResultSolid(solid);
    sceneEvents.captureThumbnail = () => scene.captureThumbnail();
    sceneEvents.onRegionVisibility = (vis) => scene.setRegionVisibility(vis);
    sceneEvents.onScalarField = (v, flip, signed, range) =>
      scene.setScalarField(v, flip ?? false, signed ?? false, range ?? null);
    sceneEvents.onSectionVolume = (data) => scene.setSectionVolume(data);
    // DESIGN §27 — local refinement: the box outline, the refined hull, and the
    // right-click pick that starts one.
    sceneEvents.onRefineBox = (lo, hi) => scene.setRefineBox(lo, hi);
    sceneEvents.onRefineHull = (d) => scene.setRefineHull(d);
    sceneEvents.onRefinePickHandler = (fn) => scene.setRefinePickHandler(fn);
    sceneEvents.onReactionForces = (items) => scene.setReactionForces(items);
    sceneEvents.onDispComponent = (comp) => scene.setDispComponent(comp);
    sceneEvents.onVoxelResult = (p, d, e, ed) => scene.setVoxelResult(p, d, e, ed);
    // §27.6's surface reading is a different FIELD on the same geometry as the
    // STL surface, so the scene draws it the same way — only the values differ.
    sceneEvents.onResultSurface = (s) =>
      scene.setResultSurface(s === "voxel" ? "voxel" : "stl");
    sceneEvents.onLegendRange = (min, max) => scene.setLegendRange(min, max);
    sceneEvents.onShowExtremes = (on, unit) => scene.setShowExtremes(on, unit);
    sceneEvents.onUnitsChanged = () => scene.relabelCallouts();
    sceneEvents.onBandedContour = (on, count) => scene.setBanded(on, count);
    sceneEvents.onSectionState = (on) => scene.setSection(on);
    sceneEvents.onSectionFlip = () => scene.flipSection();
    sceneEvents.onSectionAxis = (a) => scene.setSectionAxis(a);
    sceneEvents.onModelTransformed = (p, bbox) => scene.updateModelPositions(p, bbox);
    sceneEvents.onSymmetry = (enabled, normal, c) => scene.setSymmetry(enabled, normal, c);
    // match the session toggle + count
    scene.setBanded(useStore.getState().bandedContour, useStore.getState().bandCount);

    const obs = new ResizeObserver(() => {
      const el = wrapRef.current;
      if (el) scene.resize(el.clientWidth, el.clientHeight);
    });
    obs.observe(wrapRef.current!);

    return () => {
      obs.disconnect();
      scene.dispose();
    };
  }, []);

  useEffect(() => {
    sceneRef.current?.setTool(tool, brushRadius);
  }, [tool, brushRadius]);

  // Loads/fixtures are structural-workspace concepts: hide their markers in
  // the Build Sim workspace (its physics has no applied loads).
  const appMode = useStore((s) => s.appMode);
  useEffect(() => {
    sceneRef.current?.setBcMarkersEnabled(appMode !== "buildsim");
  }, [appMode]);

  // Hover value probe: a formatter whenever a contour legend is on screen
  // (result fields, density views, mesh-view element density).
  const viewMode = useStore((s) => s.viewMode);
  const resultField = useStore((s) => s.resultField);
  const meshDensity = useStore((s) => s.meshDensity);
  useEffect(() => {
    const scene = sceneRef.current;
    if (!scene) return;
    let fmt: ((v: number) => string) | null = null;
    if (viewMode === "deformed" && resultField !== "reaction") {
      const isDisp =
        resultField === "u" || resultField === "ux" || resultField === "uy" || resultField === "uz";
      if (isDisp) {
        fmt = (v) => fmtDisp(v);
      } else if (resultField.startsWith("sf")) {
        fmt = (v) => `${v.toFixed(2)}×`;
      } else if (resultField === "peel" || resultField === "peelshear") {
        fmt = (v) => fmtField(v, "MPa");
      } else {
        const unit = RESULT_FIELDS.find((f) => f.value === resultField)?.unit ?? "";
        fmt = (v) => fmtField(v, unit);
      }
    } else if (
      viewMode === "density" ||
      viewMode === "infill" ||
      (viewMode === "mesh" && meshDensity)
    ) {
      fmt = (v) => `${(v * 100).toFixed(0)}%`;
    }
    scene.setProbeFormatter(fmt);
  }, [viewMode, resultField, meshDensity]);

  // DESIGN §27 — "Refine here" is offered only while a refinable result is on
  // screen (As-printed / Solid, a stress or SF field, not stale, not the
  // envelope). Installing the handler conditionally is also what keeps the
  // brush/erase right-click from ever colliding with it.
  const canRefine = useStore(refinableResult);
  useEffect(() => {
    const scene = sceneRef.current;
    if (!scene) return;
    if (canRefine) {
      scene.setRefinePickHandler(({ point, clientX, clientY }) => {
        // Offer, don't start: taking the offer zeroes the exaggeration first,
        // and that must not happen on a stray right-click.
        useStore.getState().offerRefine(point, { x: clientX, y: clientY });
      });
    } else {
      scene.setRefinePickHandler(null);
      useStore.getState().closeRefine();
    }
  }, [canRefine]);

  // A refinement is a reading of ONE result through ONE field (§27 dec. 16):
  // switching either drops it rather than leaving numbers that describe
  // something no longer on screen.
  const activeResultId = useStore((s) => s.activeResultId);
  useEffect(() => {
    const r = useStore.getState().refine;
    if (r && (r.resultId !== activeResultId || r.field !== resultField)) {
      useStore.getState().closeRefine();
    }
  }, [activeResultId, resultField]);

  // Drag & drop is handled window-wide in App (overlays above the canvas
  // would otherwise swallow drops).

  return (
    <div className="viewer" ref={wrapRef}>
      <canvas ref={canvasRef} />
      <Provenance />
      <Legend />
      <div className="fpscounter" title="Render frame rate">
        {Math.round(fps)} fps
      </div>
    </div>
  );
}

// ---- result provenance card (top-left overlay) ----

// Mirrors the legend's instrument styling, on the opposite corner: the settings
// the SELECTED result was computed with, plus a staleness caution. In the
// Density/Regions views it pins to the optimized run (those tabs are its).
/** Render a provenance cell: plain string, or a canonical value formatted in the
 *  live display unit (with optional prefix/suffix around it). */
function fmtProv(v: ProvVal): string {
  if (typeof v === "string") return v;
  return `${v.prefix ?? ""}${format(v.v, v.kind)}${v.suffix ?? ""}`;
}

function Provenance() {
  const s = useStore(
    useShallow((st) => ({
      results: st.results,
      activeResultId: st.activeResultId,
      resultEpochs: st.resultEpochs,
      viewMode: st.viewMode,
    }))
  );
  useStore((st) => st.unitRev); // reformat unit-bearing rows on a unit change
  let entry: ResultEntry | undefined;
  if (s.viewMode === "deformed") entry = s.results.find((r) => r.id === s.activeResultId);
  else if (s.viewMode === "density" || s.viewMode === "infill")
    entry = s.results.find((r) => r.kind === "optimized");
  if (!entry) return null;
  const stale = resultStale(entry, s.resultEpochs);
  return (
    <div className="provenance">
      <div className="legendtitle">{entry.provTitle}</div>
      <div className="provrows">
        {entry.provRows.map(([k, v]) => (
          <div className="provrow" key={k}>
            <span>{k}</span>
            <b>{fmtProv(v)}</b>
          </div>
        ))}
      </div>
      {!entry.converged && <div className="provnote">unconverged — indicative only</div>}
      {stale && (
        <div className="provstale">⚠ Inputs changed — re-run from the Solve / Optimize step.</div>
      )}
    </div>
  );
}

// ---- color-scale legend overlay ----

// Legend bars derive from the SAME colormaps that paint the surface and the
// GPU LUT (see ./colormaps) — they can't drift apart.
const JET_GRADIENT = cssGradient(jet);
// Safety factor: red marks the LOW (critical) end of the scale.
const JET_GRADIENT_FLIP = cssGradient(jet, true);
const RAMP_GRADIENT = cssGradient(ramp);

function fmtDisp(mm: number): string {
  // Length/displacement in the active unit (mm↔µm / in↔mil auto-scale lives in
  // the registry). Sign-aware so −0.34 mm never renders as "−340 µm".
  return format(mm, "length");
}

/** Map a RESULT_FIELDS unit tag ("mm" | "MPa" | "") to its quantity kind.
 *  Displacement is length; stress fields (and bed-peel traction) are stress;
 *  the dimensionless rest are strain. */
function fieldKind(unit: string): QuantityKind {
  return unit === "MPa" ? "stress" : unit === "mm" ? "length" : "strain";
}

function fmtField(v: number, unit: string): string {
  return format(v, fieldKind(unit));
}

/** Click-to-edit legend bound: shows the formatted value, becomes an input.
 *  `value` is CANONICAL; the user edits in the active DISPLAY unit and the typed
 *  value is converted back to canonical on commit (round-trip invariant — the
 *  canonical store value is never overwritten by a re-rounded display number).
 *  `kind` null = dimensionless (safety factor): no conversion. */
function EditableBound({
  value,
  display,
  hint,
  kind,
  onCommit,
}: {
  value: number;
  display: string;
  hint: string;
  kind: QuantityKind | null;
  onCommit: (v: number) => void;
}) {
  const [editing, setEditing] = useState(false);
  const [text, setText] = useState("");
  const commit = () => {
    setEditing(false);
    const v = parseFloat(text);
    if (Number.isFinite(v)) onCommit(kind ? convertToCanonical(v, kind) : v);
  };
  if (!editing) {
    return (
      <span
        className="legendedit"
        title={`Click to set (${hint})`}
        onClick={() => {
          const disp = kind ? convertFromCanonical(value, kind) : value;
          setText(String(Number(disp.toPrecision(4))));
          setEditing(true);
        }}
      >
        {display}
      </span>
    );
  }
  return (
    <input
      className="legendinput"
      autoFocus
      value={text}
      onChange={(e) => setText(e.target.value)}
      onBlur={commit}
      onKeyDown={(e) => {
        if (e.key === "Enter") commit();
        if (e.key === "Escape") setEditing(false);
      }}
    />
  );
}

/** How the fixed value callouts work — shown under any contour legend.
 *  Stacked one line per mode so the legend stays narrow. */
function CalloutHelp() {
  return (
    <div className="legendnote callouthelp">
      <b>Pin values</b>
      <span>Ctrl-click → point</span>
      <span>Shift-drag → highest</span>
      <span>Alt-drag → lowest</span>
      <span>Esc clears</span>
    </div>
  );
}

function Legend() {
  const viewMode = useStore((s) => s.viewMode);
  const stats = useStore((s) => s.stats);
  const autoScale = useStore((s) => s.autoScale);
  const deformScale = useStore((s) => s.deformScale);
  const setDeformScale = useStore((s) => s.setDeformScale);
  const showExtremes = useStore((s) => s.showExtremes);
  const setShowExtremes = useStore((s) => s.setShowExtremes);
  const optSummary = useStore((s) => s.optSummary);
  const voxelInfo = useStore((s) => s.voxelInfo);
  const resultField = useStore((s) => s.resultField);
  const fieldRange = useStore((s) => s.fieldRange);
  const legendMin = useStore((s) => s.legendMin);
  const legendMax = useStore((s) => s.legendMax);
  const setLegendRange = useStore((s) => s.setLegendRange);
  const fitLegend = useStore((s) => s.fitLegend);
  /** A refinement with something drawn: "fit" then means the box (§27 dec. 15). */
  const refineOn = useStore((s) => s.refine?.range != null);
  const bandedContour = useStore((s) => s.bandedContour);
  const toggleBandedContour = useStore((s) => s.toggleBandedContour);
  const bandCount = useStore((s) => s.bandCount);
  const setBandCount = useStore((s) => s.setBandCount);
  const smoothStress = useStore((s) => s.smoothStress);
  const setSmoothStress = useStore((s) => s.setSmoothStress);
  const materialStress = useStore((s) => s.materialStress);
  const surfaceRecovery = useStore((s) => s.surfaceRecovery);
  const setSurfaceRecovery = useStore((s) => s.setSurfaceRecovery);
  const setMaterialStress = useStore((s) => s.setMaterialStress);
  const results = useStore((s) => s.results);
  const activeResultId = useStore((s) => s.activeResultId);
  const reactionForces = useStore((s) => s.reactionForces);
  // Re-render the legend (labels + bounds) whenever the unit selection changes.
  useStore((s) => s.unitRev);

  // Show whenever a result is on screen — a live solve (stats) OR a result
  // restored from a project (no stats, but an active entry carries the data).
  if (viewMode === "deformed" && (stats || activeResultId)) {
    // |u| fallback bound before the scene reports its range: the live solve
    // stat, else the active restored result's stored max.
    const activeEntry = results.find((r) => r.id === activeResultId);
    const fallbackMax = stats?.maxDisplacement ?? activeEntry?.maxDisplacement ?? 0;
    // The active result's kind spans several load steps → the scale is held
    // fixed across them; offer a "fit" to rescale to the step on screen.
    const multiStep =
      !!activeEntry && results.filter((r) => r.kind === activeEntry.kind).length > 1;
    const total = autoScale * deformScale;
    const totalLabel = total >= 9.5 ? `×${Math.round(total)}` : `×${total.toFixed(1)}`;
    const exaggerationLine = (
      <div className="legendnote">
        exaggerated{" "}
        <EditableBound
          value={total}
          display={totalLabel}
          hint="total ×, 0 = undeformed"
          kind={null}
          onCommit={(v) =>
            setDeformScale(Math.min(10, Math.max(0, v / Math.max(autoScale, 1e-9))))
          }
        />
        {deformScale === 0 ? " (undeformed)" : ""}
      </div>
    );
    // Reaction forces: no contour — a per-support table (|F| + components,
    // |M| + components) replaces the gradient bar. Arrows carry the picture.
    if (resultField === "reaction") {
      const num = (v: number, kind: QuantityKind) => {
        const d = convertFromCanonical(v, kind);
        return Math.abs(d) >= 100 ? d.toFixed(0) : Number(d.toPrecision(3)).toString();
      };
      return (
        <div className="legend legendreaction">
          <div className="legendtitle">Reaction forces</div>
          {(!reactionForces || reactionForces.length === 0) && (
            <div className="legendnote">
              no support reactions — this result has no solved analysis step on the current mesh
            </div>
          )}
          {reactionForces?.map((r) => (
            <div className="reactionrow" key={r.bcId}>
              <div className="reactionname">
                <span className="reactiondot" style={{ background: KIND_DOT[r.kind] }} />
                {r.name}
              </div>
              <table className="reactiontable">
                <thead>
                  <tr>
                    <th></th>
                    <th>total</th>
                    <th>X</th>
                    <th>Y</th>
                    <th>Z</th>
                  </tr>
                </thead>
                <tbody>
                  <tr>
                    <td>F ({unitLabel("force")})</td>
                    <td>{num(Math.hypot(...r.force), "force")}</td>
                    <td>{num(r.force[0], "force")}</td>
                    <td>{num(r.force[1], "force")}</td>
                    <td>{num(r.force[2], "force")}</td>
                  </tr>
                  <tr>
                    <td>M ({unitLabel("moment")})</td>
                    <td>{num(Math.hypot(...r.moment), "moment")}</td>
                    <td>{num(r.moment[0], "moment")}</td>
                    <td>{num(r.moment[1], "moment")}</td>
                    <td>{num(r.moment[2], "moment")}</td>
                  </tr>
                </tbody>
              </table>
            </div>
          ))}
          {reactionForces && reactionForces.length > 0 && (
            <div className="legendnote">
              force each support exerts on the part · moment about the support centroid
            </div>
          )}
          {exaggerationLine}
        </div>
      );
    }
    const def = RESULT_FIELDS.find((f) => f.value === resultField);
    const isDispComp = resultField === "ux" || resultField === "uy" || resultField === "uz";
    // Build-sim bed-peel reaction fields (engine-fetched, in newtons) — not in
    // RESULT_FIELDS, so handle their label/unit explicitly.
    const isPeel = resultField === "peel" || resultField === "peelshear";
    const peelLabel = resultField === "peel" ? "Bed peel — lift (+Z)" : "Bed shear";
    // Engine-fetched stress/strain/safety/peel field (NOT a displacement quantity).
    const isField = resultField !== "u" && !isDispComp && (!!def || isPeel) && !!fieldRange;
    const isSf = resultField.startsWith("sf");
    const unit = isPeel ? "MPa" : isField ? def!.unit : "mm"; // displacement (|u| or component) is mm
    // Every displacement plot (|u| anchored at 0, or a signed component) takes
    // its bounds from the scene-reported range so the legend follows the ACTIVE
    // result; the solve stat is only a first-paint fallback before the report.
    const autoMin = isField ? fieldRange!.min : fieldRange?.min ?? 0;
    const autoMax = isField ? fieldRange!.max : fieldRange?.max ?? fallbackMax;
    const effMin = legendMin ?? autoMin;
    const effMax = legendMax ?? autoMax;
    const overridden = legendMin !== null || legendMax !== null;
    const fmt = (v: number) => (isSf ? v.toFixed(2) : isField ? fmtField(v, unit) : fmtDisp(v));
    // Field kind for the editable bounds' display↔canonical round-trip (null =
    // dimensionless safety factor).
    const kind: QuantityKind | null = isSf ? null : isField ? fieldKind(unit) : "length";
    const hint = isSf ? "factor" : unitLabel(kind!);
    return (
      <div className="legend">
        <div className="legendtitle">
          {isPeel ? peelLabel : isField || isDispComp ? def!.label : "Displacement |u|"}
        </div>
        <div className="legendbody">
          <div
            className="legendbar legendbarclick"
            style={{
              background: bandedContour
                ? cssBands(jet, isSf, bandCount)
                : isSf
                  ? JET_GRADIENT_FLIP
                  : JET_GRADIENT,
            }}
            onClick={() => toggleBandedContour()}
            onWheel={(e) => {
              e.stopPropagation();
              // Scroll up = more bands, down = fewer (turns banding on).
              setBandCount(bandCount + (e.deltaY < 0 ? 1 : -1));
            }}
            title={
              bandedContour
                ? `${bandCount} contour bands — scroll to change, click for smooth`
                : "Click: switch to banded (discrete contour) shading"
            }
          />
          <div className="legendlabels">
            <EditableBound
              value={effMax}
              display={fmt(effMax)}
              hint={hint}
              kind={kind}
              onCommit={(v) => setLegendRange(effMin, v)}
            />
            <span>{fmt((effMin + effMax) / 2)}</span>
            <EditableBound
              value={effMin}
              display={fmt(effMin)}
              hint={hint}
              kind={kind}
              onCommit={(v) => setLegendRange(v, effMax)}
            />
          </div>
        </div>
        {(multiStep || overridden || refineOn) && (
          <button
            className="legendreset"
            onClick={() => fitLegend()}
            title={
              refineOn
                ? "Rescale the color range to the REFINED BOX. The part around it is ghosted, and its range is far wider — both surfaces share one scale (§27), so this rescales them together."
                : "Rescale the color range to fit what's visible now. Otherwise the scale holds fixed across load steps so they compare directly."
            }
          >
            ⤢ fit to {refineOn ? "the box" : "visible"}
          </button>
        )}
        {bandedContour && (
          <div className="legendnote">{bandCount} bands · scroll bar to adjust</div>
        )}
        <label className="legendcheck">
          <input
            type="checkbox"
            checked={showExtremes}
            onChange={(e) => setShowExtremes(e.target.checked)}
          />
          <span>mark min / max</span>
        </label>
        {isField && !isPeel && (
          <label className="legendcheck">
            <input
              type="checkbox"
              checked={smoothStress}
              onChange={(e) => setSmoothStress(e.target.checked)}
            />
            <span>smoothed (nodal average)</span>
          </label>
        )}
        {isField && !isPeel && (
          <label
            className="legendcheck"
            title="Report the true material stress at boundary (cut) cells instead of the occupancy-scaled value — removes the staircase stripes on curved skins. Safety factor unchanged."
          >
            <input
              type="checkbox"
              checked={materialStress}
              onChange={(e) => setMaterialStress(e.target.checked)}
            />
            <span>material stress (decouple occupancy)</span>
          </label>
        )}
        {isField && !isPeel && (
          <label
            className="legendcheck"
            title="Replace each boundary cell's own reading with a patch fit of the clean interior around it. Removes the staircase from the surface, but the fit is degree-1: it reads a stress CONCENTRATION low, so the picture is the conservative one with this off. The mesh-stability band is measured from the recovered field either way."
          >
            <input
              type="checkbox"
              checked={surfaceRecovery}
              onChange={(e) => setSurfaceRecovery(e.target.checked)}
            />
            <span>surface recovery (mesh-stable, reads peaks low)</span>
          </label>
        )}
        {isSf && (
          <div className="legendnote">allowable scales with E(ρ) — red marks the critical low</div>
        )}
        {isField && !isSf && !isPeel && (
          <div className="legendnote">
            {smoothStress
              ? "nodal-averaged, evaluated on the surface"
              : "cell-center values — voxel-edge peaks are approximate"}
          </div>
        )}
        {isPeel && (
          <div className="legendnote">
            bed traction (force ÷ area, mesh-independent) · uncalibrated · first layers
          </div>
        )}
        {resultField === "svm" && (
          <div className="legendnote">signed — red = tension, blue = compression</div>
        )}
        {isDispComp && (
          <div className="legendnote">signed component — red = +, blue = −</div>
        )}
        {exaggerationLine}
        <CalloutHelp />
      </div>
    );
  }
  if ((viewMode === "density" || viewMode === "infill") && optSummary) {
    return (
      <div className="legend">
        <div className="legendtitle">Infill density</div>
        <div className="legendbody">
          <div className="legendbar" style={{ background: RAMP_GRADIENT }} />
          <div className="legendlabels">
            <span>≥80%</span>
            <span>40%</span>
            <span>0%</span>
          </div>
        </div>
        {viewMode === "infill" && (
          <div className="legendnote">solid color = modifier region</div>
        )}
        <CalloutHelp />
      </div>
    );
  }
  if (viewMode === "mesh" && voxelInfo) {
    return <MeshLegend />;
  }
  return null;
}

/** Mesh-view legend: grid stats + the element-density plot toggle. */
function MeshLegend() {
  const voxelInfo = useStore((s) => s.voxelInfo)!;
  const meshDensity = useStore((s) => s.meshDensity);
  const setMeshDensity = useStore((s) => s.setMeshDensity);
  const perimeters = useStore((s) => s.perimeters);
  const lineWidth = useStore((s) => s.lineWidth);
  const optSummary = useStore((s) => s.optSummary);
  useStore((s) => s.unitRev); // re-render on unit change
  return (
    <div className="legend">
      <div className="legendtitle">Analysis mesh</div>
      <div className="legendnote">
        {voxelInfo.solid.toLocaleString()} voxels
        <br />
        h = {format(voxelInfo.h, "length")}
        <br />
        {voxelInfo.nx}×{voxelInfo.ny}×{voxelInfo.nz} grid
      </div>
      <label className="legendcheck">
        <input
          type="checkbox"
          checked={meshDensity}
          onChange={(e) => setMeshDensity(e.target.checked)}
        />
        <span>element density</span>
      </label>
      {meshDensity && (
        <div className="legendbody">
          <div className="legendbar" style={{ background: RAMP_GRADIENT }} />
          <div className="legendlabels">
            <span>100%</span>
            <span>50%</span>
            <span>0%</span>
          </div>
        </div>
      )}
      <div className="legendnote">
        {meshDensity ? (
          <>
            skin ({format(perimeters * lineWidth, "length")} wall) = 100%
            <br />
            interior = {optSummary ? "optimized density" : "infill setting"}
          </>
        ) : (
          <>skin = {format(perimeters * lineWidth, "length")} wall</>
        )}
      </div>
      {meshDensity && <CalloutHelp />}
    </div>
  );
}

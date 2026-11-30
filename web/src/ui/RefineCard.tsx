// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 Stefan Hermann (CNC Kitchen) <stefan@cnckitchen.com>

// DESIGN §27 — the local-refinement card: a floating instrument anchored to the
// point that was right-clicked, holding the box controls, the reading and the
// two diagnostics that say whether the reading may be believed.
//
// It is a READING, not a result: nothing here is stashed, saved or fed back
// into the safety factor the dock reports (§27 dec. 17).

import { useEffect, useRef } from "react";
import { useShallow } from "zustand/shallow";
import {
  REFINE_CELL_CAP,
  REFINE_HALF_MAX,
  REFINE_HALF_MIN,
  REFINE_TIERS,
  refineHeadline,
  refineHeadlineKind,
  surfaceRefineBlockedReason,
  useStore,
  type RefineTier,
} from "../store";
import type {
  RefineDeep,
  RefineDeepField,
  RefineField,
  RefineGap,
  RefineMode,
  RefineShellField,
} from "../engine/EngineProtocol";
import { format } from "../units";
import { MMB, MmbButton, useMmbConfirm } from "./mmb";

/** Card width; the position is clamped so it never leaves the viewport. */
const W = 296;
/** Gap from the viewport edge when docked. */
const PAD = 12;

/** Left edge of the 3D view — where the card docks before anyone drags it. Not
 *  on the picked point: the box is what the user is looking at, and a panel
 *  anchored to it lands squarely on top of it. Left, because the legend and the
 *  view-mode buttons own the top and the right. */
function dockLeft(): number {
  const view = document.querySelector(".viewer")?.getBoundingClientRect();
  return Math.max(PAD, Math.min((view?.left ?? 0) + PAD, window.innerWidth - W - PAD));
}

function label(kind: string): string {
  return kind === "sf" ? "Safety factor" : kind === "vm" ? "von Mises" : "σ₁ (max principal)";
}

/** Stresses go through the display-unit registry so the card reads in whatever
 *  unit the rest of the app is in; a safety factor is dimensionless. */
function stress(v: number): string {
  return format(v, "stress");
}

function quantity(kind: string, v: number): string {
  return kind === "sf" ? `${v.toFixed(2)}×` : stress(v);
}

function value(f: RefineField): string {
  return quantity(f.kind, f.value);
}

function globalValue(f: { kind: string; global: number }): string {
  if (!Number.isFinite(f.global)) return "—";
  return quantity(f.kind, f.global);
}

function delta(f: { deltaPct: number }): string {
  if (!Number.isFinite(f.deltaPct)) return "";
  return `${f.deltaPct >= 0 ? "+" : ""}${f.deltaPct.toFixed(1)} %`;
}

/** §27.6 — the three methods, their labels and what each actually does. The
 *  descriptions are the tooltips, and they are written to be read: a picker that
 *  offers "surface" without saying it is a different convention invites the
 *  reader to assume it is simply the better number. */
const MODES: { id: RefineMode; label: string; title: string }[] = [
  {
    id: "voxel",
    label: "Voxel",
    title:
      "Re-voxelize the box at h/N and re-solve it. The validated path: it adds real resolution where the print-size cells have none.",
  },
  {
    id: "surface",
    label: "Surface",
    title:
      "No solve. Reads the existing displacement field on the part's own CAD triangles, with the traction-free condition imposed exactly on the outer surface. Instant, and it removes the staircase — but it cannot resolve a feature the analysis mesh missed.",
  },
  {
    id: "both",
    label: "Both",
    title:
      "Re-solve the box, then read the surface off its field. NOTE: measured against the Ansys fillet reference, the surface reading overshoots by 10-20% on a refined mesh — this is the least trustworthy combination at a stress concentration. Use it to compare, not to quote.",
  },
];

/** The headline for a SURFACE reading (§27.6).
 *
 *  Three things have to be on screen next to the number, because all three are
 *  ways a reader would otherwise over-trust it:
 *
 *  - it is measured on the part's own CAD surface with σ·n = 0 imposed, in
 *    SOLID material — so on an as-printed result it reads higher than the cell
 *    field by roughly the wall/homogenized stiffness ratio, and the two are not
 *    interchangeable;
 *  - in `surface` mode nothing was re-solved, so a feature the analysis mesh
 *    cannot see is still invisible;
 *  - the value is an extreme over thousands of elements, so the robust
 *    percentile is shown beside it whenever the two differ materially. */
function shellReading(f: RefineShellField, mode: RefineMode, gapFlag: boolean) {
  const spread =
    Number.isFinite(f.robust) && Math.abs(f.value) > 1e-12
      ? Math.abs((f.value - f.robust) / f.value)
      : 0;
  return (
    <div className={`refinemain${gapFlag ? " provisional" : ""}`}>
      <div className="refinequant">
        {label(f.kind)} · on the part surface{gapFlag && " · likely reads low"}
      </div>
      <div className="refinevalue">
        {quantity(f.kind, f.value)}
        {spread > 0.05 && (
          <span className="refinerange"> ← {quantity(f.kind, f.robust)}</span>
        )}
      </div>
      <div className="refinevs">
        cells read {globalValue({ kind: f.kind, global: f.global })} · <b>{delta(f)}</b>
      </div>
      {spread > 0.05 && (
        <div className="refinequote">
          peak → 99.9th percentile: the headline rests on a handful of elements. Quote the
          percentile unless the peak element is the one you mean.
        </div>
      )}
      <div className="refinequote">
        {mode === "surface"
          ? "Read off the GLOBAL solution, at print resolution — where this reading is measurably closer than the cells at a concentration."
          : "Read off the REFINED box — the range where the surface reading was measured to overshoot by 10–20 %. Treat as an upper bound."}{" "}
        Solid wall material, traction-free surface: on an as-printed result this reads above the
        cell field by design.
      </div>
    </div>
  );
}

/** DESIGN §28.6 dec. 18: the analysis grid has fewer than three cells across
 *  a gap inside the part in this box. The global model then does not contain
 *  the notch the box resolves (at most placements it fills the gap in), so the
 *  box is driven by the wrong field and reads LOW, by up to half on the
 *  measured notch — and no box diagnostic sees it. The card leads with that
 *  and with the fix. */
function gapWarning(g: RefineGap) {
  return (
    <div className="refinewarn">
      <b>Likely reads low.</b> The voxel grid has {(g.cellsAcross ?? 0).toFixed(1)} voxels across a{" "}
      {format(g.widthMm ?? 0, "length")} gap here
      {g.bridged ? " and fills it in" : ""}, so the box is driven by a model that does not contain
      this notch. Set the voxel size to <b>{format(g.resolvingH ?? 0, "length")} or less</b> and
      solve again.
    </div>
  );
}

/** A curvature radius past 10⁴ box cells is a flat face read through float
 *  noise (a planar STL facet came back as 26,705,148 cells), not a radius. */
function isFlat(rhoCells: number | null): boolean {
  return rhoCells === null || rhoCells >= 1e4;
}

/** The headline for a §28 DEEP-PROBE reading: A1eq on the part surface in the
 *  deepest box, with what the card must not let a reader miss — how many box
 *  cells span the feature radius, whether a nested box ran, and, when the
 *  feature is still under-resolved, the interval and which end to quote. The
 *  box's own cell extreme sits underneath, labelled: it errs the other way. */
function deepReading(d: RefineDeep, f: RefineDeepField, faceOk: boolean, gapFlag: boolean) {
  const last = d.levels[d.levels.length - 1];
  const sf = f.kind === "sf";
  const rho =
    isFlat(last.rhoCells)
      ? "flat surface"
      : `${last.rhoCells!.toFixed(1)} cells per radius (ρ ≈ ${(last.rhoMm ?? 0).toFixed(2)} mm)`;
  const facets = d.facets;
  // A mesh file gets its own line: there it is not only "can over-read" —
  // §29.5 measured −33 … +27 % on coarse STL facets, both directions.
  const facetLine = !d.stepImport
    ? "read on the mesh file's own facets, where it is not validated: on coarse facets it was off by −33 … +27 % in testing. For stress analysis, import the part as STEP."
    : d.surface === "retessellated" && facets && !("skipped" in facets)
      ? `read on ${facets.faces} re-tessellated CAD face${facets.faces === 1 ? "" : "s"} (facets ≤ the box cell)`
      : d.surfaceNote
        ? `read on the imported facets: ${d.surfaceNote}`
        : facets && "skipped" in facets
          ? `read on the imported facets — ${facets.skipped}. A deep box can over-read a faceted fillet.`
          : facets && facets.faces === 0
            ? "the imported facets are already finer than the box cell"
            : "read on the imported facets — a deep box can over-read a faceted fillet";
  return (
    <div className={`refinemain${faceOk && !gapFlag ? "" : " provisional"}`}>
      <div className="refinequant">
        {label(f.kind)} · on the part surface{gapFlag && " · likely reads low"}
      </div>
      <div className="refinevalue">
        {f.interval ? (
          <>
            {quantity(f.kind, f.interval[0])}
            <span className="refinerange"> → {quantity(f.kind, f.interval[1])}</span>
          </>
        ) : (
          quantity(f.kind, f.value)
        )}
      </div>
      <div className="refinevs">
        global read {globalValue(f)} · <b>{delta(f)}</b>
      </div>
      {f.interval && (
        <div className="refinequote">
          The feature is under-resolved even here ({rho}; the reading is validated from{" "}
          {d.gateCells}): <b>quote {sf ? "the lower" : "the upper"} value</b>.
        </div>
      )}
      <div className="refinequote">
        Surface recovery (A1eq) · {gapFlag ? "not resolved: see above" : rho} · box h{" "}
        {last.h.toFixed(3)} mm · {d.levels.length === 2 ? "refined twice" : "refined once"}
        {d.gateFired && d.levels.length === 1 && " — the finer box could not run"}
      </div>
      <div className="refinequote">{facetLine}</div>
      {/* §28 dec. 7, released by §28.7's pass: the band, only on a reading
          made the way the validation made them — the grid resolves every gap
          in the box, the feature is resolved, the cut faces agree, and the
          surface is CAD-accurate (re-tessellated, or already finer). */}
      {!gapFlag &&
        faceOk &&
        !f.interval &&
        (d.surface === "retessellated" || (facets && !("skipped" in facets) && facets.faces === 0)) && (
          <div className="refinequote">
            Validated within −5 … +6 % of reference solutions on the stressbench parts (DESIGN §28.7).
          </div>
        )}
    </div>
  );
}

/** The right-click menu. Its only job is to be a confirmation step: taking the
 *  offer drops the displacement exaggeration to 0, and that is not something a
 *  stray right-click on the model should do. */
export function RefineMenu() {
  const offer = useStore((s) => s.refineOffer);
  const deformed = useStore((s) => s.deformScale !== 0);
  useEffect(() => {
    if (!offer) return;
    // Any press OUTSIDE the menu closes it (including the next right-click).
    // Tested on the target rather than relying on stopPropagation: this is a
    // window-level native listener, well above where React dispatches.
    const dismiss = (e: PointerEvent) => {
      if ((e.target as HTMLElement | null)?.closest(".refinemenu")) return;
      useStore.getState().dismissRefineOffer();
    };
    const onKey = (e: KeyboardEvent) => {
      if (e.key === "Escape") useStore.getState().dismissRefineOffer();
    };
    window.addEventListener("pointerdown", dismiss);
    document.addEventListener("keydown", onKey);
    return () => {
      window.removeEventListener("pointerdown", dismiss);
      document.removeEventListener("keydown", onKey);
    };
  }, [offer]);
  if (!offer) return null;
  const left = Math.min(offer.screen.x + 2, window.innerWidth - 190);
  const top = Math.min(offer.screen.y + 2, window.innerHeight - 80);
  return (
    <div className="refinemenu" style={{ left, top }}>
      <MmbButton
        mmb="Refine here"
        priority={MMB.popup}
        onClick={() => void useStore.getState().beginRefine(offer.at, offer.screen)}
      >
        Refine here
      </MmbButton>
      {deformed && (
        <div className="refinemenunote">shows the part undeformed while refining</div>
      )}
    </div>
  );
}

export function RefineCard() {
  const s = useStore(
    useShallow((s) => ({
      refine: s.refine,
      resultField: s.resultField,
      setRefineBox: s.setRefineBox,
      setRefineTier: s.setRefineTier,
      setRefineMode: s.setRefineMode,
      setRefineSurface: s.setRefineSurface,
      setRefineCardPos: s.setRefineCardPos,
      runRefine: s.runRefine,
      closeRefine: s.closeRefine,
      surfaceBlocked: surfaceRefineBlockedReason(s),
    }))
  );
  const r = s.refine;
  const ref = useRef<HTMLDivElement>(null);
  // While a reading is on the card the middle button does nothing: it must
  // not fall through to the station's Solve behind it. (Before the reading,
  // the run button below is the target.) Esc / ✕ close the card.
  useMmbConfirm({ when: !!r?.result, priority: MMB.card, label: "Local refinement", enabled: false });

  // Mouse wheel over the card resizes the box (§27 dec. 3 — slider AND wheel).
  // Non-passive so the page never scrolls under it.
  useEffect(() => {
    const el = ref.current;
    if (!el || !r) return;
    const onWheel = (e: WheelEvent) => {
      e.preventDefault();
      void useStore
        .getState()
        .setRefineBox(useStore.getState().refine!.halfCells + (e.deltaY < 0 ? 1 : -1));
    };
    el.addEventListener("wheel", onWheel, { passive: false });
    return () => el.removeEventListener("wheel", onWheel);
  }, [r]);

  useEffect(() => {
    if (!r) return;
    const onKey = (e: KeyboardEvent) => {
      if (e.key === "Escape") useStore.getState().closeRefine();
    };
    document.addEventListener("keydown", onKey);
    return () => document.removeEventListener("keydown", onKey);
  }, [r]);

  if (!r) return null;
  const head = refineHeadlineKind(s.resultField);
  const res = r.result;
  const f = res?.fields.find((x) => x.kind === head) ?? null;
  const shell = res?.shell ?? null;
  const shellField = shell?.fields.find((x) => x.kind === head) ?? null;
  const deep = res?.deep ?? null;
  const deepField = deep?.fields.find((x) => x.kind === head) ?? null;
  // §28.6: a gap in this box the analysis grid does not resolve.
  const gap = res?.gap?.flagged ? res.gap : null;
  // A surface reading voxelizes nothing, so the cell cap does not apply to it.
  const over = (r.plan?.overCap ?? false) && r.mode !== "surface";
  const left = Math.max(PAD, Math.min(r.card?.x ?? dockLeft(), window.innerWidth - W - PAD));
  // Undragged, the card is anchored by its BOTTOM edge: it grows upward as the
  // result fills it in, instead of running off the screen the way a top anchor
  // measured before the run does. Dragged, the top is honoured but clamped, and
  // `max-height` keeps a tall card inside the window either way.
  const place: React.CSSProperties =
    r.card === null
      ? { bottom: PAD }
      : { top: Math.max(PAD, Math.min(r.card.y, window.innerHeight - 60)) };

  // Drag by the header. Pointer capture, so it keeps tracking over the canvas
  // (which would otherwise swallow the move as an orbit).
  const onDragStart = (e: React.PointerEvent) => {
    if ((e.target as HTMLElement).closest("button")) return;
    const box = ref.current?.getBoundingClientRect();
    if (!box) return;
    const dx = e.clientX - box.left;
    const dy = e.clientY - box.top;
    const el = e.currentTarget as HTMLElement;
    el.setPointerCapture(e.pointerId);
    const move = (ev: PointerEvent) =>
      s.setRefineCardPos({ x: ev.clientX - dx, y: ev.clientY - dy });
    const up = () => {
      el.removeEventListener("pointermove", move);
      el.removeEventListener("pointerup", up);
    };
    el.addEventListener("pointermove", move);
    el.addEventListener("pointerup", up);
  };

  return (
    <div className="refinecard" ref={ref} style={{ left, ...place, width: W }}>
      <div className="refinehead" onPointerDown={onDragStart} title="Drag to move">
        <span className="refinetitle">Local refinement</span>
        <button className="refineclose" onClick={s.closeRefine} title="Close (Esc)">
          ✕
        </button>
      </div>

      {/* ---- how it is read (§27.6) ---- */}
      <div className="refinerow">
        <label>Method</label>
        <div className="refinetiers">
          {MODES.map((m) => (
            <button
              key={m.id}
              className={m.id === r.mode ? "on" : ""}
              disabled={r.busy || (m.id !== "voxel" && s.surfaceBlocked !== null)}
              title={
                m.id !== "voxel" && s.surfaceBlocked !== null ? s.surfaceBlocked : m.title
              }
              onClick={() => void s.setRefineMode(m.id)}
            >
              {m.label}
            </button>
          ))}
        </div>
      </div>
      {s.surfaceBlocked !== null && <div className="refinefoot">{s.surfaceBlocked}</div>}

      {/* ---- the box ---- */}
      <div className="refinerow">
        <label htmlFor="refine-half">Box ±</label>
        <input
          id="refine-half"
          type="range"
          min={REFINE_HALF_MIN}
          max={REFINE_HALF_MAX}
          value={r.halfCells}
          disabled={r.busy}
          onChange={(e) => void s.setRefineBox(Number(e.target.value))}
        />
        <b>{r.halfCells} cells</b>
      </div>
      {/* Nothing is voxelized in the surface mode, so the tier and the cell
          estimate would be describing a grid that is never built. */}
      {r.mode !== "surface" && (
        <>
          <div className="refinerow">
            <label>Refine to</label>
            <div className="refinetiers">
              {REFINE_TIERS.map((t) => (
                <button
                  key={t}
                  className={t === r.tier ? "on" : ""}
                  disabled={r.busy}
                  onClick={() => void s.setRefineTier(t as RefineTier)}
                >
                  h/{t}
                </button>
              ))}
            </div>
          </div>
          <div className="refineest">
            {r.plan
              ? `${r.plan.cells.toLocaleString()} cells at ${r.plan.h.toFixed(3)} mm`
              : "sizing…"}
            {over && (
              <span className="refinebad">
                {" "}
                — over the {(REFINE_CELL_CAP / 1e6).toFixed(0)} M limit. Drop a tier or shrink the
                box.
              </span>
            )}
          </div>
        </>
      )}
      {r.mode === "surface" && (
        <div className="refineest">
          reads the current solution on the part's own triangles — no solve
        </div>
      )}

      {!res && (
        <MmbButton
          mmb="Refine here"
          priority={MMB.card}
          className="refinerun"
          disabled={r.busy || over || !r.plan}
          onClick={() => void s.runRefine()}
        >
          {r.busy ? (r.mode === "surface" ? "Reading…" : (r.stage ?? "Refining…")) : "Refine here"}
        </MmbButton>
      )}

      {r.error && <div className="refinebad">{r.error}</div>}

      {/* ---- the reading ---- */}
      {res && (f || shellField || deepField) && (
        <>
          {/* §28.6 dec. 18: an unresolved gap leads — it is the one failure
              the box's own diagnostics cannot see. */}
          {gap && gapWarning(gap)}
          {/* §27 dec. 14: a box whose driven faces disagree with the global
              leads with the fix, and its number is greyed as provisional. */}
          {res.diag && !res.diag.faceOk && (
            <div className="refinewarn">
              <b>Box too small.</b> The driven faces disagree with the global by{" "}
              {(100 * res.diag.faceStress).toFixed(0)} %. Enlarge the box.
            </div>
          )}
          {/* Which surface carries the colours. The part surface reads like the
              rest of the app; the sub-grid hull shows the mesh the number came
              from. Deliberately NOT labelled "STL / Voxels" — that is the
              viewport chip, which switches the whole PART's surface.
              Absent in the surface modes: the reading IS the part surface, and
              the sub-grid hull would carry the other convention's numbers. */}
          {r.mode === "voxel" && (
            <div className="refinerow">
              <label>Draw on</label>
              <div className="refinetiers">
                <button
                  className={r.surface === "stl" ? "on" : ""}
                  onClick={() => void s.setRefineSurface("stl")}
                  title="The part's own surface, clipped to the box"
                >
                  Part
                </button>
                <button
                  className={r.surface === "voxel" ? "on" : ""}
                  onClick={() => void s.setRefineSurface("voxel")}
                  title="The refined sub-grid's own cells — the mesh the number was read off"
                >
                  Cells
                </button>
              </div>
            </div>
          )}

          {/* ONE reading, not a pile of numbers. §27 dec. 11: the estimate and
              the conservative bound are the SAME peak read with and without
              surface recovery, so they are shown as the interval they are —
              and when the mesh does not fully resolve the feature the card says
              outright which end to quote. F3 only ever biases downward, which
              is the unconservative direction. */}
          {deep?.nestError && (
            <div className="refinewarn">
              The feature needs a finer box than this one, and it could not run: {deep.nestError}
            </div>
          )}
          {deepField
            ? deepReading(deep!, deepField, res.diag?.faceOk ?? true, gap !== null)
            : shellField
            ? shellReading(shellField, res.mode, gap !== null)
            : (() => {
                const banded = f!.bound != null && f!.quality && f!.quality !== "resolved";
                // The headline follows the display, and surface recovery no
                // longer paints (off by default since 2026-08-03, the switch gone
                // since 2026-10-06): the headline IS the raw cell max, which is
                // the bound. An interval from a number to itself reads as two
                // answers, so show one, labelled as the end it is.
                const twoEnds = banded && stress(f!.bound!) !== value(f!);
                const ok = (res.diag?.faceOk ?? true) && gap === null;
                return (
                  <div className={`refinemain${ok ? "" : " provisional"}`}>
                    <div className="refinequant">
                      {label(f!.kind)}
                      {gap && " · likely reads low"}
                    </div>
                    <div className="refinevalue">
                      {value(f!)}
                      {twoEnds && <span className="refinerange"> → {stress(f!.bound!)}</span>}
                    </div>
                    <div className="refinevs">
                      global read {globalValue(f!)} · <b>{delta(f!)}</b>
                    </div>
                    {twoEnds ? (
                      <div className="refinequote">
                        estimate → bound (±{(100 * f!.band!).toFixed(1)} %, {f!.quality}) — the
                        feature is not fully resolved even here: <b>quote the bound</b>
                      </div>
                    ) : banded ? (
                      <div className="refinequote">
                        ±{(100 * f!.band!).toFixed(1)} % discretization · {f!.quality} — the feature
                        is not fully resolved even here. This is the cell maximum, <b>the upper end</b>:
                        the true peak is likely lower.
                      </div>
                    ) : (
                      f!.band != null && (
                        <div className="refinequote">
                          ±{(100 * f!.band).toFixed(1)} % discretization · {f!.quality}
                        </div>
                      )
                    )}
                  </div>
                );
              })()}

          {/* In "Both", the voxel cell reading is still computed — it is what
              the box was solved for. Show it UNDER the surface headline rather
              than beside it: two conventions with equal billing is how a reader
              ends up quoting whichever is larger. */}
          {/* §28: the box's own cell extreme, labelled — it errs high where the
              surface recovery errs low, which is what the interval is made of. */}
          {deepField && f && (
            <div className="refinerow small">
              <label>Box cells read</label>
              <b>
                {value(f)}
                {Number.isFinite(deepField.value) && Math.abs(deepField.value) > 1e-12 && (
                  <>
                    {" · "}
                    {delta({
                      deltaPct: ((f.value - deepField.value) / Math.abs(deepField.value)) * 100,
                    })}{" "}
                    vs the surface
                  </>
                )}
              </b>
            </div>
          )}
          {shellField && f && (
            <div className="refinerow small">
              <label>Same box, cells</label>
              <b>
                {value(f)}
                {Number.isFinite(shellField.value) && Math.abs(shellField.value) > 1e-12 && (
                  <>
                    {" · "}
                    {delta({
                      deltaPct: ((f.value - shellField.value) / Math.abs(shellField.value)) * 100,
                    })}{" "}
                    vs the surface
                  </>
                )}
              </b>
            </div>
          )}

          {/* §27 dec. 6: what the correction is made of. */}
          {res.attribution && (
            <div className="refinerow small">
              <label>Correction from</label>
              <b>
                resolution {res.attribution.resolutionPct >= 0 ? "+" : ""}
                {res.attribution.resolutionPct.toFixed(1)} %, walls{" "}
                {res.attribution.wallPct >= 0 ? "+" : ""}
                {res.attribution.wallPct.toFixed(1)} %
              </b>
            </div>
          )}
          {res.attribution?.disagree && (
            <div className="refinewarn">
              The two material models disagree by more than the correction itself — the cut faces
              sit in material the driver never saw. Enlarge the box.
            </div>
          )}

          {/* §27 dec. 7: a peak in infill is a continuum value at a scale far
              below the infill's own period — not the stress in any filament.
              Does not apply to a surface reading: that one is wall by
              assumption, which the shell block states outright. */}
          {f && !f.inWall && !shellField && !deepField && (
            <div className="refinewarn">
              The peak sits in <b>infill</b>, not in a wall: a homogenized value at a scale below
              the infill's period. Not a filament stress.
            </div>
          )}
          {res.diag?.peakNearFace && (
            <div className="refinewarn">
              The peak sits near a box face — the concentration may extend outside it. Enlarge or
              re-place the box.
            </div>
          )}

          {/* ---- diagnostics (§27 dec. 13/14) ---- */}
          <div className="refinediag">
            {res.diag && (
              <>
                <div className="refinerow small">
                  <label>Driver agreement</label>
                  <b className={res.diag.driverSlip < 0.01 ? "ok" : "bad"}>
                    {(100 * res.diag.driverSlip).toFixed(3)} %
                  </b>
                </div>
                <div className="refinerow small">
                  <label>Cut-face agreement</label>
                  <b className={res.diag.faceOk ? "ok" : "bad"}>
                    {(100 * res.diag.faceStress).toFixed(1)} %
                  </b>
                </div>
                <div className="refinerow small">
                  <label>Scored / greyed</label>
                  <b>
                    {res.diag.scoredCells.toLocaleString()} /{" "}
                    {res.diag.excludedCells.toLocaleString()}
                  </b>
                </div>
              </>
            )}
            {/* A shell has no residual to quote, so its trustworthiness is the
                MESH: how many elements reported, and how they sit against the
                cell size. Elements far under ~0.2 h differentiate inside a
                single cell; far over ~2 h they average across cells and flatten
                the very peak the reading is for. */}
            {shell && (
              <>
                <div className="refinerow small">
                  <label>Surface elements</label>
                  <b className={shell.trisScored > 20 ? "ok" : "bad"}>
                    {shell.trisScored.toLocaleString()} of {shell.trisTotal.toLocaleString()}
                  </b>
                </div>
                <div className="refinerow small">
                  <label>Element / cell size</label>
                  <b className={shell.edgeHMean > 0.15 && shell.edgeHMean < 2.5 ? "ok" : "bad"}>
                    {shell.edgeHMean.toFixed(2)} ×
                  </b>
                </div>
                {(shell.skippedSliver > 0 || shell.skippedUnsupported > 0) && (
                  <div className="refinerow small">
                    <label>Dropped</label>
                    <b>
                      {shell.skippedSliver.toLocaleString()} slivers,{" "}
                      {shell.skippedUnsupported.toLocaleString()} unsupported
                    </b>
                  </div>
                )}
                {/* Rim elements read a fraction of a cell along the surface
                    because their own probe runs parallel to a neighbouring
                    face's staircase. Disclosed rather than hidden: it is the
                    one place the reading is a NEIGHBOUR's, so a sharp edge
                    comes back slightly low. */}
                {shell.shifted > 0 && (
                  <div
                    className="refinerow small"
                    title={
                      "Elements on a rim (where two CAD faces meet) cannot be read where they " +
                      "stand — the voxel hull has retreated from the surface there. They are " +
                      "read after sliding along their own face by the distance shown. A sharp " +
                      "edge therefore reads slightly low."
                    }
                  >
                    <label>Read off-rim</label>
                    <b>
                      {shell.shifted.toLocaleString()} · up to {shell.shiftMax.toFixed(2)} h
                    </b>
                  </div>
                )}
              </>
            )}
            {deep &&
              deep.levels.map((l, i) => (
                <div className="refinerow small" key={i}>
                  <label>
                    {i > 0 ? "Nested box" : deep.levels.length === 2 ? "Box (dashed)" : "Box"}
                  </label>
                  <b className={l.faceOk ? "" : "bad"}>
                    h {l.h.toFixed(3)} · {l.cells.toLocaleString()} cells ·{" "}
                    {isFlat(l.rhoCells) ? "flat" : `${l.rhoCells!.toFixed(1)} c/r`}
                  </b>
                </div>
              ))}
            {res.solve && (
              <div className="refinerow small">
                <label>Solve</label>
                <b>
                  {res.solve.iterations} iters{res.solve.converged ? "" : " (capped)"}
                </b>
              </div>
            )}
          </div>
          <div className="refinefoot">
            Grey = excluded from the reading (driven faces, supports). Colours show the estimate;
            hover, pinned values and the min/max marks read the box, not the part behind it. The
            legend&apos;s red end is set to the box&apos;s extreme; ⤢ fits both ends to it.
            <br />A reading, not a result — nothing here changes the reported safety factor.
          </div>
        </>
      )}
    </div>
  );
}

// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 Stefan Hermann (CNC Kitchen) <stefan@cnckitchen.com>

// Middle-click confirms: the NX convention, MMB = OK. Whatever is waiting on
// a confirmation registers here with a priority (a dialog's primary button,
// the right-click "Refine here" offer, a face selection in progress, the
// station's run button), and a middle CLICK anywhere in the app fires the
// highest one. Exactly one target at a time, and never a hidden one: the status
// strip names it and its button carries a small mouse glyph.
//
// A registered entry that is not `enabled` still wins: it BLOCKS. A refinement
// that is running, or a dialog that wants a deliberate click (the disclaimer),
// must not let the middle button fall through to the Solve behind it.
//
// Nothing else in the app reads the middle button (navigation is LMB orbit,
// RMB pan, wheel zoom), so the press is claimed outright at the window. That
// is also what keeps it from dismissing the refine offer it is confirming.

import {
  useId,
  useLayoutEffect,
  useRef,
  useSyncExternalStore,
  type ButtonHTMLAttributes,
  type MouseEvent as ReactMouseEvent,
} from "react";

/** Who wins when several things are waiting. Equal priorities: the most
 *  recently registered (the thing that just appeared) wins. */
export const MMB = {
  /** Never confirmed by the middle button (the disclaimer, typed confirms). */
  locked: 200,
  dialog: 100,
  /** The right-click "Refine here" offer. */
  popup: 60,
  /** The local-refinement card. */
  card: 50,
  /** A boundary condition being picked or edited. */
  pick: 30,
  /** The station's own run button (Solve, Optimize, …). */
  station: 10,
} as const;

/** A press that travels further than this is a drag, not a click. */
const CLICK_SLOP_PX = 6;
/** How long a fired target flashes. */
const FLASH_MS = 450;

interface Entry {
  key: string;
  priority: number;
  seq: number;
  label: string;
  enabled: boolean;
  run: () => void;
}

interface Snapshot {
  target: { key: string; label: string; enabled: boolean } | null;
  firedKey: string | null;
}

const entries = new Map<string, Entry>();
let seqCounter = 0;
let firedKey: string | null = null;
let snapshot: Snapshot = { target: null, firedKey: null };
const listeners = new Set<() => void>();

function topEntry(): Entry | null {
  let top: Entry | null = null;
  for (const e of entries.values()) {
    if (!top || e.priority > top.priority || (e.priority === top.priority && e.seq > top.seq)) {
      top = e;
    }
  }
  return top;
}

function publish() {
  const top = topEntry();
  const prev = snapshot;
  if (
    prev.firedKey === firedKey &&
    prev.target?.key === top?.key &&
    prev.target?.label === top?.label &&
    prev.target?.enabled === top?.enabled
  ) {
    return;
  }
  snapshot = {
    target: top && { key: top.key, label: top.label, enabled: top.enabled },
    firedKey,
  };
  for (const l of listeners) l();
}

function subscribe(l: () => void) {
  listeners.add(l);
  return () => {
    listeners.delete(l);
  };
}

const getSnapshot = () => snapshot;

/** Register something the middle button can confirm while `when` holds.
 *  Returns whether it is THE current target (render the glyph) and whether it
 *  just fired (flash it). `run` may change every render; the latest is used. */
export function useMmbConfirm({
  when = true,
  priority,
  label,
  enabled = true,
  run = () => {},
}: {
  when?: boolean;
  priority: number;
  label: string;
  enabled?: boolean;
  run?: () => void;
}): { target: boolean; fired: boolean } {
  const key = useId();
  const runRef = useRef(run);
  runRef.current = run;
  // Kept across label/enabled updates so an entry does not jump the queue by
  // re-registering; reset when it goes away, so a reappearance is "newest".
  const seqRef = useRef(0);
  // Layout effect, not a passive one: registered before the browser paints, so
  // a target is live the moment it is visible. A passive effect can trail the
  // paint by a frame (far longer on a slow GPU), and a middle click in that gap
  // pressed whatever was the target BEFORE, e.g. Solve instead of the offer.
  useLayoutEffect(() => {
    if (!when) {
      seqRef.current = 0;
      return;
    }
    if (!seqRef.current) seqRef.current = ++seqCounter;
    entries.set(key, {
      key,
      priority,
      seq: seqRef.current,
      label,
      enabled,
      run: () => runRef.current(),
    });
    publish();
    return () => {
      entries.delete(key);
      publish();
    };
  }, [key, when, priority, label, enabled]);
  const snap = useSyncExternalStore(subscribe, getSnapshot);
  return {
    target: when && snap.target?.key === key && snap.target.enabled,
    fired: snap.firedKey === key,
  };
}

function fire() {
  const top = topEntry();
  if (!top || !top.enabled) return;
  // Safety net: a dialog that never registered still owns the screen, and
  // the middle button must not reach through it to the page behind.
  if (top.priority < MMB.dialog && document.querySelector(".modalback")) return;
  // An OK accepts what is being typed: blurring commits a half-entered value
  // (UnitInput commits on blur). The run is deferred one task so that commit,
  // and React's re-render of it, land first.
  const a = document.activeElement;
  if (a instanceof HTMLElement && a.matches("input, textarea, select, [contenteditable]")) {
    a.blur();
  }
  firedKey = top.key;
  publish();
  window.setTimeout(() => {
    const e = entries.get(top.key);
    if (e?.enabled) e.run();
  }, 0);
  window.setTimeout(() => {
    if (firedKey !== top.key) return;
    firedKey = null;
    publish();
  }, FLASH_MS);
}

/** Install the window-level middle-click listener. Returns the uninstaller. */
export function installMmbConfirm(): () => void {
  let down: { x: number; y: number } | null = null;
  // A link keeps the browser's own middle-click (open in a new tab).
  const onLink = (t: EventTarget | null) => t instanceof Element && t.closest("a[href]") !== null;
  const onPointerDown = (e: PointerEvent) => {
    if (e.button !== 1 || e.pointerType !== "mouse" || onLink(e.target)) return;
    down = { x: e.clientX, y: e.clientY };
    e.stopPropagation();
  };
  // The autoscroll compass is the mousedown's default action, not the
  // pointerdown's.
  const onMouseDown = (e: MouseEvent) => {
    if (e.button !== 1 || onLink(e.target)) return;
    e.preventDefault();
    e.stopPropagation();
  };
  const onPointerUp = (e: PointerEvent) => {
    if (e.button !== 1 || !down) return;
    const moved = Math.hypot(e.clientX - down.x, e.clientY - down.y);
    down = null;
    e.stopPropagation();
    if (moved <= CLICK_SLOP_PX) fire();
  };
  const onCancel = () => {
    down = null;
  };
  window.addEventListener("pointerdown", onPointerDown, true);
  window.addEventListener("mousedown", onMouseDown, true);
  window.addEventListener("pointerup", onPointerUp, true);
  window.addEventListener("pointercancel", onCancel, true);
  return () => {
    window.removeEventListener("pointerdown", onPointerDown, true);
    window.removeEventListener("mousedown", onMouseDown, true);
    window.removeEventListener("pointerup", onPointerUp, true);
    window.removeEventListener("pointercancel", onCancel, true);
  };
}

/** A mouse with its middle button filled in. */
export function MmbGlyph() {
  return (
    <svg className="mmbglyph" viewBox="0 0 10 14" width="9" height="13" aria-hidden="true">
      <rect
        x="0.75"
        y="0.75"
        width="8.5"
        height="12.5"
        rx="4.25"
        fill="none"
        stroke="currentColor"
        strokeWidth="1.3"
      />
      <rect x="4" y="2.3" width="2" height="3.8" rx="1" fill="currentColor" />
    </svg>
  );
}

/** A button the middle click can press. `mmb` names the action in the status
 *  strip. Pass-through props keep it usable as a HelpTip trigger. */
export function MmbButton({
  mmb,
  priority = MMB.station,
  when = true,
  className,
  disabled,
  onClick,
  children,
  ...rest
}: Omit<ButtonHTMLAttributes<HTMLButtonElement>, "onClick"> & {
  mmb: string;
  priority?: number;
  when?: boolean;
  onClick: (e?: ReactMouseEvent<HTMLButtonElement>) => void;
}) {
  const { target, fired } = useMmbConfirm({
    when,
    priority,
    label: mmb,
    enabled: !disabled,
    run: () => onClick(),
  });
  const cls = [className, target && "mmb-target", fired && "mmb-fired"].filter(Boolean).join(" ");
  return (
    <button {...rest} className={cls || undefined} disabled={disabled} onClick={(e) => onClick(e)}>
      {children}
      {target && <MmbGlyph />}
    </button>
  );
}

/** Status-strip readout: what a middle click does right now. */
export function MmbReadout() {
  const snap = useSyncExternalStore(subscribe, getSnapshot);
  const t = snap.target;
  if (!t || !t.enabled) return null;
  return (
    <div
      className={`mmbread${snap.firedKey === t.key ? " fired" : ""}`}
      title="Middle-click anywhere to do this"
    >
      <MmbGlyph /> MMB <b>{t.label}</b>
    </div>
  );
}

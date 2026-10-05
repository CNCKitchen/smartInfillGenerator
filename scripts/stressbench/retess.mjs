// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 Stefan Hermann (CNC Kitchen) <stefan@cnckitchen.com>

// stressbench §28.3: tessellate a STEP the way the app does (meshStep auto
// options), optionally with per-face overrides (meshStep >= 0.1.2,
// ImportOptions.faceOverrides) — and write it as a KRSH dump whose dense face
// ids follow the PLAIN import's numbering, so a harness can swap the
// re-tessellated surface in for the app's without renumbering anything (the
// store does the same remap through the STEP entity ids).
//
//   node scripts/stressbench/retess.mjs <in.step> <out.bin> [overrides.json] [meshStepSrc]
//
// overrides.json: { "<STEP entity id>": { "normalDeviation": deg, "maxEdge": mm }, ... }
// Writes <out.bin> and <out>.faces (dense id -> entity id, one per line) and
// prints {opts, tris, faces, openEdges, ms} as JSON.

import { readFileSync, writeFileSync } from "node:fs";
import { dirname, resolve } from "node:path";
import { fileURLToPath, pathToFileURL } from "node:url";

const here = dirname(fileURLToPath(import.meta.url));
const [SRC, OUT, OVR, MS] = process.argv.slice(2);
if (!OUT) {
  console.error("usage: retess.mjs <in.step> <out.bin> [overrides.json] [meshStepSrc]");
  process.exit(1);
}
const ms = await import(pathToFileURL(resolve(MS ?? resolve(here, "../../../meshStep/src/index.ts"))).href);
const text = new TextDecoder("iso-8859-1").decode(readFileSync(SRC));
const est = ms.estimateStepSize(text);
const auto = ms.autoTessellation(est ? est.diag : 100);
const opts = { surfaceDeviation: auto.surfaceDeviation, normalDeviation: 15, maxEdge: auto.maxEdge };

// The plain import fixes the dense numbering (first appearance, as stepConvert).
const base = ms.importStep(text, opts);
const table = [];
const denseOf = new Map();
for (const e of base.faceOfTri) {
  if (!denseOf.has(e)) {
    denseOf.set(e, table.length);
    table.push(e);
  }
}
const t0 = Date.now();
let r = base;
let overrides = null;
if (OVR) {
  overrides = JSON.parse(readFileSync(OVR, "utf8"));
  if (Object.keys(overrides).length > 0) r = ms.importStep(text, { ...opts, faceOverrides: overrides });
}
const ntri = r.mesh.indices.length / 3;
const head = new DataView(new ArrayBuffer(12));
"KRSH".split("").forEach((c, i) => head.setUint8(i, c.charCodeAt(0)));
head.setUint32(4, ntri, true);
head.setUint32(8, table.length, true);
const soup = new Float32Array(ntri * 9);
const pos = r.mesh.positions, idx = r.mesh.indices;
for (let t = 0; t < ntri; t++)
  for (let k = 0; k < 3; k++)
    for (let d = 0; d < 3; d++) soup[9 * t + 3 * k + d] = pos[3 * idx[3 * t + k] + d];
const face = new Uint32Array(ntri);
for (let t = 0; t < ntri; t++) {
  const d = denseOf.get(r.faceOfTri[t]);
  if (d === undefined) throw new Error(`face ${r.faceOfTri[t]} not in the plain import`);
  face[t] = d;
}
writeFileSync(OUT, Buffer.concat([Buffer.from(head.buffer), Buffer.from(soup.buffer), Buffer.from(face.buffer), Buffer.from(new Float32Array(table.length).buffer)]));
writeFileSync(OUT.replace(/\.bin$/, ".faces"), table.join("\n") + "\n");
console.log(JSON.stringify({ opts, tris: ntri, faces: table.length, openEdges: r.diagnostics.openEdges, overridden: overrides ? Object.keys(overrides).length : 0, ms: Date.now() - t0, meshstep: ms.VERSION }));

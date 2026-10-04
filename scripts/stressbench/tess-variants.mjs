// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 Stefan Hermann (CNC Kitchen) <stefan@cnckitchen.com>

// stressbench E0.6: tessellate one STEP with EXPLICIT meshStep options
// (surfaceDeviation, normalDeviation, maxEdge, remesh) through the app's own
// stepConvert path and write a KRSH dump per variant — the same format as
// web/scripts/tessellate-step.mjs. Also prints the fillet tessellation
// statistics the shell read-back is sensitive to.
//
//   node scripts/stressbench/tess-variants.mjs <in.step> <outdir> <name>=<dev>,<ndev>,<maxEdge>,<remesh> ...
//   e.g.  auto=auto   fine=0.002,15,0.25,0   remesh=0.0062,15,0.62,1

import { readFileSync, writeFileSync, mkdirSync } from "node:fs";
import { pathToFileURL, fileURLToPath } from "node:url";
import { dirname, resolve, join } from "node:path";

const here = dirname(fileURLToPath(import.meta.url));
const { convertStepBytes } = await import(
  pathToFileURL(resolve(here, "../../web/src/engine/stepConvert.ts")).href
);
const [SRC, OUTDIR, ...variants] = process.argv.slice(2);
mkdirSync(OUTDIR, { recursive: true });
const nodeBytes = readFileSync(SRC);
const bytes = nodeBytes.buffer.slice(nodeBytes.byteOffset, nodeBytes.byteOffset + nodeBytes.byteLength);

for (const v of variants) {
  const [name, spec] = v.split("=");
  let opts;
  if (spec !== "auto") {
    const [dev, ndev, maxEdge, remesh] = spec.split(",").map(Number);
    opts = { surfaceDeviation: dev, normalDeviation: ndev, maxEdge, remesh: remesh === 1 };
  }
  const p = await convertStepBytes(bytes, opts);
  const ntri = p.indices.length / 3;
  const nface = p.faceEntityIds.length;
  const pos = p.positions, idx = p.indices;
  const head = new DataView(new ArrayBuffer(12));
  "KRSH".split("").forEach((c, i) => head.setUint8(i, c.charCodeAt(0)));
  head.setUint32(4, ntri, true);
  head.setUint32(8, nface, true);
  const soup = new Float32Array(ntri * 9);
  for (let t = 0; t < ntri; t++)
    for (let k = 0; k < 3; k++)
      for (let d = 0; d < 3; d++) soup[9 * t + 3 * k + d] = pos[3 * idx[3 * t + k] + d];
  const areas = new Float32Array(nface);
  const out = Buffer.concat([
    Buffer.from(head.buffer),
    Buffer.from(soup.buffer),
    Buffer.from(Uint32Array.from(p.faceOfTri).buffer),
    Buffer.from(areas.buffer),
  ]);
  const file = join(OUTDIR, `${name}.bin`);
  writeFileSync(file, out);
  // Sidecar: STEP entity id per dense face id (one per line), so a harness
  // can bind canned BCs by entity id like the app does.
  writeFileSync(join(OUTDIR, `${name}.faces`), Array.from(p.faceEntityIds).join(String.fromCharCode(10)) + String.fromCharCode(10));
  console.log(`${name}: ${ntri} tris, ${nface} faces, opts ${JSON.stringify(p.opts)} -> ${file}`);
}

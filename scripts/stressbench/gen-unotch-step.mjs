// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 Stefan Hermann (CNC Kitchen) <stefan@cnckitchen.com>

// stressbench §28.3 held-out part: write a STEP for a round shaft along +X
// with a U-notch — parallel flanks 2·rg apart, a semicircular root of radius
// rg, `depth` deep — as an exact B-rep (planes, cylinders, a torus, circle
// edges). No CAD kernel is installed on the bench machine, so the topology is
// written directly, following the conventions of Stefan's Onshape export
// `shaftWithGroove.step` (full periodic faces bounded by single-vertex circle
// edges; same surface placements and orientation flags for the faces the two
// parts share). The file then goes through the browser's own meshStep path.
//
//   node scripts/stressbench/gen-unotch-step.mjs <out.step> D depth rg xg L [alpha]
//   (mm; axis +X, fixed end x = 0, loaded end x = L)
//
// With `alpha` (degrees, > 0) the flanks tilt that far off the radial plane
// and become cones: DESIGN §28.7's V-notch. Without it (or 0) the output is
// byte-identical to the U-notch file of §28.3.
//
// Face entity ids are fixed (printed on stdout): the bench binds BCs by them.

import { writeFileSync } from "node:fs";

const [OUT, D, DEPTH, RG, XG, L, ALPHA] = process.argv.slice(2);
if (!L) {
  console.error("usage: gen-unotch-step.mjs <out.step> D depth rg xg L");
  process.exit(1);
}
const m = (v) => Number(v) / 1000; // written in metres, like the Onshape file
const R = m(D) / 2, rg = m(RG), dep = m(DEPTH), xg = m(XG), len = m(L);
const rc = R - dep + rg; // root-arc centre radius
if (!(dep > rg && rc - rg > 0 && xg - rg > 0 && xg + rg < len)) throw new Error("notch does not fit");
const al = (Number(ALPHA ?? 0) * Math.PI) / 180;
if (!(al >= 0 && al < Math.PI / 6)) throw new Error("flank angle out of range");
// Flank tangent circles on the root torus (radius, axial offset from xg) and
// the mouth's axial half-width; at alpha = 0 exactly rc, rg, rg.
const rt = al === 0 ? rc : rc - rg * Math.sin(al);
const dt = al === 0 ? rg : rg * Math.cos(al);
const mouth = al === 0 ? rg : dt + (R - rt) * Math.tan(al);
if (!(xg - mouth > 0 && xg + mouth < len)) throw new Error("notch mouth does not fit");

const fmt = (v) => {
  if (v === 0) return "0.";
  let s = v.toPrecision(15).replace(/0+$/, "").replace(/\.$/, ".");
  if (!s.includes(".") && !s.includes("e")) s += ".";
  return s.replace("e", "E");
};
const lines = [];
let next = 10;
const ent = (body) => {
  const id = next++;
  lines.push(`#${id}=${body};`);
  return id;
};
const pt = (x, y, z) => ent(`CARTESIAN_POINT('',(${fmt(x)},${fmt(y)},${fmt(z)}))`);
const dir = (x, y, z) => ent(`DIRECTION('',(${fmt(x)},${fmt(y)},${fmt(z)}))`);
const ax2 = (p, a, r) => ent(`AXIS2_PLACEMENT_3D('',#${p},#${a},#${r})`);
const place = (x, axis) => ax2(pt(x, 0, 0), dir(axis, 0, 0), dir(0, 0, 1));

// Circle edges (single closed vertex each), in the Onshape file's sense: the
// end circles about +x, the ones beside the notch about −x.
const circle = (x, r, axis) => {
  const c = ent(`CIRCLE('',#${place(x, axis)},${fmt(r)})`);
  const v = ent(`VERTEX_POINT('',#${pt(x, 0, r)})`);
  return ent(`EDGE_CURVE('',#${v},#${v},#${c},.T.)`);
};
const C0 = circle(0, R, 1); // end x = 0 / cylinder 1
const C1 = circle(xg - mouth, R, -1); // cylinder 1 / flank 1 (mouth)
const C2 = circle(xg - dt, rt, -1); // flank 1 / torus
const C3 = circle(xg + dt, rt, -1); // torus / flank 2
const C4 = circle(xg + mouth, R, -1); // flank 2 / cylinder 2 (mouth)
const C5 = circle(len, R, 1); // cylinder 2 / end x = L

const bound = (edge, sense) => {
  const oe = ent(`ORIENTED_EDGE('',*,*,#${edge},${sense ? ".T." : ".F."})`);
  const lp = ent(`EDGE_LOOP('',(#${oe}))`);
  return ent(`FACE_BOUND('',#${lp},.T.)`);
};
const face = (bounds, surf, sense) => ent(`ADVANCED_FACE('',(${bounds.map((b) => "#" + b).join(",")}),#${surf},${sense ? ".T." : ".F."})`);

const plane = (x) => ent(`PLANE('',#${place(x, 1)})`);
const cyl = (r) => ent(`CYLINDRICAL_SURFACE('',#${place(len, -1)},${fmt(r)})`);
const torus = ent(`TOROIDAL_SURFACE('',#${place(xg, -1)},${fmt(rc)},${fmt(rg)})`);
// V-notch flank: a cone whose radius grows away from the notch (axis −x on
// the left flank, +x on the right), half-angle 90° − alpha, natural normal
// pointing into the notch — so both faces keep the surface sense (.T.).
const cone = (x, axis) => ent(`CONICAL_SURFACE('',#${place(x, axis)},${fmt(rt)},${fmt(Math.PI / 2 - al)})`);

const F = {};
F.end0 = face([bound(C0, false)], plane(0), false); // outward −x
F.cyl1 = face([bound(C0, true), bound(C1, true)], cyl(R), true);
F.flank1 = al === 0
  ? face([bound(C1, false), bound(C2, true)], plane(xg - rg), true) // outward +x, annulus rc..R
  : face([bound(C1, false), bound(C2, true)], cone(xg - dt, -1), true);
F.torus = face([bound(C3, true), bound(C2, false)], torus, false); // the root half of the tube
F.flank2 = al === 0
  ? face([bound(C4, true), bound(C3, false)], plane(xg + rg), false) // outward −x
  : face([bound(C4, true), bound(C3, false)], cone(xg + dt, 1), true);
F.cyl2 = face([bound(C5, false), bound(C4, false)], cyl(R), true);
F.endL = face([bound(C5, true)], plane(len), true); // outward +x

const shell = ent(`CLOSED_SHELL('',(${Object.values(F).map((f) => "#" + f).join(",")}))`);
const brep = ent(`MANIFOLD_SOLID_BREP('Part 1',#${shell})`);
const origin = ax2(pt(0, 0, 0), dir(0, 0, 1), dir(1, 0, 0));
// Context, units (metre) and product structure, as in the Onshape export.
const uLen = ent(`(\nLENGTH_UNIT()\nNAMED_UNIT(*)\nSI_UNIT($,.METRE.)\n)`);
const uAng = ent(`(\nNAMED_UNIT(*)\nPLANE_ANGLE_UNIT()\nSI_UNIT($,.RADIAN.)\n)`);
const uSol = ent(`(\nNAMED_UNIT(*)\nSI_UNIT($,.STERADIAN.)\nSOLID_ANGLE_UNIT()\n)`);
const unc = ent(`UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.E-8),#${uLen},'DISTANCE_ACCURACY_VALUE','Maximum Tolerance applied to model')`);
const ctx = ent(`(\nGEOMETRIC_REPRESENTATION_CONTEXT(3)\nGLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#${unc}))\nGLOBAL_UNIT_ASSIGNED_CONTEXT((#${uLen},#${uAng},#${uSol}))\nREPRESENTATION_CONTEXT('Part 1','TOP_LEVEL_ASSEMBLY_PART')\n)`);
const abs = ent(`ADVANCED_BREP_SHAPE_REPRESENTATION('',(#${brep}),#${ctx})`);
const srep = ent(`SHAPE_REPRESENTATION('Part 1',(#${origin}),#${ctx})`);
ent(`SHAPE_REPRESENTATION_RELATIONSHIP('','',#${srep},#${abs})`);
const appCtx = ent(`APPLICATION_CONTEXT('managed model based 3d engineering')`);
ent(`APPLICATION_PROTOCOL_DEFINITION('international standard','ap242_managed_model_based_3d_engineering',2020,#${appCtx})`);
const prodCtx = ent(`PRODUCT_CONTEXT('',#${appCtx},'mechanical')`);
const prod = ent(`PRODUCT('Part 1','Part 1','Part 1',(#${prodCtx}))`);
ent(`PRODUCT_RELATED_PRODUCT_CATEGORY('','',(#${prod}))`);
const pdf = ent(`PRODUCT_DEFINITION_FORMATION_WITH_SPECIFIED_SOURCE('','',#${prod},.NOT_KNOWN.)`);
const pdc = ent(`PRODUCT_DEFINITION_CONTEXT('',#${appCtx},'design')`);
const pd = ent(`PRODUCT_DEFINITION('','',#${pdf},#${pdc})`);
const pds = ent(`PRODUCT_DEFINITION_SHAPE('','',#${pd})`);
ent(`SHAPE_DEFINITION_REPRESENTATION(#${pds},#${srep})`);

const text = `ISO-10303-21;
HEADER;
FILE_DESCRIPTION(('stressbench ${al === 0 ? "U" : "V"}-notch shaft (scripts/stressbench/gen-unotch-step.mjs)'),'2;1');
FILE_NAME('${al === 0 ? "unotch" : "vnotch"}','2026-10-05T00:00:00Z',(''),(''),'','stressbench','');
FILE_SCHEMA(('AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF { 1 0 10303 442 3 1 4 }'));
ENDSEC;
DATA;
${lines.join("\n")}
ENDSEC;
END-ISO-10303-21;
`;
writeFileSync(OUT, text);
console.log(JSON.stringify({ out: OUT, faces: F }));

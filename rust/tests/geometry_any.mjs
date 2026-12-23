// Replays geometry-any.csv, geometry-archive.txt and collision-archive.txt
// (src/tests/rust/geometry-any.sh) through the Wasm module.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createAabbTools, createCam, createCollisionModels, createCollisionShape, createFunctionLibrary, createGeometry,
    createUnsupportedShapeReport, resizeMeshProperty, surfaceBasis } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const file = name => readFile(new URL(name, import.meta.url), "utf8");
const rows = (await file("geometry-any.csv")).trim().split("\n").map(l => l.split(",").map(Number));
const lines = async name => (await file(name)).trim().split("\n").map(l => l.split("\t"));
const archives = await lines("geometry-archive.txt"), text = Object.fromEntries(archives);
const TOL = 1e-14;
let worst = 0;
function near(got, want, what) {
    assert.equal(got.length, want.length, what);
    got.forEach((a, i) => {
        const err = a === want[i] ? 0 : Math.abs(a - want[i]) / Math.max(1, Math.abs(want[i]));
        worst = Math.max(worst, err);
        assert.ok(err <= TOL, `${what} value ${i}: ${a} != ${want[i]}`);
    });
}
const same = (got, want, what) => assert.deepEqual(JSON.parse(got), JSON.parse(want), what);

const classes = ["ChSphere", "ChEllipsoid", "ChBox", "ChCylinder", "ChCapsule", "ChCone", "ChRoundedBox",
    "ChRoundedCylinder", "ChTriangle", "ChLineSegment", "ChLineArc", "ChLinePath", "ChLinePoly", "ChLineBezier",
    "ChLineBSpline", "ChLineNurbs", "ChLineCamTranslatingInline", "ChLineCamTranslatingOffset", "ChLineCamTranslatingFlat",
    "ChLineCamOscillatingRoller", "ChLineCamOscillatingFlat", "ChSurfaceNurbs", "ChTriangleMeshConnected", "ChTriangleMeshSoup"];
const types = ["NONE", "SPHERE", "ELLIPSOID", "BOX", "CYLINDER", "TRIANGLE", "CAPSULE", "CONE", "LINE", "LINE_ARC",
    "LINE_BEZIER", "LINE_CAM", "LINE_PATH", "LINE_POLY", "LINE_SEGMENT", "ROUNDED_BOX", "ROUNDED_CYLINDER", "TRIANGLEMESH",
    "TRIANGLEMESH_CONNECTED", "TRIANGLEMESH_SOUP"];
const flag = b => b === null ? -1 : Number(b);
let full = 0, count = 0;
for (const r of rows.filter(r => r[0] === 0)) {
    const className = classes[r[1]];
    const g = await createGeometry(module, r[2] === 0 ? {className} : {archive: archives[full++][1]});
    const s = g.state();
    assert.equal(s.className, className);
    assert.equal(s.type, types[r[3]]);
    // C++ had SetComplexity(45), which only a cam keeps.
    const complexity = s.type === "LINE_CAM" ? 45 : s.complexity ?? -1;
    near([s.manifoldDimension, flag(s.isClosed), flag(s.isClosedU), flag(s.isClosedV), flag(s.isClosedW), complexity,
        ...s.boundingBox.min, ...s.boundingBox.max, s.boundingRadius ?? -1], r.slice(4, 17), className);
    // ChBox::Evaluate scales by half of each length.
    if (r[17] === 1) near(g.evaluate(0.2, 0.4, 0.9), r.slice(18).map(x => className === "ChBox" ? 2 * x : x), className);
    if (r[2] === 1) assert.deepEqual((await g.clone()).state(), s);
    count++;
}
assert.deepEqual([full, count], [14, 38]);
const boxes = await createAabbTools(module);
let written = 0;
for (const [name, json] of archives) {
    if (name.startsWith("cam")) continue;
    const integer = name === "int-aabb";
    if (name.endsWith("aabb")) {
        const box = boxes.fromArchive(json, {integer});
        assert.deepEqual([box.min, box.max], integer ? [[-1, 2, 3], [4, 5, 6]] : [[1, 2, 3], [4, 5.5, 6]]);
        assert.deepEqual(JSON.parse(boxes.archive(box, {integer})).aabb, JSON.parse(json).geometry);
        if (integer) assert.deepEqual(boxes.intSize(box), [5, 3, 3]);
    } else {
        same((await createGeometry(module, {archive: json})).archive(), json, name);
    }
    written++;
}
assert.equal(written, 20);
assert.throws(() => boxes.intSize({min: [-2147483647, 0, 0], max: [2147483647, 1, 1]}), RangeError);
// The options of createCollisionShape build the same geometry as the archive.
for (const [name, options] of [
    ["item0", {type: "sphere", radius: 0.3}], ["item2", {type: "box", lengths: [1, 2, 3]}],
    ["item3", {type: "cylinder", radius: 0.25, height: 1.5}], ["item4", {type: "capsule", radius: 0.25, height: 1.5}],
    ["item8", {type: "triangle", vertices: [[1, 2, 3], [-4, 5, 6], [7, 8, 10]]}],
    ["item9", {type: "segment2D", start: [1, 2, 3], end: [-4, 5, 6]}],
    ["item10", {type: "arc2D", origin: [1, 2, 3], radius: 2, angle1: 0.125, angle2: 1.25, counterclockwise: true}],
]) same((await createGeometry(module, options)).archive(), text[name], name);
const path = JSON.parse((await createGeometry(module, {archive: text.item11})).archive()).geometry;
assert.deepEqual(path.end_times, [0.125, 0.625, 2.625]);
assert.equal(path.lines[1]._type, "ChLineArc");

const kinds = ["translatingInline", "translatingOffset", "translatingFlat", "oscillatingRoller", "oscillatingFlat"];
for (const [k, r] of rows.filter(r => r[0] === 1).entries()) {
    const library = await createFunctionLibrary(module);
    const cam = await createCam(module, {archive: text[`cam${k}`], motion: x => library.sample("law", x),
        motionWeight: x => x < 3 ? 0.5 : 2});
    library.load("law", cam.motionArchive);
    const s = cam.state();
    near([kinds.indexOf(s.type), s.baseRadius, ...s.origin, s.phase, Number(s.negative), Number(s.internal), s.complexity,
        Number(s.isClosed), ...cam.evaluate(0.3).point, ...[0, 0.2, 0.6, 1].map(cam.weight)], r.slice(1), `cam ${k}`);
    same(cam.archive(library.toJson("law")), text[`cam${k}`], `cam ${k}`);
    const {baseRadius, isClosed, type, origin, phase, negative, internal, complexity, ...dimensions} = s;
    const other = await createCam(module, {type, empty: true});
    assert.deepEqual([other.state().baseRadius, other.state().isClosed], [0, true]);
    assert.throws(() => other.evaluate(0.3), RangeError);
    other.initialize({type, ...dimensions, ...(type.startsWith("translating") ? {baseRadius} : {})});
    other.set({origin, phase, negative, internal, complexity});
    assert.deepEqual(other.state(), s);
    assert.throws(() => other.set({phase: NaN}), RangeError);
    assert.throws(() => other.set({complexity: 0}), RangeError);
    assert.throws(() => other.weight(1.5), RangeError);
    assert.deepEqual(other.state(), s);
}

for (const r of rows.filter(r => r[0] === 2)) {
    const property = {name: "p", kind: ["scalar", "vector", "quaternion", "color"][r[1]], min: 0, max: 1,
        data: [[1.5, 2.5], [1, 2, 3, 4, 5, 6], [1, 2, 3, 4, 5, 6, 7, 8], [0.5, 0.25, 0, 0, 0.125, 1]][r[1]]};
    const got = [];
    let p = property;
    for (const n of [1, 4]) {
        p = await resizeMeshProperty(module, p, n, {compiledQuirks: true});
        got.push(n, ...p.data);
    }
    near(got, r.slice(2), property.kind);
    const reset = await resizeMeshProperty(module, property, 2);
    assert.ok(reset.data.every(x => x === (property.kind === "color" ? 1 : 0)) && reset.data.length === property.data.length);
    assert.equal((await resizeMeshProperty(module, property, 0)).data.length, 0);
}

const surface = {degrees: [2, 2], knots: [[0, 0, 0, 0.5, 2, 2, 2], [-1, -1, -1, 0.25, 1, 1, 1]]};
const weights = [1, 0.5, 2, 1, 3, 1, 0.25, 1, 1, 2, 1, 0.75, 0.5, 1, 1, 2];
let bases = 0;
for (const r of rows.filter(r => r[0] === 3)) {
    const b = await surfaceBasis(module, {...surface, weights: r[1] ? weights : null}, [r[2], r[3]], 2);
    assert.deepEqual([b.first, b.size], [r.slice(4, 6), [3, 3]]);
    near([b.R, b.du, b.dv, b.duu, b.dvv, b.duv].flat(), r.slice(6), "surface basis");
    bases++;
}
assert.equal(bases, 30);
const first = await surfaceBasis(module, surface, [0.25, 0], 1);
assert.deepEqual(Object.keys(first), ["first", "size", "R", "du", "dv"]);
await assert.rejects(surfaceBasis(module, {...surface, weights: weights.slice(1)}, [0, 0]), RangeError);
await assert.rejects(surfaceBasis(module, surface, [0, 0], 3), RangeError);

const models = await createCollisionModels(module);
const collision = await lines("collision-archive.txt");
for (const [name, json] of collision) {
    const item = name.startsWith("model") ? models.fromArchive(json) : await createCollisionShape(module, {archive: json});
    same(item.archive({compiledQuirks: true}), json, name);
    if (!["segment", "connected-triangle", "model", "model-empty"].includes(name)) same(item.archive(), json, name);
}
assert.equal(collision.length, 24);
const model = models.create();
model.setFamily(3);
model.disallowCollisionsWith(5);
const copy = quirks => models.fromArchive(model.archive({compiledQuirks: quirks})).state();
assert.deepEqual([copy(false).familyGroup, copy(false).familyMask], [8, 0x7fdf]);
assert.deepEqual([copy(true).familyGroup, copy(true).familyMask], [1, 0x7fff]);
const segment = await createCollisionShape(module, {type: "segment", points: [[1, 0, 0], [0, 1, 0]], owns: [true, false], radius: 0.125});
const segmentCopy = await createCollisionShape(module, {archive: segment.archive()});
assert.deepEqual(segmentCopy.state().parameters, segment.state().parameters);
const report = await createUnsupportedShapeReport(module);
assert.match(report("cone", "Bullet collision"), /^Warning: the Bullet collision system does not support collision shapes of type CONE;/);
assert.equal(report("cone", "Bullet collision"), null);
assert.notEqual(report("cone", "Multicore collision"), null);

await assert.rejects(createGeometry(module, {archive: text.item0.replace("0.3", "-0.3")}), RangeError);
await assert.rejects(createGeometry(module, {className: "ChLine"}), RangeError);
await assert.rejects(createCam(module, {archive: text.item0}), RangeError);
await assert.rejects(createCollisionShape(module, {archive: "{}"}), RangeError);
assert.throws(() => models.fromArchive(text.item0), RangeError);
assert.throws(() => boxes.fromArchive(text["int-aabb"]), RangeError);
console.log(`geometry-any: ${count} geometries, ${archives.length + collision.length} archives, 5 cams, ${bases} surface bases, largest error ${worst}`);

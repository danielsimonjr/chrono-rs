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
    const before = g.state();
    g.update();
    const s = g.state();
    assert.deepEqual(s, before);
    assert.equal(s.className, className);
    assert.equal(s.type, types[r[3]]);
    // C++ had SetComplexity(45), which only a cam keeps.
    const complexity = s.type === "LINE_CAM" ? 45 : s.complexity ?? -1;
    near([s.manifoldDimension, flag(s.isClosed), flag(s.isClosedU), flag(s.isClosedV), flag(s.isClosedW), complexity,
        ...s.boundingBox.min, ...s.boundingBox.max, s.boundingRadius ?? -1], r.slice(4, 17), className);
    // ChBox::Evaluate scales by half of each length; the default evaluates over the whole length.
    if (r[17] === 1) near(g.evaluate(0.2, 0.4, 0.9), r.slice(18).map(x => className === "ChBox" ? 2 * x : x), className);
    if (r[17] === 1 && className === "ChBox") {
        // ChBox.cpp:33 scales by the half lengths: the compiled quirk replays it as compiled.
        const q = await createGeometry(module, r[2] === 0 ? {className, compiledQuirks: true}
            : {archive: archives[full - 1][1], compiledQuirks: true});
        near(q.evaluate(0.2, 0.4, 0.9), r.slice(18, 21), className);
    }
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
assert.equal(written, 21);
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
    assert.throws(() => other.set({complexity: 2 ** 31}), RangeError);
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
    if (name !== "model-shared") same(item.archive({compiledQuirks: true}), json, name);
    // C++ writes a shared shape, mesh or path again as a reference; the port writes each use in full.
    if (!["segment", "connected-triangle", "model", "model-empty", "model-shared"].includes(name)) same(item.archive(), json, name);
    if (name === "model-shared") assert.equal(item.state().numShapes, 6);
}
assert.equal(collision.length, 26);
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
// The largest input that the boundary accepts is refused without a copy of it.
const imports = Object.fromEntries(WebAssembly.Module.imports(module).map(i => [i.module, {}]));
for (const [name, bytes, call, refused] of [
    ["aabb_from_archive", true, w => w.aabb_from_archive(0), 0],
    ["any_geometry_new_archive", true, w => w.any_geometry_new_archive(), 0],
    ["collision_shape_new_archive", true, w => w.collision_shape_new_archive(), 0],
    ["collision_model_new_archive", true, w => w.collision_model_new_archive(), -1],
    ["cam_new_archive", true, w => w.cam_new_archive(), 0],
    ["mesh_property_set_size", false, w => w.mesh_property_set_size(0, 1, 0), -1],
    ["bspline_surface_basis", false, w => w.bspline_surface_basis(1, 4194302, 1, 4194302, 0, 0, 0, 0), 0],
]) {
    const wasm = (await WebAssembly.instantiate(module, imports)).exports;
    const size = 64 * 2 ** 20;
    const offset = (bytes ? wasm.input_buffer(size) : wasm.mesh_values(size / 8)) >>> 0;
    assert.notEqual(offset, 0);
    if (bytes) {
        new Uint8Array(wasm.memory.buffer, offset, size).fill(32);
    } else {
        // Two valid uniform knot vectors.
        new Float64Array(wasm.memory.buffer, offset, size / 8).forEach((_, i, a) => { a[i] = i % (size / 16); });
    }
    assert.equal(call(wasm), refused, name);
    assert.ok(wasm.memory.buffer.byteLength < 96 * 2 ** 20, `${name}: ${wasm.memory.buffer.byteLength / 2 ** 20} MiB`);
}
// A refused surface basis leaves its input in mesh_values for the next call.
{
    const wasm = (await WebAssembly.instantiate(module, imports)).exports;
    const offset = wasm.mesh_values(8) >>> 0;
    new Float64Array(wasm.memory.buffer, offset, 8).set([0, 0, 1, 1, 0, 0, 1, 1]);
    assert.equal(wasm.bspline_surface_basis(1, 3, 1, 2, 0, 0.5, 0.5, 0), 0);
    assert.equal(wasm.bspline_surface_basis(1, 2, 1, 2, 0, 0.5, 0.5, 0), 2 + 4);
}
// A document near the 2 MiB limit is read within the same memory.
{
    const wasm = (await WebAssembly.instantiate(module, imports)).exports;
    const vertex = '{"x":1,"y":0,"z":0}';
    const hull = Object.fromEntries(collision).hull;
    const count = Math.floor((2 ** 21 - 2000) / (vertex.length + 1));
    const points = `"points":[{"_version_N6chrono9ChVector3IdEE":0,"x":0,"y":0,"z":0}${`,${vertex}`.repeat(count)}]`;
    const document = new TextEncoder().encode(hull.replace(/"points": \[.*\]/, points));
    assert.ok(document.length > 2 ** 21 - 2000 && document.length <= 2 ** 21, `${document.length} bytes`);
    const offset = wasm.input_buffer(document.length) >>> 0;
    new Uint8Array(wasm.memory.buffer, offset, document.length).set(document);
    assert.equal(wasm.collision_shape_new_archive(), 1);
    const memory = wasm.memory.buffer.byteLength / 2 ** 20;
    assert.ok(memory < 96, `${memory} MiB`);
}
// What the C++ readers and setters take, through JavaScript.
{
    const shapes = Object.fromEntries(collision);
    assert.equal((await createCollisionShape(module, {type: "sphere", radius: 0})).state().radius, 0);
    const arc = shapes["arc2d-empty"].replace('"radius": 1,', '"radius": 0,');
    assert.ok((await createCollisionShape(module, {archive: arc})).archive().includes('"radius":0,'));
    const segment = (await createGeometry(module, {className: "ChLineSegment"})).archive()
        .replace('"closed":false', '"closed":true');
    assert.equal((await createGeometry(module, {archive: segment})).state().isClosed, true);
    assert.ok((await createGeometry(module, {className: "ChLineArc"})).archive().includes('"e0":0,'));
    const empty = await createCam(module, {type: "translatingFlat", empty: true});
    const law = '{"function":{"_type":"ChFunctionConst","_object_ID":1000000001,"_version_ChFunctionConst":0,' +
        '"_version_N6chrono10ChFunctionE":0,"m_constant":0}}';
    assert.equal((await createCam(module, {archive: empty.archive(law)})).state().baseRadius, 0);
    empty.set({complexity: -3});
    assert.equal(empty.state().complexity, -3);
}
console.log(`geometry-any: ${count} geometries, ${archives.length + collision.length} archives, 5 cams, ${bases} surface bases, largest error ${worst}`);

// ChVisualShape properties, ChVisualShapeModelFile, ChVisualShapeLine,
// ChVisualShapePath and ChVisualShapeTriangleMesh through Wasm, against
// src/tests/rust/assets-data-shapes.sh, to the bit.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createAssetShapes } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"
));
const rows = (await readFile(new URL("assets-data-shapes.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const find = (step, c) => rows.find(r => r[0] === step && r[1] === c).slice(2);
const flat = b => [...b.min, ...b.max];
const text = which => String.fromCharCode(...find(6, which));
const s = await createAssetShapes(module);
const OBJ = "v -1.5 0.25 2\nv 3 -0.75 2.5\nv 0.5 4 -1.25\nv 0.125 0.5 0.75\nf 1 2 3\nf 1 3 4\n";

const p = s.properties;
const props = () => [p.isVisible(), p.isMutable(), p.isDoubleFaced()].map(Number).concat(p.getNumMaterials());
assert.deepEqual(props(), find(0, 0));
p.setMutable(true);
p.setDoubleFaced(true);
p.setVisible(false);
assert.deepEqual(props(), find(0, 1));
s.reset();
const red = [0.75, 0.25, 0.125], blue = [0.1, 0.2, 0.9];
assert.throws(() => p.setMaterial(3, red), RangeError);
assert.deepEqual([p.getNumMaterials()], find(1, 0));
p.setMaterial(0, red);
assert.deepEqual([p.getNumMaterials(), p.getMaterialDiffuse(0)[0]], find(1, 1));
assert.deepEqual([p.addMaterial(blue), p.getNumMaterials()], find(1, 2));
assert.throws(() => p.setMaterial(5, blue), RangeError);
p.setMaterial(0, blue);
assert.deepEqual([p.getNumMaterials(), p.getMaterialDiffuse(0)[2], p.getMaterialDiffuse(1)[2]], find(1, 3));
assert.throws(() => p.getMaterialDiffuse(2), RangeError);
assert.throws(() => p.addMaterial([2, 0, 0]), RangeError);
assert.equal(p.getNumMaterials(), 2);

const f = s.modelFile;
let r = find(2, 0);
assert.equal(f.getFilename().length, r[0]);
assert.deepEqual(f.getScale(), r.slice(1, 4));
assert.deepEqual(flat(f.getBoundingBox(OBJ)), r.slice(4));
f.setScale(2.5);
const scales = f.getScale();
f.setScale([0.5, 1.5, -2]);
assert.deepEqual([...scales, ...f.getScale()], find(2, 1));
assert.throws(() => f.setScale([NaN, 1, 1]), RangeError);
assert.deepEqual(f.getScale(), [0.5, 1.5, -2]);
const stl = new Uint8Array(84 + 2 * 50);
const view = new DataView(stl.buffer);
view.setUint32(80, 2, true);
[[0, 0, 1, 0, 0, 0, 2, 0, 0, 0, 3, 0.5], [0, 1, 0, 0, 0, 0, 0, 3, 0.5, -1, 0.25, 4]].forEach((t, i) =>
    t.forEach((v, j) => view.setFloat32(84 + 50 * i + 4 * j, v, true)));
for (const [c, name, contents] of [[2, "box.obj", OBJ], [3, "wedge.stl", stl], [4, "box.ply", OBJ], [5, "missing.obj", new Uint8Array(0)]]) {
    f.setFilename(`/tmp/${name}`);
    assert.deepEqual(flat(f.getBoundingBox(contents)), find(2, c), name);
}
const ASCII_STL = "solid wedge\nfacet normal 0 0 1\nouter loop\nvertex 0 0 0\nvertex 2 0 0\nvertex 0 3 0.5\nendloop\nendfacet\nfacet normal 0 1 0\nouter loop\nvertex 0 0 0\nvertex 0 3 0.5\nvertex -1 0 4\nendloop\nendfacet\nendsolid wedge\n";
f.setFilename("/tmp/ascii.stl");
assert.deepEqual(flat(f.getBoundingBox(ASCII_STL, { compiled: true })), find(2, 6));
assert.deepEqual(flat(f.getBoundingBox(ASCII_STL)), [-1, 0, 0, 2, 3, 4]);
assert.deepEqual(flat(f.getBoundingBox(stl, { compiled: true })), find(2, 3));
// A missing STL file: the C++ crashes in loadstl; both forms give the empty box.
f.setFilename("/tmp/missing.stl");
for (const compiled of [false, true]) {
    assert.deepEqual(flat(f.getBoundingBox(new Uint8Array(0), { compiled })), find(2, 5));
}
f.setFilename("meshes/wheel.obj");
assert.equal(f.getFilename(), text(0));
assert.throws(() => f.setFilename("x".repeat(4097)), RangeError);
assert.equal(f.getFilename(), text(0));

const l = s.line;
r = find(3, 0);
assert.deepEqual([l.getNumRenderPoints(), l.getThickness(), ...flat(l.getBoundingBox())], r);
l.setNumRenderPoints(64);
l.setThickness(2.5);
l.setName("guide rail");
l.setLineGeometryBezier("3 9\n0 0 0 -1 -1 -1 1 1 1\n4 -1 2 3 -2 1 9 9 9\n-3 6 0.5 -3 5 0 -2 7 1\n");
assert.deepEqual([l.getNumRenderPoints(), l.getThickness(), ...flat(l.getBoundingBox())], find(3, 1));
l.setLineGeometrySegment([1, 2, 3], [4, 5, 6]);
assert.deepEqual(flat(l.getBoundingBox()), find(3, 2));
assert.equal(l.getName(), text(1));
assert.throws(() => l.setNumRenderPoints(2 ** 20 + 1), RangeError);
assert.throws(() => l.setNumRenderPoints(1.5), RangeError);
assert.throws(() => l.setThickness(Infinity), RangeError);
assert.throws(() => l.setLineGeometryBezier("2 9\n0 0 0\n"), RangeError);
assert.equal(l.getNumRenderPoints(), 64);

const pa = s.path;
r = find(4, 0);
assert.deepEqual([pa.getNumRenderPoints(), pa.getThickness(), ...flat(pa.getBoundingBox())], r);
assert.equal(pa.getPathGeometry(), null);
pa.setPathGeometry({ pieces: [{ type: "segment", start: [0, 0, 0], end: [1, 2, 2] }] });
assert.deepEqual(pa.getPathGeometry(), { pieces: 1, duration: 1, length: 3, closed: false });
const side = (start, end, duration) => ({ type: "segment", start, end, duration });
pa.setPathGeometry({ pieces: [side([0, 0, 0], [3, 0, 0], 2), side([3, 0, 0], [0, 4, 0], 1), side([0, 4, 0], [0, 0, 0], 1)], closed: true });
assert.deepEqual(pa.getPathGeometry(), { pieces: 3, duration: 4, length: 12, closed: true });
pa.setPathGeometry({ pieces: [side([0, 0, 0], [1, 2, 2], 1)] });
// As in C++, the bounding box ignores the path.
assert.deepEqual(flat(pa.getBoundingBox()), r.slice(2));
assert.throws(() => pa.setPathGeometry({ pieces: [] }), RangeError);
assert.throws(() => pa.setPathGeometry({ pieces: [{ type: "segment", start: [0, 0, NaN], end: [1, 2, 2] }] }), RangeError);
assert.deepEqual(pa.getPathGeometry(), { pieces: 1, duration: 1, length: 3, closed: false });
pa.setNumRenderPoints(17);
pa.setThickness(0.25);
assert.deepEqual([pa.getNumRenderPoints(), pa.getThickness()], find(4, 1));

const m = s.mesh;
const meshState = () => [m.isWireframe(), m.isBackfaceCull(), m.isFixedConnectivity()].map(Number)
    .concat(m.getModifiedVertices().length, m.getScale(), flat(m.getBoundingBox()), m.getModifiedVertices());
assert.deepEqual(meshState(), find(5, 0));
m.setMesh(OBJ);
m.setWireframe(true);
m.setBackfaceCull(true);
m.setFixedConnectivity();
m.setModifiedVertices([3, 0, 2]);
m.setScale([2, 3, 4]);
m.setName("hull");
assert.deepEqual(meshState(), find(5, 1));
assert.equal(m.getName(), text(2));
assert.throws(() => m.setMesh("f 1 2 3\n"), RangeError);
assert.throws(() => m.setModifiedVertices([1.5]), RangeError);
assert.deepEqual(m.getModifiedVertices(), [3, 0, 2]);
// Largest accepted list and one more.
const big = Array(1 << 20).fill(7);
m.setModifiedVertices(big);
assert.equal(m.getModifiedVertices().length, 1 << 20);
assert.throws(() => m.setModifiedVertices([...big, 7]), RangeError);
assert.equal(m.getModifiedVertices().length, 1 << 20);
m.setName("");
assert.equal(m.getName(), "");
const c = s.camera;
const camState = () => [...c.getPosition(), ...c.getAimPoint(), ...c.getUpVector(), c.getAngle(), c.getFOV(), c.getHVratio(), Number(c.isOrthographic())];
assert.deepEqual(camState(), find(7, 0));
c.setPosition([3, -2, 7.5]);
c.setAimPoint([0.5, 0.25, -1]);
c.setUpVector([0.3, 2, -0.4]);
c.setAngle(35);
c.setFOV(1.25);
c.setHVratio(16 / 9);
c.setOrthographic(true);
c.update();
assert.deepEqual(camState(), find(7, 1));
c.setUpVector([0, 0, 0]);
assert.deepEqual(camState(), find(7, 2));
assert.throws(() => c.setPosition([NaN, 0, 0]), RangeError);
assert.throws(() => c.setFOV(Infinity), RangeError);
assert.deepEqual(camState(), find(7, 2));
// Text inputs above 8 MiB are refused, so one call stays below 96 MiB: a
// 26 MB OBJ text grew the memory to 245 MiB before this limit.
{
    const lines = [];
    let size = 0;
    for (let i = 0; size < 7.5 * 1024 * 1024; i++) {
        const l = `v ${i % 1000} ${(i * i) % 7} ${i % 13}\n`;
        lines.push(l);
        size += l.length;
    }
    const obj = lines.join("") + "f 1 2 3\n";
    s.mesh.setMesh(obj);
    assert.ok(s.memoryBytes() < 96 * 1024 * 1024, `${s.memoryBytes()}`);
    const big = obj + "#".repeat(1024 * 1024) + "\n";
    assert.throws(() => s.mesh.setMesh(big), RangeError);
    assert.throws(() => s.line.setLineGeometryBezier(big), RangeError);
    s.modelFile.setFilename("big.obj");
    assert.throws(() => s.modelFile.getBoundingBox(big), RangeError);
    s.mesh.setMesh(OBJ);
}
assert.ok(s.memoryBytes() < 96 * 1024 * 1024, `${s.memoryBytes()}`);
console.log(`assets_data_shapes: ${rows.length} rows, largest error 0`);

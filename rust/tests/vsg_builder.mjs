// The Wasm twin of tests/vsg_builder.rs: tests/vsg-builder.csv, the draws of the real ShapeBuilder, against the packed
// buffers of createRenderScene and the meshes of createVsgMeshes and vsgSurface.
// Tolerance, declared before the comparison: 1e-6 for the single-precision numbers of size 1; indices and counts exactly.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createLinePath, createNurbsSurface, createVsgMeshes } from "../web/chrono.mjs";
import { createRenderScene } from "../web/render.mjs";

const module = await WebAssembly.compile(await readFile(process.argv[2]));
const table = (await readFile(new URL("./vsg-builder.csv", import.meta.url), "utf8")).trim().split("\n").map(l => l.split(",").map(Number));
const rows = (kind, c, draw) => table.filter(r => r[0] === kind && r[1] === c && r[2] === draw).map(r => r.slice(3));
const draws = c => table.find(r => r[0] === 0 && r[1] === c)[2];
let compared = 0, largest = 0;
function close(actual, expected, what) {
    assert.equal(actual.length, expected.length, what);
    expected.forEach((e, i) => {
        const d = Math.abs(actual[i] - e);
        assert.ok(d <= 1e-6, `${what}: ${actual[i]} against ${e}`);
        largest = Math.max(largest, d);
    });
    compared++;
}

const scene = await createRenderScene(module);
const plain = scene.material();
const F = scene.layout.attributes.reduce((n, [, size]) => n + size, 0);
const sizes = () => [scene.buffer(6, Float32Array).length / F, scene.buffer(7, Uint32Array).length];
// Add to the scene and compare the new vertices and triangles with a draw that keeps every `skip`-th of them.
function mesh(add, c, draw, skip = 1) {
    const [v0, i0] = sizes();
    add();
    const [v1, i1] = sizes(), what = `case ${c} draw ${draw}`;
    assert.deepEqual(rows(5, c, draw), [[v1 - v0, i1 - i0]], what);
    const vertices = scene.buffer(6, Float32Array).slice(v0 * F), indices = scene.buffer(7, Uint32Array).slice(i0);
    const points = rows(1, c, draw), triangles = rows(2, c, draw);
    assert.deepEqual([points.length, triangles.length], [Math.ceil((v1 - v0) / skip), Math.ceil((i1 - i0) / 3 / skip)], what);
    points.forEach((e, k) => close(vertices.subarray(k * skip * F, k * skip * F + F), e, what));
    triangles.forEach((e, k) => assert.deepEqual(Array.from(indices.subarray(3 * k * skip, 3 * k * skip + 3), i => i - v0), e, what));
}
// The corners of the quads of a line mesh: the start and the end of each segment with their colors.
function lines(segments, c) {
    const [v0] = sizes();
    scene.lines(segments);
    const vertices = scene.buffer(6, Float32Array).slice(v0 * F), points = rows(3, c, 0), [[topology]] = rows(4, c, 0);
    const n = vertices.length / F / 4, step = topology === 1 ? 1 : 2;
    assert.equal(n, Math.ceil((points.length - 1) / step), `case ${c}`);
    for (let k = 0; k < n; k++) {
        for (const [corner, e] of [[4 * k, points[step * k]], [4 * k + 2, points[step * k + 1]]]) {
            const v = vertices.subarray(corner * F, corner * F + F);
            close([...v.subarray(0, 3), ...v.subarray(8, 11)], e, `case ${c} segment ${k}`);
        }
    }
}

// Primitive shapes: the builder has 24 divisions by default, as the scene; cases 80 to 87 have 10.
const shapes = [["box", [2, 2, 2]], ["die", [2, 2, 2]], ["sphere", [1]], ["cylinder", [1, 1]], ["capsule", [1, 2]], ["cone", [1, 1]],
    ["roundedBox", [2, 1, .5, .125]], ["roundedCylinder", [.75, 2, .25]]];
for (const first of [0, 80]) {
    shapes.forEach((s, c) => mesh(() => scene.shape(...s, plain), first + c, 0, 13));
    scene.setDivisions(10);
}
for (const n of [0, 3, 257, 4.5, NaN]) assert.throws(() => scene.setDivisions(n), RangeError);

// Surfaces.
const surface = await createNurbsSurface(module, { degreeU: 2, degreeV: 1,
    points: [[[0, 0, 0], [0, 1, .25]], [[1, 0, .5], [1, 1.5, 1]], [[2, .25, 0], [2.5, 1, -.5]]] });
for (const [c, resolution] of [[10, [1, 1]], [11, [3, 2]]]) mesh(() => scene.mesh(surface.vsgSurface({ resolution })), c, 0);
for (const resolution of [[0, 1], [1, .5], [64, 64], [65536, 65536], [1]]) assert.throws(() => surface.vsgSurface({ resolution }), RangeError);
assert.equal(surface.vsgSurface({ resolution: [63, 64] }).positions.length, 3 * 253 * 257);

// Triangle meshes.
const meshes = await createVsgMeshes(module);
const color = [.3, .6, .9];
const patch = parts => ({
    mesh: { vertices: [[0, 0, 0], [1, 0, .25], [0, 1, 0], [1, 1, .75]], triangles: [[0, 1, 2], [1, 3, 2]] },
    ...parts & 1 && { normals: [0, 0, 1, 0, 1, 0, 1, 0, 0, 0, .6, .8] }, ...parts & 2 && { normalIndices: [3, 1, 0, 2, 2, 1] },
    ...parts & 4 && { uv: [0, .125, 1, .25, .5, .75, -1, 2] }, ...parts & 8 && { uvIndices: [2, 0, 1, 3, 1, 0] },
    ...parts & 16 && { colors: [1, 0, 0, 0, .5, 0, 0, 0, .25, .1, .2, .3] }, ...parts & 32 && { colorIndices: [1, 1, 0, 3, 2, 0] },
    ...parts & 64 && { materialIndices: [1, 0] },
});
for (const [c, parts] of [[20, 0], [21, 63], [22, 21], [23, 55]]) mesh(() => scene.mesh(meshes.colorSoup(patch(parts), { color })), c, 0);
for (const [c, parts] of [[30, 0], [31, 21], [32, 63]]) mesh(() => scene.mesh(meshes.colorSmooth(patch(parts), { color })), c, 0);
for (const [c, parts, scales] of [[40, 4, [[2, 3]]], [41, 15, [[2, 3]]], [42, 79, [[2, 3], [1, 1], [1, 1]]]]) {
    const list = meshes.materials(patch(parts), scales);
    assert.equal(list.length, draws(c));
    list.forEach((m, draw) => mesh(() => scene.mesh(m), c, draw));
}

// Symbols and lines.
const own = [[.2, .4, .8], [1, 1, 1], [.9, .3, .3]];
for (const [c, options] of [[50, undefined], [51, { darkness: .5 }], [52, { darkness: .75, colors: own }]]) lines(meshes.frameSymbol(options), c);
const segment = { type: "segment", start: [1, 2, 3], end: [-1, .5, 4], duration: 1 };
const arc = { type: "arc", center: [.5, 0, 0], radius: 2, angle1: .25, angle2: 1.75 };
for (const [c, pieces, points] of [[60, [arc], 7], [61, [segment, { ...arc, duration: 2.5 }], 8], [62, [segment, { ...arc, duration: 2.5 }], 11]]) {
    const path = await createLinePath(module, { pieces }), positions = path.vsgStrip(points);
    for (const n of [1, 2.5, 65537, NaN]) assert.throws(() => path.vsgStrip(n), RangeError);
    const at = i => positions.subarray(3 * i, 3 * i + 3);
    lines(Array.from({ length: points - 1 }, (_, i) => [...at(i), ...at(i + 1), ...color, ...color]).flat(), c);
}
// CreateUnitSegment: one segment along Y.
lines([0, -.5, 0, 0, .5, 0, ...color, ...color], 70);

// Refused input leaves the instance usable.
const same = () => meshes.colorSoup(patch(63), { color });
const before = same();
assert.throws(() => meshes.colorSoup({ ...patch(63), normalIndices: [3, 1, 0, 2, 2, 9] }), RangeError);
assert.throws(() => meshes.colorSoup(patch(0), { color: [1.5, 0, 0] }), RangeError);
assert.throws(() => meshes.colorSmooth(patch(0), { color: [1, NaN, 0] }), RangeError);
for (const scales of [[], [[NaN, 1]], [[1e300, 1], [1, 1]], Array(257).fill([1, 1])]) assert.throws(() => meshes.materials(patch(68), scales), RangeError);
assert.throws(() => meshes.materials(patch(0), [[1, 1], [1, 1]]), RangeError);
assert.equal(meshes.materials({ ...patch(0), materialIndices: [-1, 0] })[0].positions.length, 9);
for (const darkness of [-.1, 1.1, NaN]) assert.throws(() => meshes.frameSymbol({ darkness }), RangeError);
assert.throws(() => meshes.frameSymbol({ colors: [[1.5, 0, 0], [1, 1, 1], [1, 1, 1]] }), RangeError);
assert.deepEqual(same(), before);
console.log(`vsg-builder: ${compared} vertices, largest difference ${largest.toExponential(1)}`);

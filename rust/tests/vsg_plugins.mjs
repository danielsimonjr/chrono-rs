// Force networks, vibration modes and flexible bodies of the Wasm module against vsg-plugins.csv.
// node rust/tests/vsg_plugins.mjs chrono_rs.wasm
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createRenderScene } from "../web/render.mjs";

const module = await WebAssembly.compile(await readFile(process.argv[2]));
const text = await readFile(new URL("vsg-plugins.csv", import.meta.url), "utf8");
const rows = text.trim().split("\n").map(line => line.split(",").map(Number));
const of = kind => rows.filter(r => r[0] === kind).map(r => r.slice(1));
const distance = (a, b) => Math.hypot(...Array.from(a, (x, i) => x - b[i]));
const pose = v => ({ position: v.slice(0, 3), rotation: v.slice(3, 7) });
const view = { width: 64, height: 64, camera: { eye: [0, -1, 0] } };

// Networks: the instance matrix takes the ends of the unit cylinder to both points.
const sets = [];
for (const [kind, ...v] of rows) {
    if (kind === 0) sets.push({ settings: v, segments: [], expected: [] });
    if (kind !== 1 && kind !== 2) continue;
    const set = sets.at(-1), color = v.slice(7, 10);
    set.segments.push({ from: v.slice(0, 3), to: v.slice(3, 6), value: v[6], ...color[0] >= 0 && { color, radius: v[10] } });
    set.expected.push({ color: v.slice(-3), radius: kind === 1 ? v[18] : 1 });
}
let largest = 0;
const scene = await createRenderScene(module);
const network = scene.forceNetwork({ capacity: 12 });
for (const { settings: [cylinders, map, low, high, first, last], segments, expected } of sets) {
    const colors = map < 0 ? { ramp: [[0, 0, 1], [1, 0, 0]] } : { colormap: scene.layout.colormaps[map] };
    const counts = network.set(segments, { lines: !cylinders, ...colors, range: [low, high], radius: [first, last] });
    assert.deepEqual(counts, { shown: 12, dropped: 0, totalDropped: 0 });
    scene.pack(view);
    const instances = scene.buffer(2, Float32Array), size = 16;
    assert.equal(instances.length, size * segments.length);
    segments.forEach(({ from, to }, i) => {
        const m = instances.subarray(size * i, size * (i + 1));
        // Three rows of a matrix.
        const end = s => [0, 1, 2].map(j => m[4 * j + 3] + s * m[4 * j + 2]);
        const radius = Math.hypot(m[0], m[4], m[8]);
        // The axis has a positive Z, so the ends can change places.
        const error = (a, b) => Math.max(distance(end(-.5), a), distance(end(.5), b));
        largest = Math.max(largest, Math.min(error(from, to), error(to, from)), Math.abs(radius - expected[i].radius));
    });
}
console.log(`network: ${sets.length} sets, ${largest} m`);
assert.ok(sets.length === 4 && largest < 2e-6);
const small = scene.forceNetwork({ capacity: 2 });
assert.deepEqual(small.set(sets[0].segments), { shown: 2, dropped: 10, totalDropped: 10 });
assert.deepEqual(small.set(sets[0].segments.slice(0, 1)), { shown: 1, dropped: 0, totalDropped: 10 });
small.visible(false);
assert.throws(() => small.set([], { colormap: "Gray" }));
assert.throws(() => small.set([{ from: [NaN, 0, 0], to: [0, 0, 0] }]));

// Modes.
largest = 0;
const modes = scene.modes(of(3).map(v => ({ frequency: v[1], real: v.slice(2, 14), imaginary: v.slice(14) })));
const start = of(5).map(pose);
for (const [mode, amplitude, speed, fixed, time, ...expected] of of(4)) {
    const shown = modes.show({ mode, amplitude, speed, fixedFrequency: !!fixed });
    assert.equal(shown, Math.min(Math.max(mode, 1), 3));
    modes.poses(start, time).forEach((p, i) => {
        const v = expected.slice(7 * i, 7 * i + 7);
        const sign = p.rotation.reduce((sum, x, j) => sum + x * v[3 + j], 0) < 0 ? -1 : 1;
        largest = Math.max(largest, distance([...p.position, ...p.rotation.map(x => sign * x)], v));
    });
}
console.log(`modes: ${largest}`);
assert.ok(largest < 1e-14);
assert.throws(() => modes.poses(start.slice(1), 0));
assert.throws(() => scene.modes([]));

// A flexible body. A scene mesh has three vertices for each triangle.
const [[count, , coordinates, , , , sections]] = of(10);
const nodes = of(11), triangles = of(13);
const section = v => [{}, { radius: v[151], resolution: v[152] }, { size: v.slice(151) }][v[150]];
const input = {
    positions: nodes.map(v => v.slice(0, 3)), rows: nodes.map(v => v[4]), psi: of(12).flat(), coordinates, triangles,
    solids: of(14).map(v => ({ nodes: v.slice(0, 4), stress: v.slice(4) })),
    beams: of(15).map(v => ({ nodes: v.slice(0, 2), rotation: v.slice(2, 6), stiffness: v.slice(6, 150), section: section(v) })),
};
assert.equal(count, nodes.length);
const flexible = await createRenderScene(module);
const body = flexible.flexibleBody(input, sections);
const faces = of(18);
const quantities = ["none", "displacement", "vonMises", "beamTx", "beamTy", "beamTz", "beamMx", "beamMy", "beamMz"];
const states = [];
for (const [kind, ...v] of rows) {
    if (kind === 16) states.push({ quantity: quantities[v[0]], scale: v[1], pose: pose(v.slice(2)), q: v.slice(9), vertices: [] });
    if (kind === 17) states.at(-1).vertices.push(v);
    if (kind === 19) states.at(-1).range = v;
}
largest = 0;
let mesh;
for (const { vertices, range, ...state } of states) {
    const shown = body.show(state, mesh);
    assert.equal(shown.mesh, mesh ??= shown.mesh);
    assert.ok(distance(shown.range, range) < 1e-12 * (range[1] - range[0]));
    const data = flexible.buffer(6, Float32Array);
    assert.equal(data.length, 36 * faces.length);
    faces.forEach((t, k) => t.forEach((i, j) => {
        const at = 12 * (3 * k + j);
        largest = Math.max(largest, distance(data.subarray(at, at + 3), vertices[i].slice(0, 3)));
        if (!vertices[i][3]) assert.ok(distance(data.subarray(at + 8, at + 11), [.6, .6, .65]) < 1e-6);
    }));
}
console.log(`flexible body: ${states.length} states, ${largest} m`);
assert.ok(states.length === 9 && largest < 1e-6);
assert.deepEqual(body.show({ ...states[1], range: [-1, 2] }, mesh).range, [-1, 2]);
// SetColor: the plain color of the vertices without a value; the positions and the other colors stay.
{
    const { vertices, ...state } = states.find(s => s.vertices.some(v => v[3]) && s.vertices.some(v => !v[3]));
    const color = [.25, .5, .125], view = () => flexible.buffer(6, Float32Array).slice();
    body.show(state, mesh);
    const gray = view();
    body.show({ ...state, color }, mesh);
    const own = view();
    faces.forEach((t, k) => t.forEach((i, j) => {
        const at = 12 * (3 * k + j);
        const want = vertices[i][3] ? gray.subarray(at, at + 12) : [...gray.subarray(at, at + 8), ...color, gray[at + 11]];
        assert.deepEqual(Array.from(own.subarray(at, at + 12)), Array.from(want));
    }));
    for (const bad of [[1.5, 0, 0], [0, NaN, 0], [0, -.1, 0], [1, 1]]) assert.throws(() => body.show({ ...state, color: bad }, mesh), RangeError);
    assert.deepEqual(view(), own);
}
assert.throws(() => body.show({ q: [1] }));
assert.throws(() => flexible.flexibleBody({ ...input, psi: input.psi.slice(1) }));
console.log("vsg_plugins passed");

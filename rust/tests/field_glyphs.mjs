// Replays field-glyphs.csv (ChVisualModelGlyphs::Update and
// ChVisualModelMesh::Update of ChDrawer.h) through WebAssembly with
// createFieldDrawer, as field_glyphs.rs does natively. Tolerance: 3e-14 of
// the largest absolute entry of a row (at least 1), the colors
// exact, 2e-14 for the axes of a tensor up to their sign.
const TOLERANCE = 3e-14, COLOR = 0, AXES = 2e-14;
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { colormapTypes, createFieldDrawer, fieldExtractors, fieldWrappers } from "../web/chrono.mjs";

let memory;
const instantiate = WebAssembly.instantiate;
WebAssembly.instantiate = async (...args) => {
    const result = await instantiate(...args);
    memory = (result.exports ?? result.instance.exports).memory;
    return result;
};
const path = process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm";
const drawer = await createFieldDrawer(await readFile(path));
const rows = (await readFile(new URL("field-glyphs.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const chunks = (v, n) => Array.from({ length: v.length / n }, (_, k) => v.slice(n * k, n * k + n));
const all = (tag, c) => rows.filter(r => r[0] === tag && r[1] === c).map(r => r.slice(2));
const nodes = chunks(all(5, 0)[0], 10).map(n => ({ reference: n.slice(0, 3), pos: n.slice(3, 6), vel: n.slice(6, 9), temperature: n[9] }));
const states = chunks(all(6, 0)[0], 4).map(([temperature, ...pos]) => ({ temperature, pos }));
const elements = [[0, 1, 2, 3], [4, 5, 6, 7, 8, 9, 10, 11]];
const models = { 1: "thermal", 2: "deformation", 3: "thermoDeformation", 4: "generic" };

let compared = 0, worst = 0, worstColor = 0, worstAxis = 0;
function close(got, want, tolerance, what) {
    assert.equal(got.length, want.length, what);
    const scale = want.reduce((m, v) => Math.max(m, Math.abs(v)), 1);
    let largest = 0;
    got.forEach((g, k) => {
        const e = Math.abs(g - want[k]) / scale;
        assert.ok(e <= tolerance, `${what} ${k}: ${g} against ${want[k]}`);
        largest = Math.max(largest, e);
        ++compared;
    });
    return largest;
}
const axes = ([w, x, y, z]) => [
    [1 - 2 * (y * y + z * z), 2 * (x * y + w * z), 2 * (x * z - w * y)],
    [2 * (x * y - w * z), 1 - 2 * (x * x + z * z), 2 * (y * z + w * x)],
    [2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y)]];
const distance = (a, b, sign) => Math.sqrt(a.reduce((s, v, k) => s + (v - sign * b[k]) ** 2, 0));
for (let c = 1; c <= 13; ++c) {
    const [kind, glyphs, position, shrink, order, map, r, g, b, ...props] = all(0, c)[0];
    const properties = chunks(props, 4).map(([x, w, min, max]) => ({ extract: fieldExtractors[x], of: w ? fieldWrappers[w - 1] : null, min, max }));
    const options = { model: models[kind], nodes, elements, order, expansion: 1e-4, rest: 300, extractPosition: position === 1,
        colormap: map < 0 ? null : colormapTypes[map], color: [r, g, b], properties, compiledQuirks: true,
        pointStates: kind === 4 ? [states.slice(0, 1), states.slice(1)] : [] };
    const d = glyphs ? drawer.glyphs(options) : drawer.build({ ...options, shrink });
    const points = glyphs ? d.points : d.vertices;
    const mode = glyphs ? { POINT: 0, VECTOR: 1, TENSOR: 3 }[d.mode] : -1;
    assert.deepEqual([mode, points.length, glyphs ? d.names.length : 0], all(1, c)[0], `case ${c}`);
    worst = Math.max(worst, close(points.flat(), all(2, c)[0], TOLERANCE, `case ${c} positions`));
    worstColor = Math.max(worstColor, close(d.colors.flat(), all(3, c)[0], COLOR, `case ${c} colors`));
    const want = all(4, c);
    assert.equal(d.values.length, want.length);
    d.values.forEach((v, k) => {
        const what = `case ${c} property ${k}`;
        if (want[k].length !== 7 * points.length || points.length === 0) {
            worst = Math.max(worst, close(v.flat(), want[k], TOLERANCE, what));
            return;
        }
        const w = chunks(want[k], 7);
        const eigenvalues = v.flatMap(t => t?.eigenvalues ?? [0, 0, 0]);
        worst = Math.max(worst, close(eigenvalues, w.flatMap(t => t.slice(0, 3)), TOLERANCE, what));
        v.forEach((t, i) => {
            const q = w[i].slice(3);
            assert.equal(t === null, q.every(x => x === 0), what);
            if (t === null) return;
            const other = axes(q);
            axes(t.rotation).forEach((a, j) => {
                const e = Math.min(distance(a, other[j], 1), distance(a, other[j], -1));
                assert.ok(e <= AXES, `${what} axis ${e}`);
                worstAxis = Math.max(worstAxis, e);
                ++compared;
            });
        });
    });
}
// The documented results that differ from the compiled class.
const base = { nodes, elements };
const length = [{ extract: "pos", of: "length" }];
assert.equal(drawer.glyphs({ ...base, properties: length }).points.length, 13);
assert.equal(drawer.glyphs({ ...base, properties: length, compiledQuirks: true }).points.length, 0);
assert.equal(drawer.glyphs({ ...base, properties: [{ extract: "stressCauchy", of: "vonMises" }] }).points.length, 9);
const generic = { ...base, model: "generic", pointStates: [states.slice(0, 1), states.slice(1)], properties: [{ extract: "pointTemperature" }] };
assert.deepEqual(drawer.glyphs(generic).values[0], states.map(s => s.temperature));
assert.deepEqual(drawer.glyphs({ ...generic, compiledQuirks: true }).values[0], states.map(() => 0));
const third = Array.from({ length: 27 }, (_, i) => ({ temperature: 300 + i, pos: [i, 0, 0] }));
const fine = drawer.glyphs({ ...generic, order: 3, pointStates: [states.slice(0, 1), third] });
assert.deepEqual(fine.values[0], [states[0], ...third].map(s => s.temperature));
assert.throws(() => drawer.glyphs({ ...generic, order: 3 }));
const tensor = { ...base, properties: [{ extract: "greenLagrangeStrain" }], colormap: "PLASMA", color: [0, 0, 0] };
assert.ok(drawer.glyphs(tensor).colors.every(c => c.some(x => x > 0)));
assert.ok(drawer.glyphs({ ...tensor, compiledQuirks: true }).colors.flat().every(x => x === 0));
const speed = { ...base, properties: [{ extract: "posDt" }] };
assert.deepEqual(drawer.glyphs(speed).names, ["color", 0]);
assert.deepEqual(drawer.glyphs({ ...speed, compiledQuirks: true }).names, ["color", 0, "V"]);
const flux = { ...base, model: "thermal", properties: [{ extract: "heatFlux" }] };
assert.ok(drawer.build(flux).values[0].every(v => v.some(x => x !== 0)));
assert.ok(drawer.build({ ...flux, compiledQuirks: true }).values[0].flat().every(x => x === 0));

// Rejections; a call after them gives the first answer again.
const before = drawer.glyphs(speed);
for (const bad of [{ properties: [{ extract: "speed" }] }, { properties: [{ extract: "posDt", of: "vonMises" }] },
    { properties: [{ extract: "posDt", max: Infinity }] }, { colormap: "RAINBOW" }, { model: "beam" }, { order: 11 },
    { elements: [[0, 1, 2]] }, { elements: [[0, 1, 2, 13]] }, { model: "generic" }, { properties: new Array(9).fill({ extract: "pos" }) }])
    assert.throws(() => drawer.glyphs({ ...speed, ...bad }), undefined, JSON.stringify(bad));
assert.throws(() => drawer.build({ ...base, properties: [{ extract: "stressCauchy" }] }));
assert.deepEqual(drawer.glyphs(speed), before);
// A new model of both classes is white.
const plain = { nodes, elements, properties: [{ extract: "pos" }] };
assert.deepEqual([...drawer.glyphs(plain).colors[0], ...drawer.build(plain).colors[0]], all(7, 0)[0]);
// Limits: 32,768 glyphs of eight tensors, one more is refused. A hexahedron
// of order 8 has 512 points.
const cell = [[0, 0], [1, 0], [1, 1], [0, 1]];
const bar = Array.from({ length: 65 * 4 }, (_, k) => {
    const reference = [k >> 2, ...cell[k % 4]];
    return { reference, pos: reference.map((x, a) => x * (1 + 0.01 * (a + 1))) };
});
const hexa = Array.from({ length: 64 }, (_, k) => [0, 1, 2, 3, 4, 5, 6, 7].map(i => 4 * k + i));
const largest = { nodes: bar, elements: hexa, order: 8, colormap: "VIRIDIS", properties: new Array(8).fill({ extract: "greenLagrangeStrain" }) };
assert.equal(drawer.glyphs(largest).points.length, 32768);
const mixed = [...largest.properties.slice(1), { extract: "posDt" }];
assert.throws(() => drawer.glyphs({ ...largest, properties: mixed }));
const tetra = [0, 1, 3, 4];
assert.throws(() => drawer.glyphs({ ...largest, elements: [...hexa, tetra] }));
// The mesh at its largest: every node, element, order and property that a model takes.
const wall = Array.from({ length: 4000 }, (_, k) => {
    const reference = [k % 1000, Math.floor(k / 1000) % 2, k >= 2000 ? 1 : 0];
    return { reference, pos: reference.map(v => 1.01 * v) };
});
const hexes = Array.from({ length: 2000 }, (_, k) => [0, 1, 1001, 1000, 2000, 2001, 3001, 3000].map(i => k % 999 + i));
const full = { nodes: wall, elements: hexes, order: 10, colormap: "VIRIDIS",
    properties: new Array(8).fill({ extract: "stressCauchy", of: "vonMises" }) };
const started = performance.now();
assert.equal(drawer.build(full).vertices.length, 16000);
const seconds = (performance.now() - started) / 1000;
for (const above of [{ elements: [...hexes, hexes[0]] }, { nodes: [...wall, wall[0]] }, { order: 11 },
    { properties: new Array(9).fill(full.properties[0]) }])
    assert.throws(() => drawer.build({ ...full, ...above }));
const mib = memory.buffer.byteLength / (1 << 20);
assert.ok(mib < 96, `${mib} MiB`);
console.log(`field_glyphs: ${rows.length} rows, ${compared} values, largest errors ${worst.toExponential(1)}, colors ${worstColor.toExponential(1)}, axes ${worstAxis.toExponential(1)}, ${mib} MiB, largest mesh ${seconds.toFixed(1)} s`);

import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { gridBroadphase } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("collision-grid.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));

// Bin size and origin are one subtraction and one division from the AABB
// corners; bins and pairs must match exactly.
const tol = 1e-12;
const scenes = [];
for (const r of rows) {
    const s = scenes[r[0]] ??= {bodies: [], shapes: []};
    if (r[1] === 0) s.shapes.push({body: r[3] < 0 ? null : r[3], family: r[4], mask: r[5], min: r.slice(6, 9), max: r.slice(9, 12)});
    else if (r[1] === 1) s.bodies.push({active: r[3] !== 0, collide: r[4] !== 0});
    else {
        s.grid = r[2] === 0 ? {bins: r.slice(3, 6)} : r[2] === 1 ? {binSize: r.slice(3, 6)} : {density: r[3]};
        s.expected = r.slice(6);
    }
}
assert.equal(scenes.length, 30);
let worst = 0, pairs = 0;
for (const s of scenes) {
    for (const compiledQuirks of [false, true]) {
        const g = await gridBroadphase(module, s, {compiledQuirks});
        const e = s.expected;
        assert.deepEqual(g.binsPerAxis, e.slice(0, 3));
        [...g.binSize, ...g.origin].forEach((x, i) => worst = Math.max(worst, Math.abs(x - e[3 + i])));
        assert.equal(g.pairs.length, e[9]);
        assert.deepEqual(g.pairs.flat(), e.slice(10));
        pairs += g.pairs.length;
    }
}
assert.equal(pairs, 2 * 784);
assert.ok(worst <= tol, `${worst}`);
console.log(`collision_grid.mjs: largest difference ${worst}`);

// Rejected requests throw; a later request still works.
const s0 = scenes[0];
const bad = [
    {...s0, shapes: [{...s0.shapes[0], body: s0.bodies.length}, ...s0.shapes.slice(1)]},
    {...s0, shapes: [{...s0.shapes[0], max: [-9, 0, 0]}, ...s0.shapes.slice(1)]},
    {...s0, grid: {bins: [0, 1, 1]}},
    {...s0, grid: {density: -1}},
    {...s0, shapes: [{...s0.shapes[0], family: 1.5}, ...s0.shapes.slice(1)]},
    // The bin product 2^22 * 2^22 * 2^20 wraps to zero in 64 bits.
    {...s0, grid: {bins: [2 ** 22, 2 ** 22, 2 ** 20]}},
    {...s0, grid: {bins: [2 ** 32 - 1, 2 ** 32 - 1, 2 ** 32 - 1]}},
    {...s0, grid: {binSize: [1e-300, 1e-300, 1e-300]}},
    {grid: {bins: [2 ** 22, 2 ** 22, 2 ** 20]}, bodies: [{active: true, collide: true}, {active: true, collide: true}],
        shapes: [{body: 0, min: [0, 0, 0], max: [1e-9, 1e-9, 1e-9]}, {body: 1, min: [1, 1, 1], max: [1, 1, 1]}]},
];
for (const b of bad) await assert.rejects(gridBroadphase(module, b), RangeError);
assert.equal((await gridBroadphase(module, s0)).pairs.length, s0.expected[9]);

// Raw export: 2048 shapes on distinct bodies in one bin give the most pair
// tests accepted (2048 * 2047 / 2 <= 2^21), all reported, below 96 MiB; one
// shape more is rejected with the input left in place.
const {exports: wasm} = await WebAssembly.instantiate(module);
function load(count) {
    const values = [0, 1, 1, 1, count];
    for (let i = 0; i < count; i++) values.push(1, 1);
    for (let i = 0; i < count; i++) values.push(i, 1, 0x7fff, i * 1e-4, i * 1e-4, i * 1e-4, 1, 1, 1);
    const offset = wasm.mesh_values(values.length) >>> 0;
    new Float64Array(wasm.memory.buffer, offset, values.length).set(values);
    return values;
}
load(2048);
assert.equal(wasm.collision_grid(false), 10 + 2048 * 2047);
assert.ok(wasm.memory.buffer.byteLength < 96 * 2 ** 20, `${wasm.memory.buffer.byteLength}`);
const values = load(2049);
assert.equal(wasm.collision_grid(false), -1);
assert.deepEqual([...new Float64Array(wasm.memory.buffer, wasm.output_buffer() >>> 0, values.length)], values);
console.log("collision_grid.mjs: ok");

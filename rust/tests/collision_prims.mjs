import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { collidePrimitives } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("collision-prims.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 1089);

// Closed-form code compiled operation by operation.
const tol = 1e-12;
const names = {0: "sphere", 2: "box", 3: "roundedBox", 4: "cylinder", 5: "roundedCylinder", 6: "capsule", 12: "triangle"};
function shape(r) {
    const type = names[r[0]] ?? "other";
    const s = {type, position: r.slice(1, 4), rotation: r.slice(4, 8)};
    const d = r.slice(8, 11);
    if (type === "sphere") s.radius = d[0];
    if (type === "capsule") Object.assign(s, {radius: d[0], halfLength: d[1]});
    if (type === "cylinder" || type === "roundedCylinder") Object.assign(s, {radius: d[0], halfLength: d[2]});
    if (type === "box" || type === "roundedBox") s.half = d;
    if (type.startsWith("rounded")) s.sweep = r[11];
    if (type === "triangle") s.vertices = [r.slice(12, 15), r.slice(15, 18), r.slice(18, 21)];
    return s;
}
const pairs = rows.map(r => ({edgeRadius: r[1], separation: r[2], a: shape(r.slice(3, 24)), b: shape(r.slice(24, 45))}));

function compare(results, start = 0) {
    let worst = 0, mismatches = 0;
    results.forEach((result, i) => {
        const row = rows[start + i];
        const same = result.handled === (row[45] === 1) && result.contacts.length === row[46] &&
            result.contacts.every((c, k) => [...c.normal, ...c.pointA, ...c.pointB, c.depth, c.effectiveRadius]
                .every((x, j) => {
                    const d = Math.abs(x - row[47 + 11 * k + j]);
                    worst = Math.max(worst, d);
                    return d <= tol;
                }));
        if (!same) mismatches++;
    });
    return {worst, mismatches};
}

const compiled = compare(await collidePrimitives(module, pairs, {compiledQuirks: true}));
assert.equal(compiled.mismatches, 0);
console.log(`largest difference ${compiled.worst}`);
const documented = await collidePrimitives(module, pairs);
const changed = documented.flatMap((r, i) => compare([r], i).mismatches ? [i] : []);
assert.ok(changed.length > 0);
// Parallel disjoint capsules, and box pairs whose witness points coincide.
for (const i of changed) {
    const r = rows[i];
    const tangent = r[3] === 2 && r[24] === 2 && Array.from({length: r[46]}, (_, k) =>
        Math.hypot(...[0, 1, 2].map(j => r[50 + 11 * k + j] - r[53 + 11 * k + j]))).some(d => d < 1e-15);
    assert.ok((r[3] === 6 && r[24] === 6) || tangent, `row ${i}`);
}

// Rejections: unknown type, bad sizes, NaN, too many pairs, bad options.
const ball = {type: "sphere", radius: 0.5};
for (const bad of [
    [{a: {type: "torus"}, b: ball}],
    [{a: {...ball, radius: 0}, b: ball}],
    [{a: {...ball, position: [0, NaN, 0]}, b: ball}],
    [{a: {...ball, rotation: [1, 0.2, 0, 0]}, b: ball}],
    [{a: ball, b: ball, separation: -1}],
    [{a: ball, b: ball, edgeRadius: 0}],
    [{a: {type: "triangle", vertices: [[0, 0, 0], [1, 0, 0], [2, 0, 0]]}, b: ball}],
    [{a: {type: "roundedBox", half: [0.1, 1, 1], sweep: 0.2}, b: ball}],
    [{a: {type: "box", half: [0.5, 0.5, 0.5]}, b: {type: "box", position: [0.1, 0, 0.45], half: [0.3, 0, 0]}}],
    Array(4097).fill({a: ball, b: ball}),
]) {
    await assert.rejects(collidePrimitives(module, bad), RangeError);
}
await assert.rejects(collidePrimitives(module, [], {compiledQuirks: 1}), RangeError);
assert.deepEqual(await collidePrimitives(module, []), []);

// Raw export: the largest batch of 4096 face-to-face box pairs (eight contacts
// each) stays below 96 MiB; one record more, or a partial record, is
// rejected with the input left in place.
const {exports: wasm} = await WebAssembly.instantiate(module);
const box = [2, 0, 0, 0, 1, 0, 0, 0, 0.5, 0.5, 0.5, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0];
const top = [2, 0, 0, 0.99, 1, 0, 0, 0, 0.5, 0.5, 0.5, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0];
const record = [0.1, 0, ...box, ...top];
function load(count, extra = 0) {
    const n = count * 44 + extra;
    const offset = wasm.mesh_values(n) >>> 0;
    const view = new Float64Array(wasm.memory.buffer, offset, n);
    for (let i = 0; i < n; i++) view[i] = record[i % 44];
    return n;
}
load(4096);
const size = wasm.collision_prims(false);
assert.equal(size, 4096 * (2 + 8 * 11));
assert.ok(wasm.memory.buffer.byteLength < 96 * 2 ** 20, `${wasm.memory.buffer.byteLength}`);
for (const [count, extra] of [[4097, 0], [1, 1]]) {
    const n = load(count, extra);
    assert.equal(wasm.collision_prims(false), -1);
    const kept = new Float64Array(wasm.memory.buffer, wasm.output_buffer() >>> 0, n);
    assert.deepEqual([...kept.subarray(0, 44)], record);
}
// A rejected pair in the middle leaves the whole batch in place.
const n = load(3);
new Float64Array(wasm.memory.buffer, wasm.output_buffer() >>> 0, n)[44 + 2 + 8] = -1;
assert.equal(wasm.collision_prims(false), -1);
assert.equal(new Float64Array(wasm.memory.buffer, wasm.output_buffer() >>> 0, n)[44 + 2 + 8], -1);
console.log("collision_prims.mjs: ok");

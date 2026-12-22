import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { collideConvex } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("collision-mpr.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 850);

// The iteration is replayed operation by operation.
const tol = 1e-12;
const names = {0: "sphere", 1: "ellipsoid", 2: "box", 3: "roundedBox", 4: "cylinder", 5: "roundedCylinder",
    6: "capsule", 7: "hull", 12: "triangle", 14: "cone", 15: "tetrahedron"};
function shape(r, at) {
    const s = r.slice(at, at + 21);
    const count = r[at + 21];
    const extra = Array.from({length: count}, (_, k) => r.slice(at + 22 + 3 * k, at + 25 + 3 * k));
    const type = names[s[0]];
    const d = s.slice(8, 11);
    const out = {type, position: s.slice(1, 4), rotation: s.slice(4, 8)};
    if (type === "sphere") out.radius = d[0];
    if (type === "ellipsoid") out.semiAxes = d;
    if (type === "capsule") Object.assign(out, {radius: d[0], halfLength: d[1]});
    if (type === "cylinder" || type === "roundedCylinder") Object.assign(out, {radius: d[0], halfLength: d[2]});
    if (type === "cone") Object.assign(out, {radius: d[0], halfHeight: d[2]});
    if (type === "box" || type === "roundedBox") out.half = d;
    if (type.startsWith("rounded")) out.sweep = s[11];
    if (type === "triangle") out.vertices = [s.slice(12, 15), s.slice(15, 18), s.slice(18, 21)];
    if (type === "hull") out.points = extra;
    if (type === "tetrahedron") out.nodes = extra;
    return [out, at + 22 + 3 * count];
}
const cases = rows.map(r => {
    const [a, next] = shape(r, 2);
    const [b, end] = shape(r, next);
    return {pair: {envelope: r[1], a, b}, expected: r.slice(end)};
});

const results = await collideConvex(module, cases.map(c => c.pair), {compiledQuirks: true});
let worst = 0, hits = 0;
results.forEach((c, i) => {
    const e = cases[i].expected;
    assert.equal(c !== null, e[0] === 1, `row ${i}`);
    if (!c) return;
    hits++;
    [...c.normal, ...c.pointA, ...c.pointB, c.depth].forEach((x, j) => {
        const d = Math.abs(x - e[1 + j]);
        worst = Math.max(worst, d);
        assert.ok(d <= tol, `row ${i} field ${j}: ${x} vs ${e[1 + j]}`);
    });
});
assert.equal(hits, 553);
console.log(`largest difference ${worst}`);

// The default capsule axis is local Z: only rows with a capsule change.
const documented = await collideConvex(module, cases.map(c => c.pair));
documented.forEach((c, i) => {
    const same = JSON.stringify(c) === JSON.stringify(results[i]);
    if (!same) assert.ok(cases[i].pair.a.type === "capsule" || cases[i].pair.b.type === "capsule", `row ${i}`);
});
const capsule = {type: "capsule", radius: 0.1, halfLength: 0.5};
const ball = {type: "sphere", radius: 0.2, position: [0, 0, 0.75]};
const [upright] = await collideConvex(module, [{a: capsule, b: ball}]);
assert.ok(Math.abs(upright.depth + 0.05) < 1e-9);
assert.deepEqual(await collideConvex(module, [{a: capsule, b: ball}], {compiledQuirks: true}), [null]);

// Rejections and limits.
for (const bad of [
    [{a: {type: "hull", points: []}, b: ball}],
    [{a: {type: "hull", points: Array(4097).fill([0, 0, 0])}, b: ball}],
    [{a: {type: "tetrahedron", nodes: [[0, 0, 0], [1, 0, 0], [0, 1, 0]]}, b: ball}],
    [{a: {type: "other"}, b: ball}],
    [{a: ball, b: ball, envelope: -1}],
    [{a: {type: "cone", radius: 0, halfHeight: 1}, b: ball}],
    Array(4097).fill({a: ball, b: ball}),
]) {
    await assert.rejects(collideConvex(module, bad), RangeError);
}
// The largest accepted hull pair stays below 96 MiB; a truncated record is
// rejected with the input in place.
const {exports: wasm} = await WebAssembly.instantiate(module);
const hull = [7, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 4096];
const points = Array.from({length: 4096}, (_, k) => [Math.cos(k), Math.sin(k), (k % 7) / 7 - 0.5]).flat();
const record = [0.01, ...hull, ...points, ...hull, ...points];
function load(values) {
    const offset = wasm.mesh_values(values.length) >>> 0;
    new Float64Array(wasm.memory.buffer, offset, values.length).set(values);
}
load(record);
assert.equal(wasm.collision_mpr(false), 11);
assert.ok(wasm.memory.buffer.byteLength < 96 * 2 ** 20);
load(record.slice(0, -1));
assert.equal(wasm.collision_mpr(false), -1);
assert.equal(new Float64Array(wasm.memory.buffer, wasm.output_buffer() >>> 0, 2)[1], 7);
// A point count of 2^32 - 1, whose length 3 * n would wrap in 32 bits, and
// one of 4097 are rejected with the input in place.
for (const count of [2 ** 32 - 1, 4097]) {
    load([0, ...hull.slice(0, 21), count, ...points.slice(0, 30)]);
    assert.equal(wasm.collision_mpr(false), -1);
    assert.equal(new Float64Array(wasm.memory.buffer, wasm.output_buffer() >>> 0, 23)[22], count);
}
const tooMany = new Array((1 << 20) + 1).fill(0);
load(tooMany);
assert.equal(wasm.collision_mpr(false), -1);
console.log("collision_mpr.mjs: ok");

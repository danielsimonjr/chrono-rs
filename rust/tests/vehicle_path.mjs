// Replay vehicle-path.csv (ChVehiclePath.cpp) through the Wasm exports.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { vehiclePath } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("vehicle-path.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
// Same bound as the native replay: knots agree to the last bit, the cubic
// evaluation adds a few ulps of the 100 m coordinates.
const TOL = 1e-11;

const cases = [
    ["straight", { start: [0, 0, 0], end: [10, 0, 0] }],
    ["straight", { start: [1.5, -2, 0.25], end: [-7, 9.5, 3], intermediate: 3 }],
    ["straight", { start: [-30, 4, 0.5], end: [120, 4, 0.5], intermediate: 7 }],
    ["circle", { start: [0, 0, 0.5], radius: 20, run: 30 }],
    ["circle", { start: [-5, 2, 0.1], radius: 12.5, run: 40, left: false, turns: 2 }],
    ["circle", { start: [3, 4, 0], radius: 8, run: 10, turns: 0 }],
    ["circle", { start: [3, 4, 0], radius: -6, run: 15 }],
    ["circle", { start: [0, 0, 0], radius: 0, run: 5, left: false }],
    ["laneChange", { start: [-50, 0, 0.5], ramp: 20, width: 3.5, length: 15, run: 50 }],
    ["laneChange", { start: [10, -1, 0.2], ramp: 12.5, width: 4.25, length: 30, run: 25, left: false }],
];
const paths = [];
for (const [kind, options] of cases) paths.push(await vehiclePath(module, kind, options));
const knots = paths.map(p => p.knots());

let worst = 0, count = 0;
const compare = (actual, expected, what) => {
    assert.equal(actual.length, expected.length, what);
    actual.forEach((a, j) => {
        const err = Math.abs(a - expected[j]);
        assert.ok(err <= TOL, `${what}, field ${j}: ${a} vs ${expected[j]}`);
        worst = Math.max(worst, err);
    });
};
for (const row of rows) {
    const [c, kind, i] = row;
    const what = `case ${c}, kind ${kind}, index ${i}`;
    if (kind === 0) {
        compare(knots[c][i].flat(), row.slice(3), what);
    } else {
        const s = paths[c].sampleSegment(i, row[3]);
        compare([...s.position, ...s.derivative, ...s.secondDerivative], row.slice(4), what);
    }
    ++count;
}
const total = knots.reduce((n, k) => n + k.length, 0);
assert.equal(count, total + 5 * (total - paths.length));

// Invalid input is rejected.
const origin = [2, -1, 0];
await assert.rejects(vehiclePath(module, "straight", { start: origin, end: origin }), RangeError);
await assert.rejects(vehiclePath(module, "straight", { start: origin, end: [1, 2, 3], intermediate: -1 }), RangeError);
await assert.rejects(vehiclePath(module, "circle", { start: origin, radius: NaN, run: 1 }), RangeError);
await assert.rejects(vehiclePath(module, "circle", { start: origin, radius: 1, run: 1, turns: 1.5 }), RangeError);
await assert.rejects(vehiclePath(module, "laneChange", { start: origin, ramp: 1, width: Infinity }), RangeError);
await assert.rejects(vehiclePath(module, "laneChange", { start: origin, turns: 1 }), RangeError);
await assert.rejects(vehiclePath(module, "spiral", { start: origin }), RangeError);
// More than 2^16 knots is rejected before allocating.
await assert.rejects(vehiclePath(module, "straight", { start: origin, end: [1, 0, 0], intermediate: 0x7fffffff }), RangeError);
await assert.rejects(vehiclePath(module, "circle", { start: origin, radius: 1, run: 1, turns: 0x7fffffff }), RangeError);
await assert.rejects(vehiclePath(module, "straight", { start: origin, end: [1, 0, 0], intermediate: 2 ** 16 - 1 }), RangeError);
// Two paths of the largest knot count exist together while the export
// replaces the slot: one call must stay under 96 MiB.
{
    const raw = (await WebAssembly.instantiate(module, {})).exports;
    for (let i = 0; i < 2; ++i)
        assert.equal(raw.vehicle_path(0, 0, 0, 0, 1, 0, 0, 0, true, 2 ** 16 - 2), 2 ** 16);
    assert.equal(raw.vehicle_path(0, 0, 0, 0, 1, 0, 0, 0, true, 2 ** 16 - 1), 0);
    assert.ok(raw.memory.buffer.byteLength <= 96 * 2 ** 20, `${raw.memory.buffer.byteLength} bytes`);
}
console.log(`vehicle-path: ${count} rows, largest error ${worst}`);

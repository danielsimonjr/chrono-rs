import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { triangleSweep } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(process.argv[2] ??
    "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("./triangle-sweep.csv", import.meta.url), "utf8");
const sweep = (...args) => triangleSweep(source, ...args);
let hits = 0, misses = 0, maxError = 0;
for (const row of csv.trim().split("\n")) {
    const values = row.split(",").map(Number);
    assert.equal(values.length, 27);
    const vectors = Array.from({length: 8}, (_, i) => values.slice(3*i, 3*i + 3));
    const t = await sweep(vectors.slice(0, 3), vectors.slice(3, 6), vectors.slice(6), values.slice(24, 26));
    if (values[26] === -1) {
        assert.equal(t, null);
        ++misses;
    } else {
        assert.ok(t !== null && t >= 0 && t <= 1);
        maxError = Math.max(maxError, Math.abs(t - values[26]));
        ++hits;
    }
}
assert.deepEqual([hits, misses], [88, 40]);
assert.ok(maxError < 1e-11);

const origin = [0, 0, 0];
const base = [[-1, -1, 0], [1, -1, 0], [0, 1, 0]];
const tip = [[0, 0, 1], [0.125, 0, 1], [0, 0.125, 1]];
const crossing = [origin, [0, 0, -2]];
assert.equal(await sweep([origin, [5, 0, 0], [0, 5, 0]],
    [[1, 1, 1], [2, 1, 2], [1, 2, 2]], [origin, [0, 0, -0.75]], [0.25, 0]), 1);
assert.equal(await sweep(base, tip, crossing, [1/32, 1/32]), 15/32);
assert.equal(await sweep(base, tip, [origin, origin], [1/16, 0]), null);
assert.equal(await sweep(base, base, crossing, [1/16, 0]), 0);
for (const [a, b, travel, radii] of [
    [[], tip, crossing, [1, 1]],
    [base, [origin, origin, origin], crossing, [1, 1]],
    [base, tip, crossing, [-1, 2]],
    [base, tip, crossing, [0, 0]],
    [base, tip, [origin, [0, Infinity, 0]], [1, 1]],
    [base, tip, crossing, [1, NaN]],
]) await assert.rejects(sweep(a, b, travel, radii), RangeError);

// Exact oblique touches and one representable radius on either side.
for (const [x, y, travel, radius, time] of [
    [2, 13.25, [6, -2.5, 0], 13, 0.5],
    [5, 7, [-2, -3, 0], 5, 1],
]) {
    const a = [origin, [-1, 0, 0], [0, -1, 0]];
    const b = [[x, y, 0], [x + 1, y, 0], [x, y + 1, 0]];
    const query = r => sweep(a, b, [origin, travel], [r, 0]);
    const ulp = Number.EPSILON * 2 ** Math.floor(Math.log2(radius));
    assert.equal(await query(radius - ulp), null);
    assert.equal(await query(radius), time);
    const earlier = await query(radius + ulp);
    assert.ok(earlier !== null && earlier < time);
}
console.log({ hits, misses, maxError });

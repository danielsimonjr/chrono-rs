import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { rotatingTriangleSweep } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(process.argv[2] ??
    "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const query = (...args) => rotatingTriangleSweep(source, ...args);
const csv = await readFile(new URL("rotating-sweep.csv", import.meta.url), "utf8");
let hits = 0, misses = 0, peak = 0;
for (const row of csv.trim().split("\n")) {
    const values = row.split(",").map(Number);
    assert.equal(values.length, 47);
    const p = i => values.slice(i, i + 3);
    const shapes = [0, 1].map(i => ({
        vertices: [p(i*9), p(i*9+3), p(i*9+6)],
        position: p(18+7*i),
        rotation: values.slice(21+7*i, 25+7*i),
    }));
    for (const [a, b] of [[0, 1], [1, 0]]) {
        const hit = await query(shapes[a], shapes[b], [p(32+3*a), p(32+3*b)], [p(38+3*a), p(38+3*b)],
            [values[44+a], values[44+b]], 1e-10);
        const expected = values[46];
        if (expected === -1) {
            assert.equal(hit, null);
            ++misses;
        } else {
            const { lower, upper } = hit;
            assert.ok(lower >= 0 && lower <= upper && upper <= 1 && upper - lower <= 1e-10);
            assert.ok(lower <= expected + 1e-13 && upper >= expected - 1e-13);
            peak = Math.max(peak, Math.abs(upper - expected));
            ++hits;
        }
    }
}
assert.deepEqual([hits, misses], [162, 30]);

const zero = [0, 0, 0], still = [zero, zero];
const wall = { vertices: [[0, -4, -4], [0, 4, -4], [0, 0, 4]] };
const tip = { vertices: [[1, 0, 0], [.5, 0, .25], [.5, 0, -.25]] };
const radii = [0, .125], overlap = 1/65536, angle = Math.PI*32;
const spin = (depth, radians, tolerance) => query(wall, { ...tip, position: [1.125-depth, 0, 0] },
    still, [zero, [0, 0, radians]], radii, tolerance);
const hit = await spin(overlap, angle);
const expected = Math.acos(overlap-1)/angle;
assert.ok(hit.lower <= expected && hit.upper >= expected && hit.upper - hit.lower <= 1e-9);
assert.equal(await spin(-overlap, angle), null);
assert.equal(await spin(overlap, 0), null);
assert.deepEqual(await query(tip, tip, still, [[1, 0, 0], [0, 1, 0]], radii), { lower: 0, upper: 0 });
assert.deepEqual(await query(wall, tip, [zero, [-1, 0, 0]], still, radii), { lower: .375, upper: .375 });
await assert.rejects(spin(overlap, angle, 1e-20), { code: "SWEEP_NON_CONVERGENCE" });
for (const [radians, tol] of [[NaN, 1e-9], [1e6, 1e-9], [1, 0], [1, 1.1], [1, NaN]]) {
    await assert.rejects(spin(0, radians, tol), RangeError);
}
await assert.rejects(query({ vertices: [zero, zero, zero] }, tip, still, still, radii), RangeError);
await assert.rejects(query(wall, tip, still, still, [0, 0]), RangeError);
const plate = { vertices: [zero, [1, 0, 0], [0, 1, 0]] };
assert.equal(await query(plate, { ...plate, position: [0, 0, .125+1e-9] }, still,
    [[0, 0, 512*Math.PI], [0, 0, -512*Math.PI]], radii), null);
const shift = 2**-47;
const delayed = await query(wall, { ...tip, position: [shift, 0, 0] }, [zero, [-1, 0, 0]],
    [zero, [1, 0, 0]], radii, 1e-10);
assert.ok(delayed.lower <= .375+shift && .375+shift <= delayed.upper && delayed.upper - delayed.lower <= 1e-10);
console.log({ hits, misses, peak });

import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createBSplineBasis, uniformKnots } from "../web/chrono.mjs";

// Replays core-basis-tools.csv: knot generators exactly, rational bases to
// 1e-12 relative to max(1, |value|).
const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("core-basis-tools.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
const counts = [5, 7, 2, 4];
for (const r of rows.filter(r => r[0] < 2)) {
    const knots = await uniformKnots(module, { count: counts[r[1]], degree: r[2], clamped: r[0] === 0, start: r[3], end: r[4] });
    assert.deepEqual(knots, r.slice(5));
}
const curves = [
    [await createBSplineBasis(module, { degree: 2, count: 4, knots: [0, 0, 0, 0.5, 2, 2, 2] }), [1, 0.5, 2, 1], 3],
    [await createBSplineBasis(module, { degree: 3, count: 6, knots: [-2, -2, -2, -2, 1, 1, 4, 4, 4, 4] }),
        [1, 2, 0.5, 1, 3, 1], 4],
];
let samples = 0;
for (const r of rows.filter(r => r[0] === 2)) {
    const [basis, weights, width] = curves[r[1]];
    let offset = 4;
    for (let d = 0; d < 3; d++) {
        const { first, rows: table } = basis.rational(r[2], weights, d);
        assert.equal(first, r[3]);
        for (const row of table) {
            row.forEach((x, j) => assert.ok(Math.abs(x - r[offset + j]) <= 1e-12 * Math.max(1, Math.abs(r[offset + j]))));
            offset += width;
        }
    }
    assert.equal(offset, r.length);
    samples++;
}
assert.equal(samples, 14);
const [basis] = curves[0];
assert.throws(() => basis.rational(0.5, [1, 1, 1], 0), RangeError);
assert.throws(() => basis.rational(0.5, [1, 0, 1, 1], 0), RangeError);
assert.throws(() => basis.rational(0.5, [1, 1, 1, 1], 3), RangeError);
await assert.rejects(uniformKnots(module, { count: 2, degree: 2 }), RangeError);
await assert.rejects(uniformKnots(module, { count: 3, degree: 1, start: 1, end: 0 }), RangeError);
console.log("core-basis-tools Wasm replay passed");

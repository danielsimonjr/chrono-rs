// ChLine's bidirectional parameter samples and approximate projection.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createLineBSpline, createLinePath, createNurbs } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("curve-distance.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
const straight = y => createLinePath(module, {
    pieces: [{ type: "segment", start: [0, y, 0], end: [1, y, 0] }],
});
const pieces = [
    { type: "segment", start: [0, 0, 0], end: [0.375, 0.125, 0.25], duration: 0.25 },
    { type: "segment", start: [0.375, 0.125, 0.25], end: [1, 0, 0], duration: 0.75 },
];
const base = await straight(0), shifted = await straight(1);
const bent = await createLinePath(module, { pieces });
const spline = await createLineBSpline(module, {
    degree: 2,
    points: [[-0.125, 0, 0.25], [0.625, -0.25, 0.375], [1, 0.125, 0], [1.25, 0.375, 0.5]],
});
const arc = await createNurbs(module, {
    degree: 2, points: [[1, 0, 0], [1, 1, 0], [0, 1, 0]], weights: [1, Math.SQRT1_2, 1],
});
const closed = await createLinePath(module, { pieces, closed: true });
closed.setDuration(2);
const curves = [base, shifted, bent, spline, arc, bent, closed];
assert.equal(rows.length, 48);
for (const [index, row] of rows.entries()) {
    assert.equal(row.length, 5);
    const [i, j, n, mean, maximum] = row;
    assert.equal(n, [1, 6, 8, 10, 19, 32][index % 6]);
    // Reuse a live path across the change of duration in the C++ generator.
    if (index === 36) bent.setDuration(2);
    for (const [a, b] of [[i, j], [j, i]]) {
        const actual = curves[a].curveDistance(curves[b], n);
        assert.ok(Math.abs(actual.mean - mean) < 1e-12, `mean at row ${index}`);
        assert.ok(Math.abs(actual.maximum - maximum) < 1e-12, `maximum at row ${index}`);
        if (n === 32) assert.deepEqual(curves[a].curveDistance(curves[b]), actual);
    }
}
assert.deepEqual(base.curveDistance(shifted, 8), { mean: 1, maximum: 1 });
for (const bad of [0, -1, 2.25, NaN, Infinity, 100_000, 2 ** 32 + 8, "8"]) {
    assert.throws(() => base.curveDistance(shifted, bad), RangeError);
}
for (const other of [null, {}, { evaluate: arc.evaluate }]) {
    assert.throws(() => arc.curveDistance(other), RangeError);
}
assert.deepEqual(base.evaluate(0.5), [0.5, 0, 0]);

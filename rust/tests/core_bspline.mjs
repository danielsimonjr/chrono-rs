// Replay scalar ChFunctionBSpline samples from src/tests/rust/core-bspline.sh.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createBSplineFunction } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"
));
const csv = await readFile(new URL("core-bspline.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
const cases = [
    { degree: 1, controlPoints: new Float64Array([0, 1, -1, 2, -2]) },
    { degree: 3, controlPoints: [0.75, -1, 0.125, 1.5, -0.5, 2, -1.5] },
    {
        degree: 3, controlPoints: [-1, 1.5, 2, -3, 0, 2, 0.25],
        knots: [-2, -2, -2, -2, -0.5, 0.25, 0.25, 2, 2, 2, 2],
    },
    {
        degree: 4, controlPoints: [-1, 0, 3, 1, -2, 0.5],
        knots: [-6, -3, -2, -1, 0, 1, 2, 3, 4, 6, 8],
    },
    {
        degree: 3, constraints: [[0.5, 0, 0.25], [0.5, 1, 2], [0.5, 2, -3], [0.5, 3, 6]],
    },
    {
        degree: 3, constraints: [
            [1, 1, 3], [0.625, 0, 0.625 ** 3], [0, 0, 0],
            [0.25, 0, 0.25 ** 3], [1, 0, 1], [0, 1, 0],
        ],
        knots: [0, 0, 0, 0, 0.25, 0.625, 1, 1, 1, 1],
    },
    {
        degree: 2, controlPoints: [1, 0, 2, 3, -1, 1],
        knots: [0, 0, 0, 0.5, 0.5, 0.5, 1, 1, 1],
    },
];
const curves = await Promise.all(cases.map(options => createBSplineFunction(module, options)));
function close(actual, expected) {
    assert.ok(Math.abs(actual - expected) < 2e-11 * Math.max(1, Math.abs(expected)), `${actual} vs ${expected}`);
}
assert.equal(rows.length, 21 * cases.length);
for (const [id, curve] of curves.entries()) {
    const n = (cases[id].controlPoints ?? cases[id].constraints).length;
    const [start, end] = curve.domain;
    assert.equal(curve.degree, cases[id].degree);
    assert.equal(curve.controlPoints.length, n);
    assert.equal(curve.abscissae.length, n);
    assert.equal(curve.knots.length, n + curve.degree + 1);
    for (let i = 0; i < 21; ++i) {
        const row = rows[id * 21 + i];
        assert.equal(row.length, 8);
        assert.equal(row[0], id);
        assert.equal(row[1], start + (end - start) * (i - 2) / 16);
        for (let order = 0; order <= 3; ++order) close(curve.evaluate(row[1], order), row[order + 2]);
        close(curve.controlPoints[i % n], row[6]);
        close(curve.abscissae[i % n], row[7]);
    }
}

// GetBasisTool: the weights of the basis on the control ordinates are the reference value.
for (const [id, curve] of curves.entries()) {
    const basis = await curve.basisTool();
    for (let i = 2; i < 18; ++i) {
        const row = rows[id * 21 + i];
        const { first, rows: weights } = basis.evaluate(row[1], 1);
        for (const order of [0, 1])
            close(weights[order].reduce((sum, w, k) => sum + w * curve.controlPoints[first + k], 0), row[order + 2]);
    }
}

const linear = curves[0], jump = curves[6];
assert.deepEqual([...linear.knots], [0, 0, 0.25, 0.5, 0.75, 1, 1]);
linear.controlPoints.fill(0);
linear.knots.fill(0);
assert.equal(linear.evaluate(-0.5), -2);
assert.equal(linear.evaluate(0.25, 1), -8);
assert.equal(jump.evaluate(0.5), 3);
assert.equal(jump.evaluate(0.5, 1), -16);
assert.equal(jump.evaluate(0.5, 1024), 0);
for (const invalid of [
    null, {}, { ...cases[0], unknown: true }, { ...cases[0], degree: 0 },
    { ...cases[0], constraints: [[0, 0, 0], [1, 0, 1]] },
    { degree: 1, controlPoints: [1] }, { degree: 1, controlPoints: [0, NaN] },
    { degree: 1, controlPoints: [0, 1], knots: [0, 1, 0, 1] },
    { degree: 1, controlPoints: [0, 1], knots: [] },
    { degree: 1, constraints: [[0, 0, 1], [0, 0, 2]] },
    { degree: 1, constraints: [[0, 0, 1], [2, 0, 2]] },
    { degree: 1, constraints: [[0, 0, 1], [1, 0.5, 2]] },
    { degree: 1, constraints: [[0, 0, 1], [1, 2]] },
]) await assert.rejects(createBSplineFunction(module, invalid), RangeError);
for (const args of [[NaN], [Infinity], [0, -1], [0, 1.5], [0, 1025]]) {
    assert.throws(() => linear.evaluate(...args), RangeError);
}

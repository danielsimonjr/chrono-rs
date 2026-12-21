// Compare both recorded histories and verify compatibility with the existing entry points.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { solvePJacobi, solveChronoPsor, solveLumpedPsor } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const inverse = [1, 1, 1, 1, 1, 1, 0.5, 0.5, 0.5, 0.5, 0.5, 0.5];
const free = [-2, 1, -0.5, -3, 2, -1, 0.5, -1, 0.25, 1, -1, 0.5];

function problem(scene) {
    const rows = [], friction = [];
    if (scene % 2) {
        rows.push({ jacobian: [[0, 1], [7, 1]], bias: 0.25, compliance: 0.125, lambda: -0.25 });
        rows.push({ jacobian: [[1, 1], [8, 1]], unilateral: true, bias: -1.5, compliance: 0.25, lambda: 0.375 });
        rows.push({ jacobian: [[2, 1], [9, 1]], lower: -0.5, upper: 0.25, bias: 0.375,
            compliance: 0.0625, lambda: -0.125 });
    }
    if (scene >= 2) {
        const rolling = scene >= 4;
        friction.push(rolling ? [0.5, 0.25, 0.125] : 0.5);
        const seeds = [0.5, -0.125, 0.0625, 0.125, -0.25, 0.125].slice(0, rolling ? 6 : 3);
        for (const [k, lambda] of seeds.entries()) {
            rows.push({ jacobian: [[k, 1], [k + 6, -1]], compliance: 0.0625 * (k + 1), lambda,
                ...(k === 0 ? { lower: -0.125 } : {}) });
        }
    }
    return { rows, friction };
}

const cases = (await readFile(new URL("solver-sweep.csv", import.meta.url), "utf8")).trim().split("\n");
assert.equal(cases.length, 96);
for (const [i, line] of cases.entries()) {
    const [sequential, scene, warm, omega, sharpness, maxIterations, tolerance, iterations, ...expected] =
        line.split(",").map(Number);
    assert.deepEqual([sequential, scene], [i % 2, Math.floor(i / 16)]);
    const { rows, friction } = problem(scene);
    const solve = sequential ? solveChronoPsor : solvePJacobi;
    const options = { omega, sharpness, warmStart: !!warm, maxIterations, tolerance, friction };
    const recorded = await solve(source, inverse, free, rows, { ...options, recordViolation: true });
    const { violationHistory, deltaLambdaHistory, ...s } = recorded;
    assert.deepEqual(s, await solve(source, inverse, free, rows, options));
    assert.equal(s.iterations, iterations);
    assert.equal(s.converged, expected[0] < tolerance);
    assert.equal(violationHistory[iterations - 1], s.maxViolation);
    assert.equal(deltaLambdaHistory[iterations - 1], s.maxDelta);
    for (const h of [violationHistory, deltaLambdaHistory]) {
        assert.equal(h.length, maxIterations);
        assert.ok(h.subarray(iterations).every(x => x === 0));
    }
    const actual = [s.maxViolation, ...s.velocity, ...s.lambda, ...violationHistory, ...deltaLambdaHistory];
    assert.equal(actual.length, expected.length);
    actual.forEach((x, k) => assert.ok(Math.abs(x - expected[k]) < 1e-12,
        ["case", i, "field", k, x, expected[k]].join(" ")));
}

const { rows, friction } = problem(5);
const before = structuredClone(rows);
for (const solve of [solvePJacobi, solveChronoPsor]) {
    for (const bad of [{ recordViolation: 1 }, { recordViolation: null },
        { recordViolation: true, maxIterations: 100001 }])
        await assert.rejects(solve(source, inverse, free, rows, { friction, ...bad }), RangeError);
    await assert.rejects(solve(source, inverse, free.map(() => Number.MAX_VALUE), rows,
        { friction, recordViolation: true }), /overflow/);
}
await assert.rejects(solveLumpedPsor(source, inverse, free, rows, { friction, recordViolation: true }), RangeError);
assert.deepEqual(rows, before);

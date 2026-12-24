// Replay ChSolverBB with exact Armijo controls and padded correction histories.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { solveBb, solveBbContacts } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));

function problem(scene) {
    const inverse = [1, 1, 1, 0.5, 0.5, 0.5], free = [-2, 1, -0.5, 0.5, -1, 0.25];
    const rows = [], friction = [];
    if (scene >= 4) {
        inverse[0] = 1048576;
        free[0] = 1e18;
    }
    if (scene === 5) {
        inverse[1] = 134217728;
        free[1] = 1e18;
    }
    if (scene !== 0 && scene !== 2) {
        rows.push({ jacobian: [[0, 1], [4, 1]], bias: 0.25, compliance: 0.125, lambda: -0.25 });
        const jacobian = [[0, 0.25], [1, 1], [5, -1]];
        if (scene === 5) jacobian.shift();
        rows.push({ jacobian, unilateral: scene < 4, bias: -1, lambda: -0.75 });
        if (scene !== 5) rows.push({
            jacobian: [[1, 1], [2, -1], [3, -1]], bias: 0.375, lower: -0.5, upper: 0.25, lambda: 0.875,
        });
    }
    if (scene === 2 || scene === 3) {
        for (const [k, lambda] of [0.5, -0.5, 0.375].entries()) rows.push({
            jacobian: [[k, 1], [k + 3, -1]], unilateral: k === 0, compliance: 0.0625 * k, lambda,
        });
        friction.push(0.5);
    }
    return { inverse, free, rows, friction };
}

const csv = await readFile(new URL("solver-bb.csv", import.meta.url), "utf8");
const cases = csv.trim().split("\n");
assert.equal(cases.length, 69);
for (const [i, line] of cases.entries()) {
    const [scene, warm, scaled, maxIterations, tolerance, armijoWindow, armijoBacktrace, iterations, ...expected] =
        line.split(",").map(Number);
    const { inverse, free, rows, friction } = problem(scene);
    const options = { warmStart: !!warm, precondition: !!scaled, maxIterations, tolerance, armijoWindow,
        armijoBacktrace, recordViolation: true, friction };
    const s = await solveBb(source, inverse, free, rows, options);
    assert.equal(s.iterations, iterations);
    assert.equal(s.converged, expected[1] < tolerance);
    assert.equal(s.violationHistory.length, maxIterations);
    assert.equal(s.deltaLambdaHistory.length, maxIterations);
    const actual = [s.residual, s.relativeResidual, ...s.velocity, ...s.lambda,
        ...s.violationHistory, ...s.deltaLambdaHistory];
    assert.equal(actual.length, expected.length);
    actual.forEach((x, k) => assert.ok(Math.abs(x - expected[k]) <= 1e-12 * Math.max(1, Math.abs(expected[k])),
        ["case", i, "field", k, x, expected[k]].join(" ")));
    if (scene === 2) assert.deepEqual(await solveBbContacts(source, inverse, free, rows, options), s);
}

const { inverse, free, rows, friction } = problem(3);
const before = structuredClone(rows);
const solve = options => solveBb(source, inverse, free, rows, { friction, ...options });
const basic = await solve({});
assert.equal(basic.iterations, 50);
assert.equal(basic.converged, false);
assert.equal(basic.violationHistory, undefined);
assert.deepEqual(basic, await solve({ armijoWindow: 10, armijoBacktrace: 3, recordViolation: false }));
await assert.rejects(solveBbContacts(source, inverse, free, rows, { friction }), RangeError);
for (const bad of [
    { armijoWindow: -1 }, { armijoWindow: 2147483648 }, { armijoWindow: 0.5 },
    { armijoBacktrace: -1 }, { armijoBacktrace: 257 }, { armijoBacktrace: NaN },
    { recordViolation: 1 }, { recordViolation: null }, { extra: true },
    { friction: [[0.5, 0.2, 0]] }, { maxIterations: 100000, armijoWindow: 10000 },
]) await assert.rejects(solve(bad), RangeError);
await assert.rejects(solveBb(source, inverse, free.map(() => 1e200), rows, { friction }), /overflow/);
await assert.rejects(solveBb(source, inverse.map(() => 0), free, rows, { friction }), /Singular/);
assert.deepEqual(rows, before);

// The raw ABI validates flags and limits independently of the wrapper.
const { exports: wasm } = await WebAssembly.instantiate(source);
const offset = wasm.input_buffer(16);
new DataView(wasm.memory.buffer, offset, 16).setFloat64(0, 1, true);
const raw = (window, retries, record) => wasm.solve_bb_configured(1, 0, 0, 2, 0, 0, 0, 1, window, retries, record);
assert.equal(raw(10, 3, 1), 9);
assert.equal(raw(-1, 3, 0), -1);
assert.equal(raw(10, 257, 0), -1);
assert.equal(raw(10, 3, 2), -1);

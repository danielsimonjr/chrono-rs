// Compare both Chrono violation histories and post-solve descriptor errors.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { evaluateDescriptor, solveAdmmContacts, solveAdmmBlocks } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("solver-history.csv", import.meta.url), "utf8");
const cases = csv.trim().split("\n");
assert.equal(cases.length, 22);
let previous;
for (const [i, line] of cases.entries()) {
    const data = line.split(",").map(Number);
    let at = 0;
    const take = count => data.slice(at, at += count);
    const check = (actual, expected) => {
        assert.equal(actual.length, expected.length);
        actual.forEach((x, k) => assert.ok(Math.abs(x - expected[k]) < 1e-11,
            `case ${i}, field ${k}: ${x} vs ${expected[k]}`));
    };
    const [mode, tick, mask, n, m, mu, rhoBilaterals, maxIterations] = take(8);
    assert.deepEqual([mode, tick, n, m], [Math.floor(i / 11), i % 11, 12, [3,6,6,9][mask]]);
    const inverse = take(n), free = take(n);
    const rows = Array.from({ length: m }, (_, j) => {
        const [, bias, compliance] = take(3);
        const jacobian = take(n).map((x, k) => [k, x]);
        return { jacobian, bias, compliance, unilateral: j >= 3 && j % 3 === 0 };
    });
    take(m).forEach((lambda, j) => { rows[j].lambda = lambda; });
    const [primal, dual] = take(2), velocity = take(n), lambda = take(m);
    const [rho, sigma, primalTolerance, dualTolerance, iterations, error] = take(6);
    const options = { rho, sigma, primalTolerance, dualTolerance, maxIterations, precondition: true,
        friction: Array(m / 3 - 1).fill(mu), rhoBilaterals, acceleration: mode ? "nesterov" : "basic",
        warmVelocity: tick ? previous : undefined, recordViolation: true };
    const result = tick % 2 === 0
        ? await solveAdmmContacts(source, inverse, free, rows, options)
        : await solveAdmmBlocks(source, inverse.map(x => [x]), free, rows, options);
    assert.equal(result.iterations, iterations);
    assert.equal(result.converged, primal < primalTolerance && dual < dualTolerance);
    assert.equal(error, dual);
    check([result.primal, result.dual], [primal, dual]);
    check(result.velocity, velocity);
    check(result.lambda, lambda);
    for (const history of [result.violationHistory, result.deltaLambdaHistory]) {
        assert.ok(history instanceof Float64Array);
        check(history, take(maxIterations));
        assert.ok(history.subarray(iterations).every(value => value === 0));
    }
    rows.forEach((row, j) => { row.lambda = result.lambda[j]; });
    for (const unilateral of [false, true]) {
        if (unilateral) Object.assign(rows[0], { unilateral, bias: tick % 2 ? .75 : -.75, lambda: .375 });
        const stats = await evaluateDescriptor(source, result.velocity, rows, options.friction.length);
        check([stats.maxViolation, stats.maxFeasibility], take(2));
        check(stats.residuals, take(m));
    }
    assert.equal(at, data.length);
    previous = velocity;
}

const empty = await solveAdmmContacts(source, [1], [0], [], { maxIterations: 7, recordViolation: true });
assert.equal(empty.iterations, 0);
assert.deepEqual([...empty.violationHistory], Array(7).fill(0));
assert.deepEqual([...empty.deltaLambdaHistory], Array(7).fill(0));
const lock = { jacobian: [[0, 1]] };
const plain = await solveAdmmContacts(source, [1], [0], [lock]);
assert.equal(plain.violationHistory, undefined);
const exact = await solveAdmmContacts(source, [1], [0], [lock],
    { stepAdjustment: { policy: "none" }, recordViolation: true });
assert.equal(exact.iterations, 1);
assert.ok(exact.violationHistory.every(x => x === 0));
await assert.rejects(solveAdmmContacts(source, [1], [0], [lock], { recordViolation: 1 }), RangeError);
const rows = [
    { jacobian: [], unilateral: true, bias: 4, lambda: 2, compliance: .5 },
    { jacobian: [], unilateral: true, bias: 3, lambda: 8 },
    { jacobian: [], bias: 50 },
    { jacobian: [], bias: -90 },
];
const stats = await evaluateDescriptor(source, [0], rows, 1);
assert.equal(stats.maxViolation, 3);
assert.equal(stats.maxFeasibility, 10);
assert.deepEqual([...stats.residuals], [5, 3, 50, -90]);
await assert.rejects(evaluateDescriptor(source, [0], rows, 2), RangeError);
await assert.rejects(evaluateDescriptor(source, [0], [{ ...lock, lower: -1 }]), RangeError);
rows[0].lambda = Number.MAX_VALUE;
await assert.rejects(evaluateDescriptor(source, [0], rows, 1), /overflow/);

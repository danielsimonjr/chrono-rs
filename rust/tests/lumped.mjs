// ChSolverLumped and ChSolverLumpedPSOR use applied RHS and diagonal masses.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { solveLumped, solveLumpedPsor } from "../web/chrono.mjs";
import { near, replayResistance } from "./common/projected.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const solve = (...args) => solveLumpedPsor(module, ...args);

async function fixture(file, count, width) {
    const csv = await readFile(new URL(file, import.meta.url), "utf8");
    const lines = csv.trim().split("\n");
    assert.equal(lines.length, count);
    return lines.map(line => {
        const row = line.split(",").map(Number);
        assert.equal(row.length, width);
        assert.ok(row.every(Number.isFinite));
        return row;
    });
}

for (const row of await fixture("lumped.csv", 4, 18)) {
    const mass = new Float64Array(row.slice(0, 6));
    const rhs = new Float64Array(row.slice(6, 12));
    const result = await solveLumped(module, mass, rhs);
    assert.ok(result instanceof Float64Array);
    assert.deepEqual([...result], row.slice(12));
    assert.deepEqual([...mass, ...rhs], row.slice(0, 12));
    const free = await solve(mass, rhs, []);
    assert.equal(free.lambda.length, 0);
    result.forEach((x, i) => near(free.velocity[i], x));
}

const histories = (await readFile(new URL("lumped-history.csv", import.meta.url), "utf8")).trim().split("\n");
assert.equal(histories.length, 58);
const pair = (i, j) => [[i, 1], [j, -1]];
for (const contact of [false, true]) {
    const mass = contact ? [1.5, 3, 5, 2.5, 6, 7] : [1.5, 3, 5];
    const rhs = contact ? [-3, 2, -2.5, 1.25, -5, 1.75] : [-3, 2, 5];
    const cases = contact ? await fixture("lumped-psor.csv", 40, 21) : await fixture("lumped-scalar.csv", 18, 14);
    for (const [index, data] of cases.entries()) {
        const [maxIterations, omega, sharpness, warm, tolerance, mu, cohesion, bias] = data;
        const options = { maxIterations, omega, sharpness, warmStart: Boolean(warm), tolerance };
        if (contact) options.friction = [mu];
        const normal = cohesion === 0 ? { unilateral: true } : { lower: -cohesion };
        const rows = contact ? [
            { jacobian: [[0, 1], [4, 1]], bias: 0.25, compliance: 0.125, lambda: -0.25 },
            { jacobian: pair(0, 3), ...normal, bias, compliance: 0.125, lambda: 0.5 },
            { jacobian: pair(1, 4), compliance: 0.25, lambda: -0.125 },
            { jacobian: pair(2, 5), compliance: 0.0625, lambda: 0.0625 },
        ] : [
            { jacobian: pair(0, 1), bias: 0.25, compliance: 0.125, lambda: -0.25 },
            { jacobian: pair(0, 2), bias: 2.5, compliance: 0.25, lambda: 0.125, unilateral: true },
            { jacobian: pair(1, 2), bias: -0.75, compliance: 0.125, lambda: 0.5, unilateral: true },
        ];
        const saved = structuredClone([mass, rhs, rows, options]);
        const result = await solve(mass, rhs, rows, options);
        assert.deepEqual([mass, rhs, rows, options], saved);
        const [iterations, ...expected] = data.slice(contact ? 8 : 5);
        assert.equal(result.iterations, iterations);
        assert.equal(result.converged, expected[0] < tolerance);
        assert.ok(result.velocity instanceof Float64Array && result.lambda instanceof Float64Array);
        assert.equal(result.velocity.length, mass.length);
        assert.equal(result.lambda.length, rows.length);
        const actual = [result.maxViolation, result.maxDelta, ...result.velocity, ...result.lambda];
        actual.forEach((x, i) => near(x, expected[i]));

        const { violationHistory, deltaLambdaHistory, ...recorded } =
            await solve(mass, rhs, rows, { ...options, recordViolation: true });
        assert.deepEqual(recorded, result);
        assert.equal(violationHistory.length, maxIterations);
        assert.equal(deltaLambdaHistory.length, maxIterations);
        assert.equal(violationHistory[iterations - 1], result.maxViolation);
        assert.equal(deltaLambdaHistory[iterations - 1], result.maxDelta);
        const trace = histories[index + (contact ? 18 : 0)].split(",").map(Number);
        assert.equal(trace.length, 2 + 2 * maxIterations);
        assert.deepEqual(trace.slice(0, 2), [maxIterations, iterations]);
        [...violationHistory, ...deltaLambdaHistory].forEach((x, k) => near(x, trace[k + 2]));
        assert.deepEqual([mass, rhs, rows, options], saved);

        // Warm and cold solves both satisfy M v = rhs + Jᵀ λ.
        const total = rhs.slice();
        rows.forEach(({ jacobian }, i) => {
            for (const [j, value] of jacobian) total[j] += value * result.lambda[i];
        });
        total.forEach((x, j) => near(mass[j] * result.velocity[j], x));
    }
}

// The resistance fixture uses exact power-of-two masses.
await replayResistance((inverse, free, rows, options) =>
    solve(inverse.map(x => 1 / x), free.map((v, i) => v / inverse[i]), rows, options), "psor");

for (const [mass, rhs] of [
    [[], []], [new Float64Array(100001).fill(1), new Float64Array(100001)],
    [[0], [1]], [[-1], [1]], [[NaN], [1]], [[Infinity], [1]],
    [[1], [Infinity]], [[1], [NaN]], [[1, 2], [1]], [[1], [1, 2]],
]) {
    await assert.rejects(solveLumped(module, mass, rhs), RangeError);
    await assert.rejects(solve(mass, rhs, []), RangeError);
    await assert.rejects(solve(mass, rhs, [], { recordViolation: true }), RangeError);
}
await assert.rejects(solve([1], [0], [{ jacobian: [[1, 1]] }]), RangeError);
await assert.rejects(solve([1], [0], [], { friction: [0.5] }), RangeError);
await assert.rejects(solve([1], [0], [], { omega: 2 }), RangeError);

for (const options of [{ recordViolation: 1 }, { recordViolation: null },
    { recordViolation: true, maxIterations: 100001 }])
    await assert.rejects(solve([1], [0], [], options), RangeError);

// Only the constrained solver needs a representable reciprocal.
const tiny = Number.MIN_VALUE;
assert.deepEqual([...(await solveLumped(module, [tiny], [tiny]))], [1]);
await assert.rejects(solve([tiny], [tiny], []), RangeError);
await assert.rejects(solveLumped(module, [tiny], [1]), /overflow/i);

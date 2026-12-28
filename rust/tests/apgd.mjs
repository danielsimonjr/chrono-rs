// Replay ChSolverAPGD and check the returned best iterate, not just the last update.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { solveApgd } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const solve = (...args) => solveApgd(module, ...args);
const pair = (a, b) => [[a, 1], [b, -1]];
const axis = i => ({ jacobian: [[i, 1]] });

const histories = (await readFile(new URL("apgd-history.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(histories.length, 72);

async function checkHistory(inverse, free, rows, options) {
    const [n, m, budget, warm, tolerance, iterations, ...expected] = histories.shift();
    assert.deepEqual([free.length, rows.length, options.maxIterations, +(options.warmStart ?? false),
        options.tolerance ?? 0], [n, m, budget, warm, tolerance]);
    const s = await solve(inverse, free, rows, { ...options, recordViolation: true });
    assert.equal(s.iterations, iterations);
    assert.equal(s.converged, m === 0 || s.residual < tolerance);
    for (const h of [s.violationHistory, s.deltaLambdaHistory]) {
        assert.equal(h.length, budget);
        assert.ok(h.subarray(iterations).every(x => x === 0));
    }
    const actual = [s.residual, s.error, ...s.violationHistory, ...s.deltaLambdaHistory, ...s.velocity, ...s.lambda];
    assert.equal(actual.length, expected.length);
    actual.forEach((x, i) => assert.ok(Math.abs(x - expected[i]) <= 1e-12 * Math.max(1, Math.abs(expected[i]))));
}

async function replay(file, count, inverse, free, problem) {
    const csv = await readFile(new URL(file, import.meta.url), "utf8");
    const lines = csv.trim().split("\n");
    assert.equal(lines.length, count);
    for (const [i, line] of lines.entries()) {
        const row = line.split(",").map(Number);
        const [maxIterations, warm, tolerance] = row;
        const { rows, friction = [] } = problem(row);
        const offset = friction.length ? 6 : 3;
        assert.equal(row.length, offset + 2 + free.length + rows.length);
        const options = { maxIterations, warmStart: Boolean(warm), tolerance, friction };
        const saved = structuredClone([inverse, free, rows, options]);
        const result = await solve(inverse, free, rows, options);
        assert.equal(result.violationHistory, undefined);
        await checkHistory(inverse, free, rows, options);
        assert.deepEqual([inverse, free, rows, options], saved);
        assert.ok(result.velocity instanceof Float64Array && result.lambda instanceof Float64Array);
        assert.equal(result.velocity.length, free.length);
        assert.equal(result.lambda.length, rows.length);
        assert.equal(result.iterations, row[offset], `${file} case ${i} iterations`);
        assert.equal(result.converged, row[offset + 1] < tolerance);
        assert.equal(result.converged, result.iterations < maxIterations);
        if (friction.length) {
            const [, n, u, v] = result.lambda;
            const cohesion = row[4];
            assert.ok(n >= -cohesion && Math.hypot(u, v) <= friction[0] * (n + cohesion) + 1e-12);
        }
        const actual = [result.residual, ...result.velocity, ...result.lambda];
        actual.forEach((value, j) => {
            const expected = row[offset + 1 + j];
            assert.ok(Math.abs(value - expected) < 1e-12,
                `${file} case ${i} result ${j}: ${value} vs ${expected}`);
        });

        // APGD reconstructs velocity from the complete returned multiplier,
        // including for warm starts. The selected iterate can precede exit.
        const velocity = free.slice();
        rows.forEach(({ jacobian }, k) => {
            for (const [id, j] of jacobian) velocity[id] += inverse[id] * j * result.lambda[k];
        });
        velocity.forEach((v, k) => assert.ok(Math.abs(v - result.velocity[k]) < 1e-13));
    }
}

await replay("apgd.csv", 14, new Float64Array([1, 0.5, 0.25]), [-2, 0.5, 1], () => ({
    rows: [
        { jacobian: pair(0, 1), bias: 0.25, compliance: 0.125, lambda: -0.25 },
        { jacobian: pair(0, 2), bias: 2.5, compliance: 0.25, lambda: 0.125, unilateral: true },
        { jacobian: pair(1, 2), bias: -0.75, compliance: 0.125, lambda: 0.5, unilateral: true },
    ],
}));

await replay("apgd-contact.csv", 56, [1, 0.5, 0.25, 0.5, 0.25, 1],
    [-2, 1, -0.5, 0.5, -1, 0.25], ([, , , mu, cohesion, bias]) => ({
        friction: [mu],
        rows: [
            { jacobian: [[0, 1], [4, 1]], bias: 0.25, compliance: 0.125, lambda: -0.25 },
            { jacobian: pair(0, 3), bias, compliance: 0.125, lambda: 0.5,
                ...(cohesion ? { lower: -cohesion } : { unilateral: true }) },
            { jacobian: pair(1, 4), compliance: 0.25, lambda: -0.125 },
            { jacobian: pair(2, 5), compliance: 0.0625, lambda: 0.0625 },
        ],
    }));

{
    // A successful first sweep reports iteration zero, as in ChSolverAPGD.
    const empty = await solve([1], [2], []);
    assert.deepEqual([...empty.velocity, ...empty.lambda], [2]);
    assert.deepEqual([empty.iterations, empty.residual, empty.converged], [0, 0, true]);
    const stationary = await solve([1], [0], [axis(0)]);
    assert.deepEqual([stationary.iterations, stationary.residual, stationary.converged], [50, 0, false]);
    // All-one seeds force the fallback initial step scale.
    const result = await solve([1], [-2], [{ ...axis(0), lambda: 1, upper: 1.5 }],
        { warmStart: true, tolerance: 1e-12 });
    assert.deepEqual([...result.velocity, ...result.lambda], [-0.5, 1.5]);
    assert.deepEqual([result.iterations, result.residual, result.converged], [0, 0, true]);
}

{
    // With an identity Schur matrix the first trial is minus free velocity.
    // Exercise one scalar row, one sliding triple and one six-row contact.
    const rows = Array.from({ length: 10 }, (_, i) => axis(i));
    for (const i of [1, 4]) rows[i].unilateral = true;
    const result = await solve(Array(10).fill(1), [0.5, -1, 2, 0, -1, 0, 0, -2, -3, 0], rows,
        { maxIterations: 1, friction: [0.5, [0.5, 0.5, 0.25]] });
    const expected = [-0.5, 1.6, -0.8, 0, 2, 0, 0, 6 / 17, 1, 0];
    expected.forEach((x, i) => assert.ok(Math.abs(result.lambda[i] - x) < 1e-13));
    assert.equal(result.velocity[4], 1);
}

for (const options of [
    null, [], { recordViolation: 1 }, { recordViolation: null }, { omega: 1 }, { sharpness: 1 }, { warmStart: 1 }, { maxIterations: 0 },
    { maxIterations: 1.5 }, { maxIterations: 100001 }, { tolerance: -1 }, { tolerance: Infinity },
    { friction: [0.5] }, { friction: null },
]) {
    await assert.rejects(solve([1], [0], [axis(0)], options), RangeError);
}
for (const row of [
    null, {}, { jacobian: [[0.5, 1]] }, { jacobian: [[1, 1]] }, { jacobian: [[0, 1], [0, 2]] },
    { ...axis(0), lambda: NaN }, { ...axis(0), compliance: -1 }, { ...axis(0), lower: 2, upper: 1 },
    { ...axis(0), unilateral: true, upper: 1 },
]) {
    await assert.rejects(solve([1], [0], [row]), RangeError);
}
const normal = { ...axis(0), unilateral: true };
for (const friction of [[-1], [NaN], [[1, 0]], [[0.5, 0.25, 0]]]) {
    await assert.rejects(solve([1], [0], [normal, axis(0), axis(0)], { friction }), RangeError);
}
await assert.rejects(solve([1], [0], [axis(0), normal, axis(0)], { friction: [0.5] }), RangeError);
await assert.rejects(solve([-1], [0], [axis(0)]), RangeError);
await assert.rejects(solve([1], [], []), RangeError);
await assert.rejects(solve(Array(1000).fill(1), Array(1000).fill(0), [axis(0)], { maxIterations: 100000 }), RangeError);
await assert.rejects(solve([1], [Number.MAX_VALUE], [axis(0)]), RangeError);
assert.deepEqual([...(await solve([0], [0], [axis(0)])).lambda], [0]);

// With no rows, GetError retains 1e31 even though Solve returns zero.
// The high-scale probe must retain an actual iterate even when the error exceeds 1e31.
await checkHistory([1, 2], [-1, 0.5], [], { maxIterations: 1 });
await checkHistory([1, 2], [1e34, 1e34], [axis(0), axis(1)], { maxIterations: 1 });
assert.equal(histories.length, 0);

{
    const { exports: wasm } = await WebAssembly.instantiate(module);
    const offset = wasm.input_buffer(16);
    new DataView(wasm.memory.buffer, offset, 16).setFloat64(0, 1, true);
    assert.equal(wasm.solve_apgd_diagnostics(1, 0, 0, 2, 0, 0, 0, 2), -1);
    assert.equal(wasm.solve_apgd_diagnostics(1, 0, 0, 2, 0, 0, 0, 1), 9);
}

// The seed estimates L = 1 for diag(1,16). All four retries must retain the RHS.
const retryRows = [axis(0), { jacobian: [[1, 4]], bias: -32, lambda: 1 }];
const backtracked = await solve([1, 1], [0, 0], retryRows, { maxIterations: 1, warmStart: true, tolerance: 1e-11 });
assert.deepEqual([...backtracked.lambda], [0, 2]);
assert.deepEqual([...backtracked.velocity], [0, 8]);
assert.equal(backtracked.residual, 0);
await assert.rejects(solve([1], [0], [axis(0)], { compiledQuirks: 1 }), RangeError);
await assert.rejects(solve([1], [0], [axis(0)], { compiledQuirks: true, recordViolation: true }), RangeError);

{
    const options = { warmStart: true, tolerance: 1e-11, maxIterations: 150 };
    const pair = [0, 1].map(i => ({ ...axis(i), lambda: 1e16, bias: -(1e16 - 2) }));
    const fixed = await solve([1, 1], [0, 0], pair, options);
    assert.deepEqual([...fixed.lambda], [1e16 - 2, 1e16 - 2]);
    const singular = await solve([0], [0], [{ ...axis(0), bias: -1, lambda: 0.25 }], options);
    assert.deepEqual([singular.residual, singular.lambda[0], singular.converged], [1, 0.25, false]);
    const big = await solve([1, 2 ** 30], [0, 0], [axis(0), { ...axis(1), bias: -(2 ** 500), lambda: 1 }], options);
    assert.equal(big.lambda[1], 2 ** 470);
    for (const [inv, j, rhs, expected] of [[1e-200, 1, 1, 1e200], [1, 1e50, 1e160, 1e60]]) {
        const result = await solve([inv], [0], [{ jacobian: [[0, j]], bias: -rhs }], options);
        assert.ok(result.residual / rhs < 1e-12 && Math.abs(result.lambda[0] / expected - 1) < 1e-12);
    }
}

for (const seed of [0, 1]) {
    const tiny = 1e-320;
    const row = { ...axis(0), lambda: seed, bias: -(seed + 1) * tiny };
    const result = await solve([tiny], [0], [row], { warmStart: true, tolerance: Number.MIN_VALUE, maxIterations: 10 });
    assert.deepEqual([result.residual, result.lambda[0]], [0, seed + 1]);
}

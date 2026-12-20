// Standalone ChSolverPSOR sweeps, including the warm-start velocity increment.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { solveChronoPsor } from "../web/chrono.mjs";
import { replayScalar, replayContact, replayResistance } from "./common/projected.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const solve = (...args) => solveChronoPsor(module, ...args);
await replayScalar(solve, "psor");
await replayContact(solve, "psor");
await replayResistance(solve, "psor");

const axis = i => ({ jacobian: [[i, 1]] });
const once = { maxIterations: 1 };
{
    // First row sets v=1. The second sees that increment and sets v=-1.
    const rows = [{ ...axis(0), bias: -1 }, { ...axis(0), bias: 1 }];
    const result = await solve([1], [0], rows, { ...once, tolerance: 2 });
    assert.deepEqual([...result.lambda, ...result.velocity], [1, -2, -1]);
    assert.deepEqual([result.maxViolation, result.maxDelta, result.converged], [2, 2, false]);
    const warm = await solve([1], [0], [{ ...axis(0), bias: -2, lambda: 2 }],
        { warmStart: true, tolerance: 1e-9 });
    assert.deepEqual([...warm.velocity, ...warm.lambda, warm.iterations, warm.maxViolation, warm.maxDelta],
        [2, 2, 1, 0, 0]);
    assert.equal(warm.converged, true);
    const empty = await solve([1], [-2], []);
    assert.deepEqual([...empty.velocity, empty.lambda.length, empty.iterations, empty.converged],
        [-2, 0, 50, false]);
}

{
    // A complete sliding triple immediately updates the second contact's
    // normal speed. Both use the same linear DOFs, only the second can roll.
    const normal = { ...axis(0), unilateral: true };
    const triple = [normal, axis(1), axis(2)];
    const rows = [...triple, ...triple, axis(3), axis(4), axis(5)];
    const result = await solve(Array(6).fill(1), [-1, 0, 0, 0, 0, 0], rows,
        { ...once, friction: [0.5, [0.5, 0.25, 0.125]] });
    assert.deepEqual([...result.lambda], [1, 0, 0, 0, 0, 0, 0, 0, 0]);
    assert.deepEqual([...result.velocity], Array(6).fill(0));
}

for (const options of [
    null, { warmStart: 1 }, { omega: 2 }, { sharpness: 0 }, { tolerance: NaN },
    { maxIterations: 0 }, { iterations: 1 }, { friction: [0.5] }, { friction: [[0, 0, -1]] },
]) {
    await assert.rejects(solve([1], [0], [axis(0)], options), RangeError);
}
await assert.rejects(solve([1], [0], [axis(1)]), RangeError);
await assert.rejects(solve([0], [0], [axis(0)]), /singular/i);
const overflow = [{ ...axis(0), lambda: Number.MAX_VALUE }];
await assert.rejects(solve([2], [0], overflow, { warmStart: true }), /overflow/i);
assert.deepEqual(overflow, [{ ...axis(0), lambda: Number.MAX_VALUE }]);
assert.deepEqual([...(await solve([2], [0], overflow)).lambda], [0]);

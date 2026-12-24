// Projected Jacobi with sliding, rolling and spinning resistance.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { solvePJacobi } from "../web/chrono.mjs";
import { near, replayResistance } from "./common/projected.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const solve = (...args) => solvePJacobi(module, ...args);
const { inverse, free, rows } = await replayResistance(solve, "pjacobi");

{
    const axis = i => ({ jacobian: [[i, 1]] });
    const mixed = [
        axis(9), { ...axis(0), unilateral: true }, axis(1), axis(2),
        { ...axis(3), unilateral: true }, axis(4), axis(5), axis(6), axis(7), axis(8),
    ];
    const result = await solve(Array(10).fill(1), [-0.25, 1, 0, -1, 0, 0, -2, -3, 0, 0.75], mixed,
        { maxIterations: 1, omega: 1, friction: [0, [0.5, 0.5, 0.25]] });
    // Spin and roll both project using the original normal of 1. The final
    // rolling projection writes 2 to the normal, leaving its applied impulse at 1.
    [-0.75, 0.25, 0, 0, 2, 0, 0, 6 / 17, 1, 0].forEach((x, i) => near(result.lambda[i], x));
    [0, 1, 0, 0, 0, 0, -2 + 6 / 17, -2, 0, 0].forEach((x, i) => near(result.velocity[i], x));
    assert.equal(result.maxDelta, 1);
    assert.equal(result.maxViolation, 2);
}

{
    const options = { friction: [[0.5, 0.5, 0.25]] };
    const saved = structuredClone(rows);
    for (const triple of [
        [], [0.5, 0.25], [0.5, 0.25, 0, 0], [0.5, -1, 0.25], [0.5, 0.5, NaN],
        [0.5, Number.MAX_VALUE, 0], [0.5, "0.5", 0], [0.5, 0, null],
    ]) {
        await assert.rejects(solve(inverse, free, rows, { friction: [triple] }), RangeError);
    }
    await assert.rejects(solve(inverse, free, rows.slice(0, 3), options), RangeError);
    for (let i = 3; i < 6; i++) {
        const invalid = structuredClone(rows);
        invalid[i].unilateral = true;
        await assert.rejects(solve(inverse, free, invalid, options), RangeError);
    }
    const singular = rows.map((row, i) => i < 3 ? row : { ...row, compliance: 0, jacobian: [[i, 0]] });
    await assert.rejects(solve(inverse, free, singular, options), /singular/i);
    const extreme = free.slice();
    extreme[4] = 1e200;
    await assert.rejects(solve(inverse, extreme, rows, options), /overflow/i);
    assert.deepEqual(rows, saved);
}

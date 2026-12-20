// Projected Jacobi with sliding, rolling and spinning resistance.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { solvePJacobi } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const solve = (...args) => solvePJacobi(module, ...args);
const inverse = [1, 0.5, 0.25, 0.25, 1, 0.5, 0.5, 0.25, 1, 0.125, 0.25, 0.125];
const free = [-2, 1, -0.5, -3, 2, -1, 0.5, -1, 0.25, 1, -1, 0.5];
const seeds = [0.5, -0.125, 0.0625, 0.125, -0.25, 0.125];
const rows = seeds.map((lambda, i) => ({
    jacobian: [[i, 1], [i + 6, -1]], unilateral: i === 0, lambda,
    compliance: [0.125, 0.25, 0.0625, 0.125, 0.25, 0.375][i],
}));
const near = (actual, expected) => assert.ok(Math.abs(actual - expected) < 1e-13, actual + " vs " + expected);

const csv = await readFile(new URL("./pjacobi-resistance.csv", import.meta.url), "utf8");
const lines = csv.trim().split("\n");
assert.equal(lines.length, 30);
for (const [i, line] of lines.entries()) {
    const row = line.split(",").map(Number);
    assert.equal(row.length, 29);
    const [maxIterations, omega, sharpness, warm, tolerance, mu, roll, spin] = row;
    const options = {
        maxIterations, omega, sharpness, warmStart: Boolean(warm), tolerance, friction: [[mu, roll, spin]],
    };
    const saved = structuredClone([inverse, free, rows, options]);
    const result = await solve(inverse, free, rows, options);
    assert.deepEqual([inverse, free, rows, options], saved);
    assert.equal(result.iterations, row[8]);
    assert.equal(result.converged, row[9] < tolerance);
    assert.equal(result.velocity.length, 12);
    assert.equal(result.lambda.length, 6);
    const actual = [result.maxViolation, result.maxDelta, ...result.velocity, ...result.lambda];
    actual.forEach((value, j) => assert.ok(Math.abs(value - row[j + 9]) < 1e-13,
        `case ${i} field ${j + 9}, ${value} vs ${row[j + 9]}`));

    const applied = k => (result.velocity[k] - free[k]) / inverse[k];
    for (let k = 0; k < 6; k++) {
        near(applied(k), -applied(k + 6));
        if (k !== 0) near(applied(k), result.lambda[k] - (warm ? seeds[k] : 0));
    }
    // The normal increment was recorded before the angular projection.
    if (result.iterations === 1 && !warm) {
        near(applied(0), omega / 1.3125 * (2.5 + mu * Math.hypot(2, 0.75)) / (1 + mu * mu));
        assert.ok(result.lambda[0] > applied(0));
    }
}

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

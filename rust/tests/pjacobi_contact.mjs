// Projected Jacobi with scalar constraints followed by sliding contacts.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { solvePJacobi } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const solve = (...args) => solvePJacobi(module, ...args);
const inverse = [1, 0.5, 0.25, 0.5, 0.25, 1];
const free = [-2, 1, -0.5, 0.5, -1, 0.25];
const near = (actual, expected) => assert.ok(Math.abs(actual - expected) < 1e-13, actual + " vs " + expected);

function coupledRows(bias, cohesion) {
    const normal = cohesion === 0 ? { unilateral: true } : { lower: -cohesion };
    return [
        { jacobian: [[0, 1], [4, 1]], bias: 0.25, compliance: 0.125, lambda: -0.25 },
        { jacobian: [[0, 1], [3, -1]], ...normal, bias, compliance: 0.125, lambda: 0.5 },
        { jacobian: [[1, 1], [4, -1]], compliance: 0.25, lambda: -0.125 },
        { jacobian: [[2, 1], [5, -1]], compliance: 0.0625, lambda: 0.0625 },
    ];
}

const csv = await readFile(new URL("./pjacobi-contact.csv", import.meta.url), "utf8");
const lines = csv.trim().split("\n");
assert.equal(lines.length, 40);
for (const [i, line] of lines.entries()) {
    const row = line.split(",").map(Number);
    assert.equal(row.length, 21);
    const [maxIterations, omega, sharpness, warm, tolerance, mu, cohesion, bias] = row;
    const rows = coupledRows(bias, cohesion);
    const options = { maxIterations, omega, sharpness, warmStart: Boolean(warm), tolerance, friction: [mu] };
    const saved = structuredClone([inverse, free, rows, options]);
    const result = await solve(inverse, free, rows, options);
    assert.deepEqual([inverse, free, rows, options], saved);
    assert.equal(result.iterations, row[8]);
    assert.equal(result.converged, row[9] < tolerance);
    assert.equal(result.velocity.length, 6);
    assert.equal(result.lambda.length, 4);
    const actual = [result.maxViolation, result.maxDelta, ...result.velocity, ...result.lambda];
    actual.forEach((value, j) => assert.ok(Math.abs(value - row[j + 9]) < 1e-13,
        `case ${i} field ${j + 9}, ${value} vs ${row[j + 9]}`));

    // Only changes from the warm seeds contribute to the velocity change.
    const [joint, n, u, v] = result.lambda.map((value, k) => value - (warm ? rows[k].lambda : 0));
    const impulse = [joint + n, u, v, -n, joint - u, -v];
    result.velocity.forEach((x, k) => near(x, free[k] + inverse[k] * impulse[k]));
}

const axis = i => ({ jacobian: [[i, 1]] });
const normal = { ...axis(0), unilateral: true };
const bond = { ...axis(0), lower: -0.25 };
const once = { omega: 1, maxIterations: 1 };
{
    // The common contact diagonal is 2. Smooth the two cone projections
    // (1,0,0) and (1.75,-0.6,-0.8) after projection.
    const rows = [
        { ...axis(1), bias: -2 },
        normal, axis(1), axis(2),
        bond, axis(1), axis(2),
    ];
    const result = await solve([1, 2, 3], [-2, 3, 4], rows,
        { ...once, sharpness: 0.5, friction: [0, 0.5] });
    [-0.25, 0.5, 0, 0, 0.875, -0.3, -0.4].forEach((x, i) => near(result.lambda[i], x));
    [-0.625, 1.9, 2.8].forEach((x, i) => near(result.velocity[i], x));
    assert.equal(result.maxViolation, 2);
    assert.equal(result.maxDelta, 0.875);
}

{
    // Separation can satisfy the stopping test while the bond still carries load.
    const result = await solve([1, 1, 1], [0.125, -0.25, 0], [bond, axis(1), axis(2)],
        { omega: 1, tolerance: 1e-9, friction: [0.5] });
    assert.equal(result.iterations, 1);
    assert.equal(result.converged, true);
    assert.equal(result.maxViolation, 0);
    near(result.maxDelta, 0.1);
    near(result.lambda[0], -0.05);
    near(result.lambda[1], 0.1);
    near(result.velocity[0], 0.075);
    near(result.velocity[1], -0.15);
}

{
    // A zero diagonal for one tangent is valid when the average is positive.
    const rows = [axis(3), normal, axis(1), axis(2)];
    const run = mass => solve(mass, [-1, 0.25, 0, 0], rows, { ...once, friction: [0.5] });
    const result = await run([1, 0, 2, 1]);
    assert.deepEqual([...result.lambda], [0, 1, -0.25, 0]);
    assert.deepEqual([...result.velocity], [0, 0.25, 0, 0]);
    await assert.rejects(run([0, 0, 0, 1]), /singular/i);
}

{
    const rows = coupledRows(0, 0);
    const saved = structuredClone(rows);
    const scalar = await solve(inverse, free, rows);
    assert.deepEqual(await solve(inverse, free, rows, { friction: [] }), scalar);
    assert.deepEqual(await solve(inverse, free, rows, { friction: [[0.5, 0, 0]] }),
        await solve(inverse, free, rows, { friction: [0.5] }));
    for (const friction of [null, 0.5, [0.5, 0.5], [-1], [NaN], [Infinity], ["1"]]) {
        await assert.rejects(solve(inverse, free, rows, { friction }), RangeError);
    }
    const options = { friction: [0.5] };
    for (const invalid of [
        [normal, axis(1)],
        [axis(0), axis(1), axis(2)],
        [{ ...axis(0), lower: 0.1 }, axis(1), axis(2)],
        [{ ...bond, upper: 1 }, axis(1), axis(2)],
        [normal, { ...axis(1), unilateral: true }, axis(2)],
        [normal, axis(1), { ...axis(2), upper: 1 }],
    ]) {
        await assert.rejects(solve(inverse, free, invalid, options), RangeError);
    }
    const extreme = free.slice();
    extreme[2] = 1e200;
    await assert.rejects(solve(inverse, extreme, rows, options), /overflow/i);
    assert.deepEqual(rows, saved);
}

// Shared ChSolverPJacobi and ChSolverPSOR scalar and friction fixtures.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";

export const near = (actual, expected) => assert.ok(Math.abs(actual - expected) < 1e-13, actual + " vs " + expected);

async function replay(solve, file, count, offset, inverse, free, problem, verify) {
    const csv = await readFile(new URL(`../${file}.csv`, import.meta.url), "utf8");
    const lines = csv.trim().split("\n");
    assert.equal(lines.length, count);
    for (const [i, line] of lines.entries()) {
        const row = line.split(",").map(Number);
        const [maxIterations, omega, sharpness, warm, tolerance] = row;
        const { rows, friction } = problem(row);
        const options = { maxIterations, omega, sharpness, warmStart: Boolean(warm), tolerance };
        if (friction) options.friction = friction;
        const saved = structuredClone([inverse, free, rows, options]);
        const result = await solve(inverse, free, rows, options);
        assert.deepEqual([inverse, free, rows, options], saved);
        assert.ok(result.velocity instanceof Float64Array && result.lambda instanceof Float64Array);
        assert.equal(result.velocity.length, free.length);
        assert.equal(result.lambda.length, rows.length);
        assert.equal(row.length, offset + 3 + free.length + rows.length);
        assert.equal(result.iterations, row[offset], `${file} case ${i}`);
        assert.equal(result.converged, row[offset + 1] < tolerance);
        const actual = [result.maxViolation, result.maxDelta, ...result.velocity, ...result.lambda];
        actual.forEach((value, j) => assert.ok(Math.abs(value - row[offset + 1 + j]) < 1e-13,
            `${file} case ${i} result ${j}, ${value} vs ${row[offset + 1 + j]}`));
        verify?.(result, rows, options);
    }
}

export async function replayScalar(solve, solver) {
    const inverse = new Float64Array([1, 0.5, 0.25]);
    const pair = (a, b) => [[a, 1], [b, -1]];
    const coupled = [
        { jacobian: pair(0, 1), bias: 0.25, compliance: 0.125, lambda: -0.25 },
        { jacobian: pair(0, 2), bias: 2.5, compliance: 0.25, lambda: 0.125, unilateral: true },
        { jacobian: pair(1, 2), bias: -0.75, compliance: 0.125, lambda: 0.5, unilateral: true },
    ];
    const file = solver === "psor" ? "psor-scalar" : "pjacobi";
    await replay(solve, file, 18, 5, inverse, [-2, 0.5, 1], () => ({ rows: coupled }));
    await replay(solve, `${solver}-boxed`, 32, 8, inverse, [0, 0, 0], row => ({ rows: [
        { jacobian: pair(0, 1), bias: row[5], lower: -2, upper: 2, compliance: 0.125 },
        { jacobian: pair(0, 2), bias: row[6], lower: -0.25, upper: 0.25, compliance: 0.25, lambda: row[7] },
    ] }));
    return { inverse, coupled };
}

export async function replayContact(solve, solver) {
    const inverse = [1, 0.5, 0.25, 0.5, 0.25, 1];
    const free = [-2, 1, -0.5, 0.5, -1, 0.25];
    function coupledRows(bias, cohesion) {
        const normal = cohesion === 0 ? { unilateral: true } : { lower: -cohesion };
        return [
            { jacobian: [[0, 1], [4, 1]], bias: 0.25, compliance: 0.125, lambda: -0.25 },
            { jacobian: [[0, 1], [3, -1]], ...normal, bias, compliance: 0.125, lambda: 0.5 },
            { jacobian: [[1, 1], [4, -1]], compliance: 0.25, lambda: -0.125 },
            { jacobian: [[2, 1], [5, -1]], compliance: 0.0625, lambda: 0.0625 },
        ];
    }
    await replay(solve, `${solver}-contact`, 40, 8, inverse, free,
        row => ({ rows: coupledRows(row[7], row[6]), friction: [row[5]] }),
        (result, rows, { warmStart }) => {
            // PSOR applies the seed to the free velocity before the first sweep.
            // PJacobi instead accumulates just the changes from that seed.
            const subtract = warmStart && solver === "pjacobi";
            const [joint, n, u, v] = result.lambda.map((x, k) => x - (subtract ? rows[k].lambda : 0));
            const impulse = [joint + n, u, v, -n, joint - u, -v];
            result.velocity.forEach((x, k) => near(x, free[k] + inverse[k] * impulse[k]));
        });
    return { inverse, free, coupledRows };
}

export async function replayResistance(solve, solver) {
    const inverse = [1, 0.5, 0.25, 0.25, 1, 0.5, 0.5, 0.25, 1, 0.125, 0.25, 0.125];
    const free = [-2, 1, -0.5, -3, 2, -1, 0.5, -1, 0.25, 1, -1, 0.5];
    const seeds = [0.5, -0.125, 0.0625, 0.125, -0.25, 0.125];
    const rows = seeds.map((lambda, i) => ({
        jacobian: [[i, 1], [i + 6, -1]], unilateral: i === 0, lambda,
        compliance: [0.125, 0.25, 0.0625, 0.125, 0.25, 0.375][i],
    }));
    await replay(solve, `${solver}-resistance`, 30, 8, inverse, free,
        row => ({ rows, friction: [row.slice(5, 8)] }),
        (result, _, { omega, warmStart, friction: [[mu]] }) => {
            const applied = k => (result.velocity[k] - free[k]) / inverse[k];
            for (let k = 0; k < 6; k++) {
                near(applied(k), -applied(k + 6));
                const seed = warmStart && solver === "pjacobi" ? seeds[k] : 0;
                if (k !== 0) near(applied(k), result.lambda[k] - seed);
            }
            // The angular projection can change the normal after its increment.
            if (result.iterations === 1 && !warmStart) {
                near(applied(0), omega / 1.3125 * (2.5 + mu * Math.hypot(2, 0.75)) / (1 + mu * mu));
                assert.ok(result.lambda[0] > applied(0));
            }
        });
    return { inverse, free, rows };
}

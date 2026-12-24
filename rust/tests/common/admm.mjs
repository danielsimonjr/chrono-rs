// Cold and warm ChSolverADMM reactions on two moving bodies.
import assert from "node:assert/strict";
import { solveAdmmContacts, solveAdmmBlocks } from "../../web/chrono.mjs";

export async function replay(source, csv, fixture) {
    const scaled = fixture === "precondition";
    const customSteps = fixture === "steps";
    const blocks = customSteps || fixture === "blocks";
    const policies = customSteps ? 3 : 2;
    const solve = blocks ? solveAdmmBlocks : solveAdmmContacts;
    const lines = csv.trim().split("\n");
    assert.equal(lines.length, { mixed: 3, precondition: 4, blocks: 8, steps: 4 }[fixture]);
    const epsilon = blocks || scaled ? 1e-11 : 1e-9;
    for (const [index, line] of lines.entries()) {
        const scene = customSteps ? 2 * index + 1 : index;
        const precondition = scaled || scene >= 4;
        const values = line.split(",").map(Number);
        let cursor = 0;
        const take = n => values.slice(cursor, cursor += n);
        const [id, n, m, contacts, mu, rhoBilaterals] = take(6);
        assert.deepEqual([id, n, m, contacts], [scene, 12, 3 + 3 * contacts, [0, 1, 1, 2][scene % 4]]);
        const inverse = blocks ? [take(36), take(36)] : take(n), free = take(n);
        if (blocks) assert.ok(inverse.every(block => block[3 * 6 + 4] !== 0));
        const rows = Array.from({ length: m }, (_, i) => {
            const [bias, compliance] = take(2);
            const jacobian = take(n).map((x, j) => [j, x]);
            return { jacobian, bias, compliance, unilateral: i >= 3 && i % 3 === 0 };
        });
        for (let trial = 0; trial < 6 * policies; trial++) {
            const [mode, maxIterations, tolerance, iterations, primal, dual] = take(6);
            assert.equal(mode, Math.floor(trial / 3));
            const options = { maxIterations, primalTolerance: tolerance, dualTolerance: customSteps ? .2 * tolerance : tolerance,
                acceleration: mode >= policies ? "nesterov" : "basic", friction: Array(contacts).fill(mu) };
            if (customSteps) {
                const policy = ["balanced-unscaled", "balanced-fast", "balanced-range"][mode % 3];
                options.stepAdjustment = { policy, each: 3, threshold: 1.125, maxFactor: 2.25 };
            } else {
                options.adaptive = mode % 2 === 1;
            }
            if (precondition) options.precondition = true;
            if (blocks || precondition || scene === 2) options.rhoBilaterals = rhoBilaterals;
            const out = await solve(source, inverse, free, rows, options);
            assert.equal(out.iterations, iterations);
            assert.equal(out.converged, primal < tolerance && dual < options.dualTolerance);
            const expected = [primal, dual, ...take(n + m)];
            [out.primal, out.dual, ...out.velocity, ...out.lambda].forEach((x, i) => {
                assert.ok(Math.abs(x - expected[i]) < epsilon,
                    `scene ${scene} trial ${trial} field ${i}: ${x} vs ${expected[i]}`);
            });
            const [impulse, count, warmPrimal, warmDual] = take(4);
            const changed = free.slice();
            if (blocks) {
                for (let k = 0; k < 6; k++) changed[k] += impulse * inverse[0][k * 6 + 3];
            } else {
                changed[0] += impulse * inverse[0];
            }
            const reference = [warmPrimal, warmDual, ...take(n + m)];
            // Isolate agreement on the same C++ seed, then run end-to-end.
            // Small velocity differences can be amplified by y / rho_b.
            for (const replay of [true, false]) {
                const prior = rows.map((row, k) => ({ ...row, lambda: replay ? expected[2 + n + k] : out.lambda[k] }));
                const warmVelocity = replay ? expected.slice(2, 2 + n) : out.velocity;
                const repeated = await solve(source, inverse, changed, prior, {
                    ...options, maxIterations: count, primalTolerance: customSteps ? 1e-12 : 0,
                    dualTolerance: customSteps ? 2e-13 : 0, warmVelocity
                });
                assert.equal(repeated.iterations, count);
                assert.equal(repeated.converged, false);
                const tolerance = !replay && mode >= policies && rhoBilaterals < 1e-6 ? 1e-7 : epsilon;
                [repeated.primal, repeated.dual, ...repeated.velocity, ...repeated.lambda].forEach((x, i) => {
                    assert.ok(Math.abs(x - reference[i]) < tolerance,
                        `warm scene ${scene} trial ${trial} field ${i}: ${x} vs ${reference[i]}`);
                });
            }
        }
        assert.equal(cursor, values.length);
    }
}

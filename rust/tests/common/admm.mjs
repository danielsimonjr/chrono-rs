// Cold and warm ChSolverADMM reactions on two moving bodies.
import assert from "node:assert/strict";
import { solveAdmmContacts } from "../../web/chrono.mjs";

export async function replay(source, csv, precondition) {
    const lines = csv.trim().split("\n");
    assert.equal(lines.length, precondition ? 4 : 3);
    const epsilon = precondition ? 1e-11 : 1e-9;
    for (const [scene, line] of lines.entries()) {
        const values = line.split(",").map(Number);
        let cursor = 0;
        const take = n => values.slice(cursor, cursor += n);
        const [id, n, m, contacts, mu, rhoBilaterals] = take(6);
        assert.deepEqual([id, n, m, contacts], [scene, 12, 3 + 3 * contacts, [0, 1, 1, 2][scene]]);
        const inverse = take(n), free = take(n);
        const rows = Array.from({ length: m }, (_, i) => {
            const [bias, compliance] = take(2);
            const jacobian = take(n).map((x, j) => [j, x]);
            return { jacobian, bias, compliance, unilateral: i >= 3 && i % 3 === 0 };
        });
        for (let trial = 0; trial < 12; trial++) {
            const [mode, maxIterations, tolerance, iterations, primal, dual] = take(6);
            assert.equal(mode, Math.floor(trial / 3));
            const options = { maxIterations, primalTolerance: tolerance, dualTolerance: tolerance,
                acceleration: mode >= 2 ? "nesterov" : "basic", adaptive: mode % 2 === 1,
                friction: Array(contacts).fill(mu) };
            if (precondition) options.precondition = true;
            if (precondition || scene === 2) options.rhoBilaterals = rhoBilaterals;
            const out = await solveAdmmContacts(source, inverse, free, rows, options);
            assert.equal(out.iterations, iterations);
            assert.equal(out.converged, tolerance > 0);
            const expected = [primal, dual, ...take(n + m)];
            [out.primal, out.dual, ...out.velocity, ...out.lambda].forEach((x, i) => {
                assert.ok(Math.abs(x - expected[i]) < epsilon,
                    `scene ${scene} trial ${trial} field ${i}: ${x} vs ${expected[i]}`);
            });
            const [impulse, count, warmPrimal, warmDual] = take(4);
            const changed = free.slice();
            changed[0] += impulse * inverse[0];
            const reference = [warmPrimal, warmDual, ...take(n + m)];
            // Isolate agreement on the same C++ seed, then run end-to-end.
            // Small velocity differences can be amplified by y / rho_b.
            for (const replay of [true, false]) {
                const prior = rows.map((row, k) => ({ ...row, lambda: replay ? expected[2 + n + k] : out.lambda[k] }));
                const warmVelocity = replay ? expected.slice(2, 2 + n) : out.velocity;
                const repeated = await solveAdmmContacts(source, inverse, changed, prior, {
                    ...options, maxIterations: count, primalTolerance: 0, dualTolerance: 0, warmVelocity
                });
                assert.equal(repeated.iterations, count);
                assert.equal(repeated.converged, false);
                const tolerance = !replay && mode >= 2 && rhoBilaterals < 1e-6 ? 1e-7 : epsilon;
                [repeated.primal, repeated.dual, ...repeated.velocity, ...repeated.lambda].forEach((x, i) => {
                    assert.ok(Math.abs(x - reference[i]) < tolerance,
                        `warm scene ${scene} trial ${trial} field ${i}: ${x} vs ${reference[i]}`);
                });
            }
        }
        assert.equal(cursor, values.length);
    }
}

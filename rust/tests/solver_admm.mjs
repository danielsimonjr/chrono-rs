// Each row contains one shared descriptor, then sixteen independent cold solves.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { solveAdmmContacts } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("solver-admm.csv", import.meta.url), "utf8");
const steps = [];
for (const line of csv.trim().split("\n")) {
    const values = line.split(",").map(Number);
    let cursor = 0;
    const take = n => values.slice(cursor, cursor += n);
    const [step, n, m, mu] = take(4);
    steps.push(step);
    assert.deepEqual([n, m], [96, 45]);
    const inverse = take(n), free = take(n);
    const rows = Array.from({ length: m }, (_, i) => {
        const [bias, compliance, count] = take(3);
        const jacobian = Array.from({ length: count }, () => take(2));
        return { bias, compliance, jacobian, unilateral: i % 3 === 0 };
    });
    const friction = Array(m / 3).fill(mu);
    for (let trial = 0; trial < 16; trial++) {
        const [mode, maxIterations, tolerance, iterations, primal, dual] = take(6);
        assert.equal(mode, Math.floor(trial / 4));
        const settings = { maxIterations, primalTolerance: tolerance, dualTolerance: tolerance, friction, adaptive: mode % 2 === 1 };
        if (mode >= 2) settings.acceleration = "nesterov";
        const result = await solveAdmmContacts(module, inverse, free, rows, settings);
        assert.equal(result.iterations, iterations);
        assert.equal(result.converged, primal < tolerance && dual < tolerance);
        assert.ok(Math.abs(result.primal - primal) < 1e-9);
        assert.ok(Math.abs(result.dual - dual) < 1e-9);
        assert.equal(result.velocity.length, n);
        assert.equal(result.lambda.length, m);
        let violation = 0;
        for (let i = 0; i < m; i += 3) {
            const [normal, u, v] = result.lambda.subarray(i, i + 3);
            violation = Math.max(violation, Math.hypot(u, v) - mu * normal);
        }
        assert.equal(violation > 1e-10, maxIterations === 1);
        for (const x of [...result.velocity, ...result.lambda]) {
            const expected = values[cursor++];
            assert.ok(Math.abs(x - expected) < 1e-9, `step ${step}, trial ${trial}: ${x} vs ${expected}`);
        }
    }
    assert.equal(cursor, values.length);
    for (const bad of [{ rho: 0 }, { sigma: -1 }, { friction: [] }, { dualTolerance: Infinity },
        { acceleration: true }, { adaptive: 1 }, { maxIterations: 100000 }, { warmStart: true }]) {
        await assert.rejects(solveAdmmContacts(module, inverse, free, rows, { friction, ...bad }));
    }
}
assert.deepEqual(steps, [1, 4]);

const contact = [0, 1, 2].map(i => ({ jacobian: [[i, 1]], unilateral: i === 0 }));
for (const acceleration of ["basic", "nesterov"]) {
    for (const [speed, mu, maxIterations] of [[0, .4, 1000], [-1e300, 0, 5], [-1e200, .4, 5], [-1, 1e-200, 5]]) {
        const result = await solveAdmmContacts(module, [1,1,1], [speed,0,0], contact, {
            acceleration, maxIterations, friction: [mu], primalTolerance: 0, dualTolerance: 0
        });
        assert.equal(result.iterations, maxIterations);
        assert.equal(result.converged, false);
        assert.ok(Number.isFinite(result.primal) && Number.isFinite(result.dual));
        assert.ok(Math.abs(result.velocity[0]) <= Math.abs(speed) * .001);
    }
}

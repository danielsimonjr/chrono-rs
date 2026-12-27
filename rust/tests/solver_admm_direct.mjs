// ChSolverADMM with the direct solver of the caller: replay of solver-admm-direct.sh. Rust twin: solver_admm_direct.rs.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createDescriptor, solveAdmmBlocks, solveAdmmContacts } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const engineOf = async type => (await createDescriptor(module)).createDirectSolver({ type });
const BOUND = 5e-12;
let largest = 0, cases = 0;
const near = (a, b, bound = BOUND) => {
    largest = Math.max(largest, Math.abs(a - b));
    assert.ok(Math.abs(a - b) < bound, `case ${cases}: ${a} ${b}`);
};
for (const line of (await readFile(new URL("solver-admm-direct.csv", import.meta.url), "utf8")).trim().split("\n")) {
    const values = line.split(",").map(Number);
    let cursor = 0;
    const take = n => values.slice(cursor, cursor += n);
    const [, n, m, mu] = take(4);
    const inverse = take(n), free = take(n);
    const rows = Array.from({ length: m }, (_, i) => {
        const [bias, compliance, count] = take(3);
        return { bias, compliance, jacobian: Array.from({ length: count }, () => take(2)), unilateral: i % 3 === 0 };
    });
    const friction = Array(m / 3).fill(mu);
    for (let trial = 0; trial < 16; trial++) {
        const [kind, precondition, mode, primal, dual, setups, solves] = take(7);
        const engine = await engineOf(["SPARSE_LU", "SPARSE_QR"][kind]);
        const result = await engine.solveAdmm(inverse, free, rows, {
            maxIterations: 40, primalTolerance: 1e-4, dualTolerance: 1e-4, friction, adaptive: mode % 2 === 1,
            precondition: precondition === 1, acceleration: mode >= 2 ? "nesterov" : "basic" });
        near(result.primal, primal);
        near(result.dual, dual);
        assert.deepEqual([engine.setupCalls(), engine.solveCalls(), result.iterations], [setups, solves, solves]);
        const { size, entries } = engine.matrix();
        assert.equal(size, n + m);
        const actual = [...result.velocity, ...result.lambda,
            ...entries.filter(([i, j]) => i === j).map(e => e[2]), ...engine.solution()];
        const expected = take(3 * (n + m));
        assert.equal(actual.length, expected.length);
        actual.forEach((x, i) => near(x, expected[i]));
        cases++;
    }
    assert.equal(cursor, values.length);
}
assert.equal(cases, 32);
console.log(`ADMM engines: ${cases} solves, largest error ${largest}`);

// Two coupled mass blocks, a lock, a contact and a fixed DOF: the KKT system gives the result of the Schur system.
const free = [0.3, -2, 0.4, 0.7, -0.1];
const contact = [
    { jacobian: [[0, 1], [3, -1]], bias: 0.05 },
    { jacobian: [[1, 1], [4, 0.5]], bias: -0.1, unilateral: true },
    { jacobian: [[2, 1], [3, 0.3]] },
    { jacobian: [[0, 0.2], [4, 1]] }];
const blocks = [[2, 0.5, 0.1, 0.5, 1, 0.2, 0.1, 0.2, 1.5], [1, -0.3, -0.3, 0.8]];
for (const [mass, solve] of [[blocks, solveAdmmBlocks], [[2, 1, 0, 1.5, 0.8], solveAdmmContacts]]) {
    for (const precondition of [false, true]) {
        const options = { maxIterations: 200, rhoBilaterals: 0.1, friction: [0.4], precondition };
        const engine = await engineOf("SPARSE_LU");
        const expected = await solve(module, mass, free, contact, options);
        const result = await engine.solveAdmm(mass, free, contact, options);
        assert.ok(result.converged && result.iterations === expected.iterations);
        result.velocity.forEach((x, i) => near(x, expected.velocity[i], 1e-12));
        result.lambda.forEach((x, i) => near(x, expected.lambda[i], 1e-12));
        engine.solution().slice(0, 5).forEach((x, i) => near(x, result.velocity[i], 1e-12));
    }
}

const engine = await engineOf("SPARSE_LU");
const row = [{ jacobian: [[0, 1]] }];
await assert.rejects(engine.solveAdmm([1], [NaN], row));
await assert.rejects(engine.solveAdmm([1], [1], row, { recordViolation: true }));
await assert.rejects(engine.solveAdmm(Array(1000).fill(1), Array(1000).fill(1), row));
assert.equal(engine.setupCalls(), 0);
near((await engine.solveAdmm([1], [1], row)).lambda[0], -1, 1e-5);

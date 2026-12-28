// Each row contains one shared descriptor, then twelve independent cold solves.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { solveApgd, solveBbContacts } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("solver-stack.csv", import.meta.url), "utf8");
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
    for (let trial = 0; trial < 12; trial++) {
        const [method, maxIterations, tolerance, iterations, residual, stop] = take(6);
        assert.equal(method, Math.floor(trial / 4));
        const settings = { maxIterations, tolerance, friction };
        const result = method === 0
            ? await solveApgd(module, inverse, free, rows, { ...settings, compiledQuirks: true })
            : await solveBbContacts(module, inverse, free, rows, { ...settings, precondition: method === 1 });
        assert.equal(result.iterations, iterations);
        assert.equal(result.converged, stop < tolerance);
        assert.ok(Math.abs(result.residual - residual) < 1e-14);
        if (method !== 0) assert.ok(Math.abs(result.relativeResidual - stop) < 1e-14);
        assert.equal(result.velocity.length, n);
        assert.equal(result.lambda.length, m);
        for (const x of [...result.velocity, ...result.lambda]) {
            const expected = values[cursor++];
            assert.ok(Math.abs(x - expected) < 1e-12, `step ${step}, trial ${trial}: ${x} vs ${expected}`);
        }
    }
    assert.equal(cursor, values.length);
}
assert.deepEqual(steps, [1, 4]);

const rows = [0, 1, 2].map(i => ({ jacobian: [[i, 1]], unilateral: i === 0, lambda: Number(i === 0) }));
const solve = (options, mass = [1, 0, 0]) =>
    solveBbContacts(module, mass, [-1, 0, 0], rows, { friction: [0.4], warmStart: true, ...options });
const exact = await solve({ maxIterations: 4 });
assert.equal(exact.iterations, 4);
assert.equal(exact.converged, false);
assert.equal(exact.residual, 0);
assert.equal((await solve({ tolerance: 1e-6 })).iterations, 1);
await assert.rejects(solve({}, [0, 0, 0]), /Singular/);
for (const invalid of [{ precondition: 1 }, { maxIterations: 0 }, { tolerance: -1 }, { friction: [] },
    { friction: [[0.4, 0.1, 0]] }, { friction: [NaN] }]) {
    await assert.rejects(solve(invalid));
}

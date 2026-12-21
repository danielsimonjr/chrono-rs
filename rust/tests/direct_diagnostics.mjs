// Chrono_core sparse diagonal and wheel snapshots, without vendor backends.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createDirectSolver } from "../web/chrono.mjs";
const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const text = await readFile(new URL("direct-diagnostics.csv", import.meta.url), "utf8");
const scenarios = text.trim().split("\n").map(s => s.split(",").map(Number));
assert.equal(scenarios.length, 4);
let locked, coordinates;
for (const [id, data] of scenarios.entries()) {
    const [key, size, count, nulls] = data;
    assert.equal(id, key);
    let offset = 4;
    const take = n => data.slice(offset, offset += n);
    const pivots = take(nulls);
    const entries = Array.from({ length: count }, () => take(3));
    const pattern = entries.map(([i, j]) => [i, j]);
    const values = entries.map(row => row[2]);
    const rhs = take(size);
    const fresh = await createDirectSolver(module, { size, pattern });
    if (id % 2 === 0) {
        locked = await createDirectSolver(module, { size, pattern });
        coordinates = pattern;
    }
    assert.deepEqual(coordinates, pattern);
    const report = locked.factor(values);
    assert.deepEqual(report, fresh.factor(values));
    assert.deepEqual(report.nullPivots, pivots);
    if (id === 1) {
        assert.deepEqual(report, { storedEntries: 0, nullPivots: [2] });
        assert.throws(() => locked.solve(rhs));
    } else {
        const s = locked.solve(rhs);
        assert.deepEqual(s, fresh.solve(rhs));
        const expected = take(size);
        const [residual, error] = take(2);
        assert.equal(s.x.length, size);
        s.x.forEach((v, i) => assert.ok(Math.abs(v - expected[i]) < 1e-11 * Math.max(1, Math.abs(expected[i]))));
        assert.ok(Math.abs(s.residualInf - residual) < 1e-11);
        assert.ok(Math.abs(s.backwardError - error) < 1e-14);
    }
    assert.equal(offset, data.length);
}

const pattern = [[0, 1], [1, 0], [1, 1], [0, 1]];
const solver = await createDirectSolver(module, { size: 2, pattern });
const rhs = [4, 6];
assert.throws(() => solver.solve(rhs));
assert.throws(() => solver.errors(rhs, rhs));
assert.deepEqual(solver.factor([1, 4, 1, 1]), { storedEntries: 3, nullPivots: [] });
assert.deepEqual([...solver.solve(rhs).x], [1, 2]);
const batch = solver.solveMany([[4, 5], [-4, -5]], true);
assert.deepEqual(batch.map(r => [...r.x]), [[2, 1], [-2, -1]]);
assert.deepEqual(solver.errors([1, 1], [4, 5], true), { residualInf: 2, backwardError: 2 / 9 });
assert.deepEqual(solver.errors([1, 1], rhs), { residualInf: 2, backwardError: 2 / 11 });
assert.throws(() => solver.factor([1, 2]));
assert.throws(() => solver.factor([1, 2, 3, 4], -1));
assert.throws(() => solver.factor([1, NaN, 3, 4]));
assert.throws(() => solver.solveMany([]));
assert.throws(() => solver.solveMany(Array(65).fill(rhs)));
assert.throws(() => solver.solve(rhs, 1));
assert.deepEqual([...solver.solve(rhs).x], [1, 2]);
assert.deepEqual(solver.factor([1, 1e-10, 1, -1], 1e-9).nullPivots, [0]);
assert.throws(() => solver.solve(rhs));
assert.deepEqual(solver.factor([0, 0, 0, 0]).nullPivots, [0, 1]);
solver.factor([1, 4, 1, 1]);
assert.deepEqual([...solver.solve(rhs).x], [1, 2]);
await assert.rejects(createDirectSolver(module, { size: 2, pattern: [[2, 0]] }));
const limited = await createDirectSolver(module, { size: 2, pattern, maxEntries: 2 });
assert.throws(() => limited.factor([1, 4, 1, 1]), /storage limit/);

// Pattern is captured at invocation, even when its nested arrays are reused.
const mutable = [[0, 0], [0, 1], [1, 1]];
const pending = createDirectSolver(module, { size: 2, pattern: mutable });
mutable[0][0] = 1;
mutable.length = 0;
const large = await pending;
assert.equal(large.factor([1e308, 1e308, 1e308]).storedEntries, 3);
assert.deepEqual([...large.solve([1e308, 0]).x], [1, 0]);
assert.equal(large.errors([1, 0], [0, 0]).backwardError, .5);

// Compare the MUMPS engine outputs using a reused portable LU analysis.
const mumps = await readFile(new URL("mumps-engine.csv", import.meta.url), "utf8");
const reuse = await createDirectSolver(module, { size: 3, pattern: [[0,0],[1,1],[2,2]] });
for (const line of mumps.trim().split("\n")) {
    const r = line.split(",").map(Number);
    const report = reuse.factor(r.slice(0, 3));
    const expected = r.slice(6, 9), rhs = [2, 1, 3];
    assert.equal(r[3], 0);
    assert.deepEqual(report.nullPivots, r[4] === 0 ? [] : [r[5]]);
    if (!r[4]) assert.deepEqual([...reuse.solve(rhs).x], expected);
    else assert.throws(() => reuse.solve(rhs));
    const metrics = reuse.errors(expected, rhs);
    assert.equal(metrics.residualInf, r[9]);
    assert.ok(Math.abs(metrics.backwardError - r[10]) < 1e-15);
}

// Replay the original ChMumpsEngine batched-solve trace with portable LU.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createDirectSolver } from "../web/chrono.mjs";

const wasm = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const text = await readFile(new URL("mumps-ordered.csv", import.meta.url), "utf8");
const rows = text.trim().split("\n").map(s => s.split(",").map(Number));
assert.equal(rows.length, 8);

let peak = 0;
for (const orderAt of [9, 15]) {
    // Run once using PERM_IN and once using the returned symbolic permutation.
    let solver, writes, order, previous;
    let analyses = 0, factors = 0, solves = 0;
    for (const [i, row] of rows.entries()) {
        const [mode, revision, trans, size, count, nrhs, used, negative, det] = row;
        assert.deepEqual([mode, revision, trans, size, used], [i < 4 ? 0 : 2, (i >> 1) % 2, i % 2, 6, 1]);
        assert.equal(negative, mode ? 3 : -1);
        const permutation = row.slice(orderAt, orderAt + size);
        let pos = 21;
        const take = n => row.slice(pos, pos += n);
        const triples = Array.from({ length: count }, () => take(3));
        const pattern = triples.map(([r, c]) => [r, c]);
        const values = triples.map(([, , v]) => v);
        if (i % 4 === 0) {
            solver = await createDirectSolver(wasm, {
                size, pattern, symmetricLower: mode === 2, permutation, maxEntries: size * size,
            });
            writes = pattern;
            order = permutation;
            ++analyses;
        }
        assert.deepEqual(pattern, writes);
        assert.deepEqual(permutation, order);
        if (!trans) {
            assert.deepEqual(solver.factor(values).nullPivots, []);
            previous = values;
            ++factors;
        }
        assert.deepEqual(values, previous);
        const info = solver.factorInfo();
        assert.equal(info.determinantSign, Math.sign(det));
        assert.ok(Math.abs(info.logAbsDeterminant - Math.log(Math.abs(det))) < 1e-13);
        assert.deepEqual(info.pivotRows.sort(), [0, 1, 2, 3, 4, 5]);

        const cases = Array.from({ length: nrhs }, () => ({ rhs: take(size), x: take(size), errors: take(2) }));
        assert.equal(pos, row.length);
        const results = solver.solveMany(cases.map(c => c.rhs), Boolean(trans));
        assert.equal(results.length, nrhs);
        for (const [k, result] of results.entries()) {
            const expected = cases[k];
            result.x.forEach((x, j) => {
                const delta = Math.abs(x - expected.x[j]);
                assert.ok(delta < 1e-12, `row ${i} vector ${k} component ${j}: ${delta}`);
                peak = Math.max(peak, delta);
            });
            assert.ok(Math.abs(result.residualInf - expected.errors[0]) < 1e-12);
            assert.ok(Math.abs(result.backwardError - expected.errors[1]) < 1e-14);
            assert.deepEqual(solver.errors(result.x, expected.rhs, Boolean(trans)), {
                residualInf: result.residualInf, backwardError: result.backwardError,
            });
            ++solves;
        }
    }
    assert.deepEqual([analyses, factors, solves], [2, 4, 20]);
}

const permutation = new Uint32Array([1, 2, 0]);
const pending = createDirectSolver(wasm, { size: 3, pattern: [[0, 1], [1, 2], [2, 0]], permutation });
permutation.fill(0); // asynchronous creation must snapshot the ordering
const cycle = await pending;
assert.throws(() => cycle.factorInfo(), RangeError);
cycle.factor([3, 4, 2]);
assert.deepEqual(cycle.factorInfo().pivotRows, [1, 2, 0]);
assert.deepEqual(Array.from(cycle.solve([6, 3, 8], true).x), [1, 2, 3]);

const lower = await createDirectSolver(wasm, {
    size: 3, pattern: [[1, 0], [1, 0], [1, 1], [2, 2]], symmetricLower: true, permutation: [1, 2, 0],
});
lower.factor([0.5, 1.5, 1, -3]);
assert.throws(() => lower.factor([1, NaN, 1, 0]), RangeError);
assert.deepEqual(Array.from(lower.solve([4, 4, 9]).x), [1, 2, -3]);
assert.deepEqual(lower.factor([1, 1, 1, 0]).nullPivots, [2]);
assert.throws(() => lower.factorInfo(), RangeError);
assert.throws(() => lower.solve([1, 2, 3]), RangeError);
for (const invalid of [
    { permutation: [2, 1] }, { permutation: [0, 0] }, { permutation: [1] }, { permutation: null },
    { permutation: [0.5, 1] }, { symmetricLower: true }, { symmetricLower: 1 },
]) await assert.rejects(createDirectSolver(wasm, { size: 2, pattern: [[0, 1]], ...invalid }), RangeError);
console.log(`Ordered LU vs MUMPS, 20 RHS in both orderings, maximum solution error ${peak}`);

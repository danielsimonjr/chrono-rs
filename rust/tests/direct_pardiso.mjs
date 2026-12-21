// Original ChSolverPardisoMKL solves from pardiso-direct.sh. The two
// preceding C++ captures supply sparse entries in their original order.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createDirectSolver } from "../web/chrono.mjs";
const wasm = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
async function capture(name) {
    const text = await readFile(new URL(name, import.meta.url), "utf8");
    return text.trim().split("\n").map(s => s.split(",").map(Number));
}

const ordered = await capture("mumps-ordered.csv");
const wheel = await capture("direct-diagnostics.csv");
const rows = await capture("pardiso-direct.csv");
assert.equal(rows.length, 12);
let locked, retained;
let peak = 0, residual = 0, improvements = 0;
for (const [i, row] of rows.entries()) {
    const [problem, revision, trans, size, lockedPasses, freshPasses] = row;
    assert.deepEqual([problem, revision, trans], [Math.floor(i / 4), (i >> 1) % 2, i % 2]);
    assert.equal(size, problem === 2 ? 21 : 6);
    assert.equal(row.length, 10 + 4 * size);
    const tire = problem === 2;
    const data = tire ? wheel[2 + revision] : ordered[4 * problem + 2 * revision];
    const start = tire ? 4 : 21;
    const count = data[tire ? 2 : 4];
    const entries = Array.from({ length: count }, (_, k) => data.slice(start + 3*k, start + 3*k + 3));
    const pattern = entries.map(([r, c]) => [r, c]);
    const values = entries.map(([, , v]) => v);
    const permutation = row.slice(6, 6 + size);
    const rhs = row.slice(6 + size, 6 + 2*size);
    assert.deepEqual(rhs, data.slice(start + 3*count, start + 3*count + size));
    const config = { size, pattern, permutation, symmetricLower: problem === 1, maxEntries: size*size };
    if (i % 4 === 0) {
        retained = config;
        locked = await createDirectSolver(wasm, config);
    }
    assert.deepEqual(config, retained);
    if (!trans) assert.deepEqual(locked.factor(values).nullPivots, []);
    const fresh = await createDirectSolver(wasm, config);
    fresh.factor(values);
    const transpose = Boolean(trans);
    const initial = locked.solve(rhs, transpose);
    const result = locked.solveRefined(rhs, { transpose });
    assert.deepEqual(result, fresh.solveRefined(rhs, { transpose }));
    assert.ok(result.residualInf <= initial.residualInf && result.backwardError <= initial.backwardError);
    assert.ok(result.refinements <= 2);
    if (result.refinements > 0) ++improvements;
    for (const [kind, attempts] of [lockedPasses, freshPasses].entries()) {
        assert.ok(attempts >= 0 && attempts <= 2);
        const at = 6 + 2*size + kind*(size + 2);
        result.x.forEach((x, k) => {
            const delta = Math.abs(x - row[at + k]);
            assert.ok(delta < 1e-12, `row ${i} component ${k}: ${delta}`);
            peak = Math.max(peak, delta);
        });
        assert.ok(Math.abs(result.residualInf - row[at + size]) < 1e-12);
        assert.ok(Math.abs(result.backwardError - row[at + size + 1]) < 1e-14);
        residual = Math.max(residual, result.residualInf);
    }
}

const solver = await createDirectSolver(wasm, { size: 2, pattern: [[0, 0], [0, 1], [1, 0], [1, 1]] });
solver.factor([24, 2, 1, 5]);
const b = [3, 4];
const plain = solver.solve(b);
const better = solver.solveRefined(b);
assert.equal(better.refinements, 1);
assert.equal(better.residualInf, 0);
assert.ok(plain.residualInf > 0);
for (const settings of [{ maxRefinements: 0 }, { tolerance: plain.backwardError }]) {
    assert.deepEqual(solver.solveRefined(b, settings), { ...plain, refinements: 0 });
}
for (const settings of [
    { maxRefinements: -1 }, { maxRefinements: 101 }, { maxRefinements: 0.5 },
    { transpose: 1 }, { tolerance: -1 }, { tolerance: NaN },
]) assert.throws(() => solver.solveRefined(b, settings), RangeError);
assert.deepEqual(solver.solveRefined(b, { maxRefinements: 100 }), better);
solver.factor([0, 0, 0, 0]);
assert.throws(() => solver.solveRefined(b), RangeError);
console.log(`PARDISO, ${rows.length} cases, max solution error ${peak}, max residual ${residual}, improved ${improvements}`);

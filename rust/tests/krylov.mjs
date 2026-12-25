// solveSparse (CsrMatrix::solve_krylov) through Wasm: the solutions of
// rust/tests/krylov.rs and the GMRES basis limit n (min(restart, n,
// maxIterations) + 1) <= 4 Mi, at the largest accepted size and one above.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { solveSparse } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const entries = [[0, 0, 4], [0, 1, 1], [1, 0, -1], [1, 1, 3], [1, 2, 1], [2, 1, 2], [2, 2, 5]];
for (const method of ["gmres", "bicgstab"]) {
    for (const precondition of [false, true]) {
        const r = await solveSparse(module, { entries, rhs: [6, 8, 19], method, precondition });
        r.x.forEach((v, i) => assert.ok(Math.abs(v - [1, 2, 3][i]) < 1e-9, `${method} ${v}`));
        assert.ok(r.relativeResidual <= 1e-10 && r.iterations > 0 && r.iterations <= 3);
        // The absolute residual ||b - A x|| (GetResidual), measured from the returned vector.
        const ax = [0, 0, 0];
        for (const [i, j, v] of entries) ax[i] += v * r.x[j];
        const bNorm = Math.sqrt(6 * 6 + 8 * 8 + 19 * 19);
        const measured = Math.sqrt(ax.reduce((s, v, i) => s + (v - [6, 8, 19][i]) ** 2, 0));
        assert.ok(Math.abs(r.residual - measured) <= 1e-12 * bNorm, `${r.residual} ${measured}`);
        assert.ok(Math.abs(r.residual - r.relativeResidual * bNorm) <= 1e-15 * bNorm);
        assert.equal(r.x.length, 3);
    }
    // SetAbsRes: an absolute tolerance of 1 ends the solve once ||b - A x|| <= 1, in fewer iterations than the
    // relative 1e-14 alone needs; a negative or non-finite one is refused.
    {
        const strict = await solveSparse(module, { entries, rhs: [6, 8, 19], method, precondition: false, tolerance: 1e-14 });
        const early = await solveSparse(module, { entries, rhs: [6, 8, 19], method, precondition: false, tolerance: 1e-14, absoluteTolerance: 1 });
        assert.ok(early.residual <= 1 && early.iterations < strict.iterations, `${early.residual} ${early.iterations} ${strict.iterations}`);
        for (const absoluteTolerance of [-1, NaN, Infinity])
            await assert.rejects(solveSparse(module, { entries, rhs: [6, 8, 19], method, absoluteTolerance }));
    }
    // SetVerbose: the printf line of the solvers of Chrono::FSI; the values stay the same.
    {
        const problem = { entries, rhs: [6, 8, 19], method, precondition: false, tolerance: 1e-14, absoluteTolerance: 1 };
        const quiet = await solveSparse(module, problem), loud = await solveSparse(module, { ...problem, verbose: true });
        const number = loud.residual.toExponential(4).replace(/e([+-])(\d)$/, "e$10$2");
        assert.equal(loud.log, `Iterations=${loud.iterations}\t ||b-A*x||=${number}\n`);
        assert.deepEqual([quiet.log, quiet.x, quiet.residual], [undefined, loud.x, loud.residual]);
        await assert.rejects(solveSparse(module, { ...problem, verbose: 1 }));
    }
    // One iteration cannot solve it without the preconditioner.
    await assert.rejects(solveSparse(module, { entries, rhs: [6, 8, 19], method, precondition: false, maxIterations: 1 }));
}
// 16384 diagonal coordinates: restart 255 fills the 4 Mi basis, 256 is refused.
const n = 16384;
const diagonal = Array.from({ length: n }, (_, i) => [i, i, 1 + (i % 5)]);
const rhs = Array.from({ length: n }, (_, i) => 1 + (i % 5));
const largest = await solveSparse(module, { entries: diagonal, rhs, restart: 255 });
assert.ok(largest.x.every(v => Math.abs(v - 1) < 1e-12));
await assert.rejects(solveSparse(module, { entries: diagonal, rhs, restart: 256 }));
// The limit binds GMRES only.
const b = await solveSparse(module, { entries: diagonal, rhs, method: "bicgstab", restart: 256 });
assert.ok(b.x.every(v => Math.abs(v - 1) < 1e-12));
console.log("krylov.mjs passed");

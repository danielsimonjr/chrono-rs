// ChSolverComplexPardisoMKL with Intel oneMKL through Wasm against pardiso-complex.csv, as pardiso_complex.rs.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createComplexDirectSolver, factorComplex } from "../web/chrono.mjs";

const wasm = await WebAssembly.compile(await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("pardiso-complex.csv", import.meta.url), "utf8")).trim().split("\n").map(l => l.split(",").map(Number));
assert.equal(rows.length, 7);
const solver = await createComplexDirectSolver(wasm);
let worst = 0;
for (const row of rows) {
    const [, n, m, setup] = row, at = 4 + 4 * m, end = at + 2 * n;
    const entries = Array.from({ length: m }, (_, k) => row.slice(4 + 4 * k, 8 + 4 * k));
    const part = (v, k) => v.filter((_, i) => i % 2 === k);
    const b = row.slice(at, end), x = row.slice(end + 1);
    assert.deepEqual([setup, row[end], x.length], [1, 1, 2 * n]);
    const scale = Math.max(...x.map(Math.abs));
    const compare = ({ real, imaginary }) => [real, imaginary].forEach((v, k) =>
        part(x, k).forEach((e, i) => { worst = Math.max(worst, Math.abs(v[i] - e) / scale); }));
    // One solver object takes each matrix in turn, as the C++ one does.
    solver.setMatrix(n, entries);
    assert.equal(solver.setup(), true);
    compare(solver.solve(part(b, 0), part(b, 1)));
    // The factors alone.
    compare((await factorComplex(wasm, { size: n, entries })).solve(part(b, 0), part(b, 1)));
}
assert.ok(worst < 2.5e-15, `${worst}`);
assert.throws(() => solver.solve([1, 1], [0, 0]), RangeError);
await assert.rejects(factorComplex(wasm, { size: 2, entries: [[0, 0, 1, 1], [1, 0, 1, 0]] }), RangeError);
console.log(`complex pardiso: ${rows.length} systems, ${worst.toExponential(1)}`);

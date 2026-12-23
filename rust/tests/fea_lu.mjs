// Replay fea-lu.csv (LU_factor and LU_solve of ChUtilsFEA.h) through WebAssembly; see fea_lu.rs.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { luSolve } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("fea-lu.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 26);
// The same operations in the same order as the C++ loops: bitwise equal.
const TOLERANCE = 0;
const inputs = [
    [0, 2, 1, 1, 1, 0, 3, 0, 1],
    [1, 0, 2, 1, 0, 3, -1, 0, 1],
    [1, 2, 3, 0, 0, 0, 4, 5, 6],
    [10, 1, -2, 0.5, 1, 12, 3, -1, -2, 3, 15, 2, 0.5, -1, 2, 9],
    [1e-8, 3, -2, 1, 2e3, -1, 0.5, 4, -0.25, 7, 1e-3, -6, 5, 5, 5, 5.0000001],
    Array.from({ length: 36 }, (_, k) => Math.sin(1.3 * k + 0.7) * 10 ** (k % 5 - 2)),
    [1, 1, 1, 1 + 1e-16],
    [1, 1, 1, 1 + 1e-12],
    [1e10, 2e10, -1e10, 3e-10, 1e-10, 2e-10, 1, 0, 4],
];
let worst = 0;
for (const row of rows) {
    const [c, n, ok] = row;
    const matrix = Array.from({ length: n }, (_, i) => inputs[c].slice(n * i, n * i + n));
    const b = ok ? row.slice(4 + n * n + n, 4 + n * n + 2 * n) : Array(n).fill(1);
    const r = await luSolve(module, matrix, b, { compiledQuirks: true });
    // The documented default rejects the singular cases 1 and 6.
    assert.equal((await luSolve(module, matrix, b)) === null, !ok || c === 1 || c === 6);
    if (!ok) {
        assert.equal(r, null);
        continue;
    }
    const actual = [Number(r.pivoting), ...r.lu, ...r.pivots, ...b, ...r.solution];
    assert.equal(actual.length, row.length - 3);
    actual.forEach((x, k) => {
        const error = Math.abs(x - row[k + 3]);
        worst = Math.max(worst, error);
        assert.ok(error <= TOLERANCE, `case ${c} column ${k + 3}: ${x} vs ${row[k + 3]}`);
    });
}
// The largest order and one above it, and non-finite input.
const eye = n => Array.from({ length: n }, (_, i) => Array.from({ length: n }, (_, j) => Number(i === j)));
assert.deepEqual((await luSolve(module, eye(8), [1, 2, 3, 4, 5, 6, 7, 8])).solution, [1, 2, 3, 4, 5, 6, 7, 8]);
await assert.rejects(luSolve(module, eye(9), Array(9).fill(1)));
await assert.rejects(luSolve(module, eye(2), [NaN, 1]));
// The export checks the order and the input size itself, and keeps the memory small.
const raw = (await WebAssembly.instantiate(module)).exports;
assert.equal(raw.fea_lu_solve(9, 0), 0);
assert.equal(raw.fea_lu_solve(3, 2), 0);
assert.equal(raw.fea_lu_solve(3, 0), 0);
assert.ok(raw.memory.buffer.byteLength < 96 * 2 ** 20);
console.log(`fea_lu: ${rows.length} rows, largest error ${worst}`);

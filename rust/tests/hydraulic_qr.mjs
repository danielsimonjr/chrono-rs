// ChSolverSparseQR reference descriptors. Compare the actual permutation,
// solution and residual independently of assembly and integration drift.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { solveOrderedQr } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("hydraulic-qr.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
let cursor = 0;
for (const [scene, n] of [23, 23, 23, 14, 18].entries()) {
    for (const step of [1, 2, 17, 40]) {
        const entries = [], rhs = [], solution = [], pivots = [];
        while (rows[cursor]?.[0] === scene && rows[cursor][1] === step) {
            const row = rows[cursor++];
            assert.equal(row.length, 7);
            const [, , i, j, value, x, column] = row;
            if (j >= 0) entries.push([i, j, value]);
            else {
                assert.equal(j, -1);
                assert.equal(i, rhs.length);
                rhs.push(value);
                solution.push(x);
                pivots.push(column);
            }
        }
        assert.equal(rhs.length, n);
        assert.ok(entries.some(row => row[2] === 0));
        const { x, columns } = await solveOrderedQr(module, { entries: entries.reverse(), rhs });
        assert.deepEqual(columns, pivots);
        assert.equal(x.length, n);
        x.forEach((value, i) => assert.ok(value === solution[i], `scene ${scene}, step ${step}, component ${i}`));
        const residual = rhs.slice(), scale = Array(n).fill(1);
        for (const [i, j, value] of entries) {
            residual[i] -= value * x[j];
            scale[i] += Math.abs(value * x[j]);
        }
        residual.forEach((r, i) => assert.ok(Math.abs(r) < 2e-8 * scale[i]));
    }
}
assert.equal(cursor, rows.length);

const entries = [[0, 0, 1], [0, 0, 1], [1, 1, 4]];
const rhs = new Float64Array([6, 8]);
for (const keepZero of [false, true]) {
    const a = keepZero ? [[1, 0, 0], ...entries] : entries;
    const { x, columns } = await solveOrderedQr(module, { entries: a, rhs });
    assert.deepEqual(columns, keepZero ? [1, 0] : [0, 1]);
    assert.deepEqual(x, new Float64Array([3, 2]));
}
const unit = Array.from({ length: 128 }, (_, i) => [i, i, 1]);
const full = new Float64Array(128).fill(2);
assert.deepEqual((await solveOrderedQr(module, { entries: unit, rhs: full })).x, full);
for (const input of [
    {}, { rhs: [], entries: [] }, { entries: unit, rhs: Array(129).fill(0) },
    { rhs, entries: Array(65537).fill([0, 0, 1]) }, { entries, rhs: [1, NaN] },
    { rhs, entries: [[0, 0, 1]] }, { rhs, entries: [[0, 0, 1], [1, 1, 1e-20]] },
    ...[[0, 2, 1], [.25, 1, 1], [0, 0, Infinity], [0, 0], [0, 0, -2]].map(entry =>
        ({ entries: [...entries, entry], rhs })),
]) {
    await assert.rejects(solveOrderedQr(module, input), RangeError);
}

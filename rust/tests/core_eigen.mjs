import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { symmetricEigen } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("core-eigen.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n");
assert.equal(rows.length, 12);
const solve = matrix => symmetricEigen(module, matrix);
for (const line of rows) {
    const data = line.split(",").map(Number);
    const a = [0, 3, 6].map(i => data.slice(i, i + 3));
    const scale = Math.max(Number.MIN_VALUE, ...a.flat().map(Math.abs));
    const { values, vectors: v } = await solve(a);
    assert.equal(values.length, 3);
    assert.ok(values[0] <= values[1] && values[1] <= values[2]);
    for (let i = 0; i < 3; ++i) {
        assert.ok(Math.abs((values[i] - data[9 + i]) / scale) < 1e-13);
        for (let j = 0; j < 3; ++j) {
            const dot = v.reduce((s, r) => s + r[i] * r[j], 0);
            assert.ok(Math.abs(dot - Number(i === j)) < 1e-14);
            const av = v.reduce((s, r, k) => s + a[j][k] * r[i], 0);
            assert.ok(Math.abs((av - values[i] * v[j][i]) / scale) < 1e-14);
            // Allow arbitrary bases within a cluster of equal eigenvalues.
            const gap = (data[9 + i] - data[9 + j]) / scale;
            const overlap = v.reduce((s, r, k) => s + r[i] * data[12 + 3 * k + j], 0);
            assert.ok(Math.abs(gap * overlap) < 1e-13);
        }
    }
}
await assert.rejects(solve([[1, 2], [2, 3]]));
await assert.rejects(solve([[1, 0, 0], [0, NaN, 0], [0, 0, 1]]));
await assert.rejects(solve([[1, 0, 0], [0, 1, 2], [0, 0, 1]]));
await assert.rejects(solve(Array(3).fill(Array(3).fill(Number.MAX_VALUE))));

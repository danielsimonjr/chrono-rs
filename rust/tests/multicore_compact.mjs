import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMulticoreCompact } from "../web/chrono.mjs";
const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const api = await createMulticoreCompact(module);
const csv = await readFile(new URL("multicore-compact.csv", import.meta.url), "utf8");
const rows = csv.trimEnd().split("\n").map(r => r.split(",").map(Number));
assert.equal(rows.length, 12);
for (const row of rows) {
    const a = row.slice(0, 3), b = row.slice(3, 6), s = row.slice(6, 7), bounds = row.slice(7, 13);
    const u = row.slice(13, 16), v = row.slice(17, 20), q = row.slice(0, 4), x = row.slice(4, 7);
    const m = row.slice(10, 16), n = row.slice(16, 19), shift = row.slice(19, 20);
    let col = row.length === 71 ? 26 : 20;
    for (const [name, width, left, right] of row.length === 71 ? [
        ["subtractInt3", 3, a, b], ["subtractIntScalar", 3, a, s], ["addInt3", 3, a, b],
        ["addIntScalar", 3, a, s], ["clampInt3", 3, a, bounds], ["maxInt3", 3, a, b], ["minInt3", 3, a, b],
        ["toUint3", 3, row.slice(20, 23)], ["sortUint4", 4, row.slice(13, 17)], ["sortUint3", 3, u],
        ["subtractUint3", 3, u, v], ["lessUint3", 1, u, v], ["greaterUint3", 1, u, v],
        ["equalUint3", 1, u, v], ["nearestPow", 1, [u[0]]],
    ] : [
        ["quaternionMatrix", 9, q], ["diagonalVector", 3, row.slice(7, 10), x],
        ["shift33", 6, m, shift], ["shift22", 3, n, shift], ["cofactor22", 3, n], ["largestColumn22", 2, n],
        ["cofactor33", 6, m], ["largestColumn33", 3, m], ["normalizeQuaternion", 4, q], ["absRotate", 3, q, x],
    ]) {
        assert.deepEqual([...api[name](left, right)], row.slice(col, col + width), name);
        col += width;
    }
    if (row.length === 71) {
        assert.deepEqual([...api.expand(a, row.slice(23, 26))], row.slice(col + 1, col + 1 + row[col]));
        col += 7;
    }
    assert.equal(col, row.length);
}
assert.deepEqual([...api.nearestPow(new Uint32Array([0, 3, 4294967295]))], [1, 4, 0]);
assert.throws(() => api.addIntScalar([2147483647, 1, 2], [1]), RangeError);
assert.throws(() => api.sortUint3([0, -1, 2]), RangeError);
assert.throws(() => api.expand([1, 2], [65536, 1]), RangeError);
assert.throws(() => api.expand([3], [1.5]), RangeError);
assert.throws(() => api.shift33([0, 1], [1]), RangeError);
const { exports: raw } = await WebAssembly.instantiate(module);
assert.equal(raw.multicore_compact(26, 0), -1);
assert.equal(raw.multicore_compact(0, -1), -1);

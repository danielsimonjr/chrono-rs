// Replays src/tests/rust/multicore-constraint-utils.sh through
// createConstraintMatrix and multicoreRollingJacobian (the native replay is
// multicore_constraint_utils.rs).
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createConstraintMatrix, multicoreRollingJacobian } from "../web/chrono.mjs";
import { compare, rows as parse } from "./common/multicore_replay.mjs";

const wasm = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = parse(await readFile(new URL("multicore-constraint-utils.csv", import.meta.url), "utf8"));
assert.equal(rows.length, 13);
// Largest difference of a direction component.
const TOL = 1e-15;
const matrix = await createConstraintMatrix(wasm, 12, 18);
// One call per op code of the fixture; the first four take one value or none.
const call = (m, op, row, col, a, b) => [
    () => m.appendRow6(row, col, a[0]), () => m.appendRow3(row, col, a[0]), () => m.setRow6(row, col, a, b), () => m.setRow3(row, col, a),
    () => m.appendRow6Weak(row, col, a[0]), () => m.appendRow3Weak(row, col, a[0]), () => m.setRow3Weak(row, col, a),
    () => m.setCol3(row, col, a), () => m.setCol6(row, col, a, b)][op]();
let worst = 0;
for (const r of rows) {
    if (r[0] === 0) {
        call(matrix, r[1], r[2], r[3], r.slice(4, 7), r.slice(7, 10));
        assert.deepEqual(matrix.entries().flat(), r.slice(10));
    } else {
        const got = await multicoreRollingJacobian(wasm, r.slice(1, 5), [5, 8, 11].map(k => r.slice(k, k + 3)));
        worst = Math.max(worst, compare(got.flat(), r.slice(14), TOL, "rolling"));
    }
}
// Refused entries leave the matrix.
const before = matrix.entries();
const a = [1, 2, 3];
for (let op = 0; op < 9; ++op) {
    for (const [row, col] of [[12, 0], [11, 17], [2 ** 32 - 1, 0], [-1, 0], [0, .5]]) {
        if (op >= 7 && row === 11 && col === 17) continue;
        assert.throws(() => call(matrix, op, row, col, a, a), RangeError, `op ${op} at ${row} ${col}`);
    }
    assert.throws(() => call(matrix, op, 11, 0, [NaN, 1, 1], a), RangeError);
}
assert.throws(() => matrix.appendRow3(0, 0, 1), RangeError);
assert.throws(() => matrix.setCol3(10, 17, a), RangeError);
assert.deepEqual(matrix.entries(), before);
assert.deepEqual((await createConstraintMatrix(wasm, 3, 3)).entries(), []);
await assert.rejects(createConstraintMatrix(wasm, -1, 3), RangeError);
await assert.rejects(multicoreRollingJacobian(wasm, [1, 0, 0], [a, a, a]), RangeError);
await assert.rejects(multicoreRollingJacobian(wasm, [NaN, 0, 0, 0], [a, a, a]), RangeError);
// 65536 entries are the most of one matrix.
const { exports: raw } = await WebAssembly.instantiate(wasm);
assert.equal(raw.multicore_matrix_entries(), -1);
raw.multicore_matrix_create(0xffffffff, 0xffffffff);
const offset = raw.mesh_values(6) >>> 0;
new Float64Array(raw.memory.buffer, offset, 6).fill(1);
for (let i = 0; i < 10922; ++i) assert.equal(raw.multicore_matrix_write(2, i, 0), 1);
assert.equal(raw.multicore_matrix_write(3, 10922, 0), 1);
assert.equal(raw.multicore_matrix_write(3, 10922, 3), 0);
assert.equal(raw.multicore_matrix_write(9, 0, 0), 0);
assert.equal(raw.multicore_matrix_entries(), 3 * 65535);
console.log(`multicore constraint utils: ${rows.length} rows, largest error ${worst}`);

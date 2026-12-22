// ChPolarDecomposition replayed through WebAssembly from fea-polar.csv.
// Entries relative to the largest entry of their matrix: |a - b| <= 4 eps max|B|.
const TOLERANCE = 4 * Number.EPSILON;
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createPolarDecomposition } from "../web/chrono.mjs";

const { decompose } = await createPolarDecomposition(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("fea-polar.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 45);
let compared = 0, worst = 0;
const rowsOf = v => [0, 1, 2].map(i => v.slice(3 * i, 3 * i + 3));
for (const row of rows) {
    assert.equal(row.length, 30);
    const [entry, tolerance] = row, det = row[29], m = rowsOf(row.slice(2, 11));
    if (det === 0) assert.throws(() => decompose(m));
    const p = decompose(m, { tolerance, compiledQuirks: entry === 0 || det === 0 });
    for (const [actual, expected] of [[p.q.flat(), row.slice(11, 20)], [p.s.flat(), row.slice(20, 29)]]) {
        const scale = Math.max(Number.MIN_VALUE, ...expected.map(Math.abs));
        actual.forEach((a, i) => {
            const error = Math.abs(a - expected[i]) / scale;
            compared += 1;
            worst = Math.max(worst, error);
            assert.ok(error <= TOLERANCE, `${row}: ${a} vs ${expected[i]}`);
        });
    }
    const error = Math.abs(p.det - det) / Math.max(Math.abs(det), Number.MIN_VALUE);
    compared += 1;
    worst = Math.max(worst, error);
    assert.ok(error <= TOLERANCE, `det ${p.det} vs ${det}`);
}
const eye = [[1, 0, 0], [0, 1, 0], [0, 0, 1]];
assert.throws(() => decompose(eye, { tolerance: 0 }));
assert.throws(() => decompose(eye, { tolerance: NaN }));
assert.throws(() => decompose([[1, 0, 0], [0, NaN, 0], [0, 0, 1]]));
assert.throws(() => decompose([[1, 0], [0, 1]]));
assert.deepEqual(decompose(eye).q, eye);
{
    // A raw input of the wrong length is rejected before it is copied: one
    // call must not grow the memory by the size of a large input.
    const { exports: wasm } = await WebAssembly.instantiate(await WebAssembly.compile(await readFile(
        process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm")));
    assert.notEqual(wasm.input_buffer(64 << 20), 0);
    const before = wasm.memory.buffer.byteLength;
    assert.equal(wasm.fea_polar_decomposition(1e-6, false), 0);
    assert.ok(wasm.memory.buffer.byteLength - before < 1 << 20, `${wasm.memory.buffer.byteLength - before} bytes`);
}
console.log(`polar: ${compared} values compared through WebAssembly, largest scaled error ${worst.toExponential(2)}`);

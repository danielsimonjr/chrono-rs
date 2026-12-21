// ChMatrix and Eigen extension replay. Optional output directory for C++ re-read.
import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { join } from "node:path";
import { createDenseMatrices, createSparsity } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const m = await createDenseMatrices(source);
const read = name => readFile(new URL(name, import.meta.url), "utf8");
const r = (await read("core-matrix.csv")).trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(r.length, 13);
const a = { rows: 3, columns: 4, data: Float64Array.from(r[0]) };
assert.deepEqual(m.fromColumnMajor(3, 4, r[1]), a);
assert.deepEqual([...m.toColumnMajor(a)], r[1]);
const b = m.fillDiagonal(a, -.5);
assert.deepEqual([...b.data], r[2]);
assert.deepEqual([...a.data], r[0]);
assert.deepEqual([...m.addScalar(a, 2.25).data], r[3]);
assert.deepEqual(r[3], r[4]);
const norms = [
    m.rmsNorm(a), m.rmsNorm({ rows: 1, columns: 5, data: r[5] }),
    m.wrmsNorm(r[5], r[6]), m.wrmsNorm(Float64Array.from(r[5]), r[6]),
    m.rmsNorm({ rows: 0, columns: 1, data: [] }), m.wrmsNorm([], []),
];
norms.forEach((v, i) => assert.ok(Math.abs(v - r[7][i]) < 1e-14));
assert.deepEqual([...m.sliceVector(r[5], Uint32Array.from(r[8]))], r[9]);
assert.equal(m.sliceVector([], []).length, 0);
const six = m.fillDiagonal({ rows: 6, columns: 6, data: new Float64Array(36) }, .75);
assert.deepEqual([...m.addScalar(six, .125).data], r[10]);
assert.deepEqual([...m.fromUniform(3, 4, -2, 3, r[11]).data], r[12]);

for (const order of ["row", "column"]) {
    const json = await read("core-matrix-" + order + ".json");
    assert.deepEqual(m.fromJson(json, order), a);
    const saved = m.toJson(a, order);
    assert.deepEqual(m.fromJson(saved, order), a);
    if (process.argv[3]) await writeFile(join(process.argv[3], "core-matrix-" + order + ".json"), saved);
    for (const [rows, columns] of [[0, 0], [0, 5], [2, 0]]) {
        const empty = { rows, columns, data: new Float64Array(0) };
        assert.deepEqual(m.fromJson(m.toJson(empty, order), order), empty);
        assert.equal(m.streamOut(empty), "\n".repeat(rows));
    }
}

const entries = [];
for (const [row, col] of [[1, 2], [2, 1]]) {
    for (let i = row; i < row + 3; i++) for (let j = col; j < col + 4; j++) entries.push([i, j]);
}
async function assemble() {
    const sparse = await createSparsity(source, 6, 7, entries);
    sparse.pasteMatrix(a, 1, 2);
    sparse.pasteMatrix(b, 2, 1, false);
    sparse.pasteMatrix({ rows: 2, columns: 2, data: [-2, 0, 1.5, -3] }, 1, 2);
    return sparse;
}
const sparse = await assemble();
assert.equal(sparse.compressed().values.length, 18);
entries.push([5, 6]);
const z = await assemble();
let text = m.streamOut(a, 17) + sparse.streamOut() + sparse.streamOut(true) + z.streamOut();
const varied = { rows: 1, columns: 6, data: [999999.5, 0.00009999999998, -0, 1.25e-12, -8.372913e25, 12.345678901234567] };
const triplets = await createSparsity(source, 1, 6, varied.data.map((_, j) => [0,j]));
triplets.pasteMatrix(varied, 0, 0);
for (const digits of [6, 1, 8, 17]) text += m.streamOut(varied, digits) + triplets.streamOut(true, digits);
assert.equal(text, await read("core-matrix-stream.txt"));
assert.equal(m.streamOut(varied), m.streamOut(varied, 6));
assert.equal(triplets.streamOut(true), triplets.streamOut(true, 6));
assert.throws(() => m.streamOut(varied, 18), RangeError);
assert.throws(() => triplets.streamOut(false, 2.5), RangeError);

const before = sparse.compressed();
const saved = m.toJson(a);
for (const invalid of [
    () => m.fromJson(saved.replace('"rows":3', '"rows":3.0')),
    () => m.fromJson(saved.replace('"columns":4', '"columns":5')),
    () => m.fromJson(saved.replace('tagE":1', 'tagE":2')),
    () => m.fromJson(saved.replace('"rows":3', '"rows":3,"rows":3')),
    () => m.fromJson(saved, "unknown"), () => m.fromJson("{}"),
    () => m.rmsNorm({ ...a, rows: 2 ** 32 + 3 }),
    () => m.fromColumnMajor(262145, 0, []),
    () => m.fromUniform(1, 1, 0, 1, [1.01]), () => m.addScalar(a, Infinity),
    () => m.wrmsNorm([1], []), () => m.wrmsNorm([Number.MAX_VALUE], [2]),
    () => m.sliceVector([0], [1]), () => m.sliceVector([1, 2], [.5]),
    () => sparse.pasteMatrix(a, 2, 2), () => sparse.pasteMatrix(a, 1, 2, 0),
    () => sparse.pasteMatrix(a, 2 ** 32 + 1, 2), () => sparse.streamOut(1),
]) assert.throws(invalid, RangeError);
assert.deepEqual(sparse.compressed(), before);

// Bad shape, order or packet length cannot consume a valid matrix buffer.
const { exports: wasm } = await WebAssembly.instantiate(source);
const start = wasm.mesh_values(a.data.length);
new Float64Array(wasm.memory.buffer, start, a.data.length).set(a.data);
for (const args of [[0, 0xffffffff, 0xffffffff], [1, 3, 5], [4, 3, 4], [99, 3, 4]]) {
    assert.equal(wasm.dense_matrix_op(...args), 0);
}
assert.equal(wasm.dense_matrix_save(3, 4, 2), 0);
assert.deepEqual(new Float64Array(wasm.memory.buffer, start, a.data.length), a.data);
assert.equal(wasm.dense_matrix_op(1, 3, 4), 14);

import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { join } from "node:path";
import { createSparsity, createSparseMatrix } from "../web/chrono.mjs";

const [, , wasm, output, input] = process.argv;
const module = await WebAssembly.compile(await readFile(
    wasm ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const read = file => readFile(input ? join(input, file) : new URL(file, import.meta.url), "utf8");
const expected = (await read(input ? "cpp.csv" : "core-sparse-archive.csv"))
    .trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(expected.length, 8);
const cases = [];
for (const [id, reference] of expected.entries()) {
    const complex = id % 2 === 1;
    const file = `core-sparse-${id}.json`;
    const m = await createSparseMatrix(module, { json: await read(file), complex });
    assert.equal(m.complex, complex);
    const entries = m.entries();
    const offsets = Array(1 + (complex ? m.columns : m.rows)).fill(0);
    const indices = [], values = [];
    for (const [r,c,re,im=0] of entries) {
        offsets[1 + (complex ? c : r)]++;
        indices.push(complex ? r : c);
        values.push(re, im);
    }
    for (let i = 1; i < offsets.length; ++i) offsets[i] += offsets[i - 1];
    assert.deepEqual([id, Number(complex), m.rows, m.columns, entries.length, ...offsets,
        ...indices, ...values], reference);
    const json = m.archive();
    const copy = await createSparseMatrix(module, { json, complex });
    assert.deepEqual(copy.entries(), entries);
    assert.deepEqual(JSON.parse(json), JSON.parse(await read(file)));
    if (output) await writeFile(join(output, file), json);
    cases.push({ entries, offsets, indices, values: values.filter((_,i) => i % 2 === 0) });
}

const real = await createSparseMatrix(module, { rows: 4, columns: 5 });
const writes = [[3,1,-2],[3,1,2,false],[0,4,-12],[3,4,0],[2,0,7],[2,0,-3],[2,0,0.25,false]];
const learned = await createSparsity(module, 4, 5, writes.map(([r,c]) => [r,c]));
for (const args of writes) {
    real.setElement(...args);
    learned.setElement(...args);
}
for (const id of [2,4]) {
    assert.deepEqual(real.entries(), cases[id].entries);
    const compressed = learned.compressed();
    for (const key of ["offsets","indices","values"]) {
        assert.deepEqual([...compressed[key]], cases[id][key]);
    }
    real.clear();
    learned.clear();
}
const complex = await createSparseMatrix(module, { rows: 5, columns: 4, complex: true });
for (const [r,c,re,im] of [[0,3,-4,3],[4,1,1,2],[4,1,-1,-2],[2,1,0,-0.125],[3,0,1.25,0]]) {
    complex.setElement(r,c,[re,im],false);
}
assert.deepEqual(complex.entries(), cases[3].entries);
complex.clear();
assert.deepEqual(complex.entries(), cases[5].entries);
complex.setElement(0,0,[2, Number.MAX_VALUE]);
const name = 'a"🛠\n';
const json = complex.archive(name);
assert.equal((await createSparseMatrix(module, { json, name, complex: true })).archive(), json);
for (const args of [[0,0,[1,Number.MAX_VALUE],false],[0,1,2],[0,1,[1,NaN]],
    [2**32,0,[1,1]],[0,4,[0,0]],[0,0,[0,0],2]]) {
    assert.throws(() => complex.setElement(...args), RangeError);
    assert.equal(complex.archive(name), json);
}
for (const key of ["", "\0", "🛠".repeat(65), "\ud800"]) {
    assert.throws(() => real.archive(key), RangeError);
}
assert.throws(() => real.setElement(0,0,[1,0]), RangeError);
const valid = real.archive();
for (const options of [
    { json: valid, complex: true }, { json: valid, name: "absent" },
    { json: valid, columns: 4 }, { json: valid + "[]" },
    { json: valid.replace('"reserve_sizes":[1', '"reserve_sizes":[2') },
    { json: valid.replace('"rows":4', '"rows":4.00000000000000001') },
    { json: valid.replace('"cols":5', '"rows":5') },
    { rows: 1, columns: 2**32 + 1 }, { rows: 0, columns: 2 },
    { rows: 1, columns: 1, complex: 1 }
]) {
    await assert.rejects(createSparseMatrix(module, options), RangeError);
}

const emptySystem = { rows: 0, cols: 0, reserve_sizes: [], rowIndex: [], colIndex: [], values: [] };
const jsonEmpty = JSON.stringify({ myMat: emptySystem });
const system = await createSparseMatrix(module, { json: jsonEmpty });
assert.deepEqual([system.rows, system.columns, system.entries()], [0, 0, []]);
assert.equal(system.archive(), jsonEmpty);
await assert.rejects(createSparseMatrix(module, { json: jsonEmpty, complex: true }));
for (const change of [{ rows: 1 }, { reserve_sizes: [0] }, { values: [1] },
    { rowIndex: [0], colIndex: [0], values: [1] }]) {
    await assert.rejects(createSparseMatrix(module, { json: JSON.stringify({ myMat: { ...emptySystem, ...change } }) }));
}

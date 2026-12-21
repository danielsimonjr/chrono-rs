import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSparsity } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("core-sparsity.csv", import.meta.url), "utf8");
const expected = csv.trim().split("\n").map(line => line.split(",").map(Number));
const cases = [
    [4, 5, [[2,4,2.5],[0,3,-2],[0,0,4],[2,1,0],[0,3,2],[3,0,1]]],
    [3, 3, [[2,2,8],[2,1,-8],[1,2,-8],[1,1,8],[1,1,4],[1,0,-4],[0,1,-4],[0,0,4],[0,0,2]]]
];
for (const [id, [rows, cols, entries]] of cases.entries()) {
    const matrix = await createSparsity(module, rows, cols, entries.map(([r,c]) => [r,c]));
    const x = Array.from({length: cols}, (_, i) => i + 1);
    for (let pass = 0; pass < 3; pass++) {
        matrix.assemble(entries.map(([, , value]) => value * (1 + pass)), pass === 2);
        const {offsets, indices, values} = matrix.compressed();
        assert.deepEqual([id, pass, rows, cols, indices.length, ...offsets, ...indices, ...values,
            ...matrix.multiply(x)], expected.shift());
    }
    const saved = matrix.compressed();
    assert.throws(() => matrix.setElement(0, 2, 1));
    assert.throws(() => matrix.setElement(2 ** 32, 0, 1));
    assert.throws(() => matrix.assemble([1]));
    assert.throws(() => matrix.assemble(entries.map(() => Number.MAX_VALUE)));
    assert.deepEqual(matrix.compressed(), saved);
    matrix.clear();
    matrix.setElement(0, 0, 4);
    matrix.setElement(0, 0, -1, false);
    assert.equal(matrix.multiply(x)[0], 3);
    assert.notEqual(saved.values[0], 3);
    assert.deepEqual(matrix.compressed().indices, saved.indices);
}
assert.equal(expected.length, 0);
const empty = await createSparsity(module, 2, 1, []);
empty.assemble([]);
assert.deepEqual([...empty.compressed().offsets], [0,0,0]);
assert.deepEqual([...empty.multiply([1])], [0,0]);
for (const entries of [[[0,1]], [[0,-1]], [[0,0.5]], [[0,0,1]]]) {
    await assert.rejects(createSparsity(module, 1, 1, entries));
}

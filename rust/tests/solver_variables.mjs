import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { join } from "node:path";
import { createSparseMatrix, createVariables } from "../web/chrono.mjs";

const [, , wasm, output, input] = process.argv;
const module = await WebAssembly.compile(await readFile(
    wasm ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const read = file => readFile(input ? join(input, file) : new URL(file, import.meta.url), "utf8");
const rows = (await read(input ? "cpp.csv" : "solver-variables.csv"))
    .trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 6);
const sequence = (length, fn) => Array.from({ length }, (_,i) => fn(i));
for (const [id, expected] of rows.entries()) {
    const n = [1,1,3,4,2,3][id], offset = [0,0,2,3,1,2][id];
    const scale = [1,1,-1.25,2.25,0,0][id], diagonal = id % 2 === 1;
    const source = await createVariables(module, { dof: n, diagonal });
    assert.equal(source.offset(), 0);
    assert.ok(source.active() && !source.disabled());
    assert.deepEqual([...source.state()], Array(n).fill(0));
    assert.deepEqual([...source.force()], Array(n).fill(0));
    assert.deepEqual([...source.inverseTimes(Array(n).fill(1))], Array(n).fill(1));
    if (id === 2) {
        source.setMass([4,1,0,1,3,-1,0,-1,2]);
        assert.deepEqual([...source.inverseTimes([1,2,3])], [1,2,3]);
        source.setInverseMass([5,-2,-1,-2,8,4,-1,4,11].map(x => x/18));
    } else if (id === 3) {
        source.setMass([0.5,2,4,7]);
    } else if (id === 4) {
        source.setMass([2,3,4,-1]);
        source.setInverseMass([-2,5,0.5,1]);
    } else if (id === 5) {
        source.setMass([2,5,6]);
    }
    source.setState(sequence(n, i => 0.25 * (1+i)));
    source.setForce(sequence(n, i => 1.5 - i));
    source.setOffset(offset);
    source.setDisabled(id === 2 || id === 5);
    const v = await source.clone();
    assert.equal(v.metadataJSON(), source.metadataJSON());
    assert.deepEqual(v.inverseMass(), source.inverseMass());
    source.setForce(Array(n).fill(0));
    source.setMass(Array(v.mass().length).fill(0));
    v.setOffset(10);
    v.setDisabled(!v.disabled());
    const file = `solver-variables-${id}.json`;
    const metadata = await read(file);
    v.readMetadata(metadata);
    assert.deepEqual(JSON.parse(v.metadataJSON()), JSON.parse(metadata));
    if (output) await writeFile(join(output, file), v.metadataJSON());

    const size = n + offset + 2;
    const x = sequence(size, i => i-1.25), y = sequence(size, i => 2.5-2*i);
    const mat = await createSparseMatrix(module, { rows: size + 1, columns: size + 3 });
    mat.setElement(0, 1, 8);
    mat.setElement(offset+1, offset+3, 99);
    mat.setElement(offset+1, offset+4, -8);
    v.pasteMassInto(mat, 1, 3, scale);
    const entries = mat.entries();
    const record = [id, Number(v.diagonal), v.dof, Number(v.disabled()), Number(v.active()),
        v.offset(), scale, ...v.state(), ...v.force(), ...v.inverseTimes(v.force()),
        ...v.addMassTimes(v.force(), v.state()), ...v.addMassTimesInto(y,x,scale),
        ...v.addMassDiagonalInto(y,scale), entries.length, ...entries.flat()];
    assert.equal(record.length, expected.length);
    record.forEach((a,i) => assert.ok(Math.abs(a-expected[i]) < 1e-14,
        `case ${id} field ${i}: ${a} != ${expected[i]}`));
}

for (const options of [{dof: 0}, {dof: 1025}, {diagonal: 0}, {dof: 250001, diagonal: true}]) {
    await assert.rejects(createVariables(module, options), RangeError);
}
const v = await createVariables(module, { dof: 2, diagonal: true });
assert.equal(v.inverseMass(), null);
v.setMass([0.5,2]);
const mat = await createSparseMatrix(module, { rows: 2, columns: 2 });
mat.setElement(0, 0, 1);
const saved = v.metadataJSON();
for (const invalid of [
    () => v.readMetadata(saved.replace('"ndof":2','"ndof":2.0000000000000001')),
    () => v.readMetadata(saved.replace('"offset":0','"offset":4294967296')),
    () => v.readMetadata(saved.replace('E":0','E":1')),
    () => v.readMetadata(saved.replace('false','0')),
    () => v.setOffset(2**32), () => v.setDisabled(0),
    () => v.setState([0]), () => v.setForce([0,Infinity]), () => v.setMass([1,NaN]),
    () => v.setInverseMass([1,1]), () => v.addMassTimes([1],[1,2]),
    () => v.addMassTimesInto([1,2],[1,1],Number.MAX_VALUE),
    () => v.addMassDiagonalInto([1,2],NaN), () => v.pasteMassInto(mat,0,0,Number.MAX_VALUE),
    () => v.pasteMassInto(mat,1,0,1), () => v.pasteMassInto({},0,0,1)
]) {
    assert.throws(invalid, RangeError);
}
assert.equal(v.metadataJSON(), saved);
assert.deepEqual([...v.mass()], [0.5,2]);
assert.deepEqual(mat.entries(), [[0,0,1]]);
v.setOffset(0xffffffff);
assert.equal(v.offset(), 0xffffffff);
assert.throws(() => v.addMassDiagonalInto([0,0], 1), RangeError);
v.setMass([0,2]);
assert.throws(() => v.inverseTimes([1,1]), RangeError);

const dense = await createVariables(module, { dof: 317 });
const tiny = await createSparseMatrix(module, { rows: 317, columns: 317 });
assert.throws(() => dense.pasteMassInto(tiny,0,0,1), RangeError); // over 100,000 stored slots
assert.deepEqual(tiny.entries(), []);

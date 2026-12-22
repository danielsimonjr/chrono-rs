import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import {
    createConnectedMeshBuilder, parseConnectedObj, writeConnectedObj, writeMeshArchive
} from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const reference = await readFile(new URL("connected-wavefront.obj.txt", import.meta.url), "utf8");
const rows = (await readFile(new URL("connected-wavefront.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 6);

function check(step, {mesh, normals, normalIndices}) {
    const {positions, indices} = mesh;
    assert.deepEqual([step, positions.length/3, normals.length/3, indices.length/3, normalIndices.length/3,
        ...positions, ...normals, ...indices, ...normalIndices], rows[step]);
}

const builder = await createConnectedMeshBuilder(source);
function empty(step) {
    const {vertices, normals, faces} = builder.counts();
    assert.deepEqual([step, vertices, normals, faces, 0], rows[step]);
    assert.throws(() => builder.build());
}
empty(0);
for (const [i, p] of [[-0,0,0], [1/3,0,0], [1,1,0], [0,1,0], [1.23e-7,-2.5e8,999999.5]].entries()) {
    assert.equal(builder.addVertex(p), i);
}
for (const [i, n] of [[0,0,2], [0,-0.0001,1], [-1.234567,0,1]].entries()) {
    assert.equal(builder.addNormal(n), i);
}
assert.equal(builder.addFace([0,1,2], [2,0,1]), 0);
assert.equal(builder.addFace([0,2,3], [0,2,0]), 1);
const a = builder.build();
check(1, a);
builder.clear();
empty(2);
assert.equal(builder.addTriangle([0,0,1, 1,0,1, 0,1,1]), 0);
assert.equal(builder.addTriangle([0,1,1, 1,0,1, 1,1,1]), 1);
const b = builder.build();
check(3, b);
builder.clear();
for (const p of [[1,2,3], [2,2,3], [2,3,3]]) builder.addVertex(p);
builder.addNormal([0,0,1]);
builder.addNormal([0.00009999995,0,0.999999]);
builder.addFace([2,0,1], [1,0,1]);
const c = builder.build();
check(4, c);
const text = await writeConnectedObj(source, [a,b,c]);
assert.equal(text, reference);
if (process.argv[3]) await writeFile(process.argv[3], text);
const reloaded = await parseConnectedObj(source, text);
check(5, reloaded);
assert.equal(await writeConnectedObj(source, [reloaded]), text);
assert.equal(JSON.parse(await writeMeshArchive(source, a)).mesh.ChGeometry__Type, "TRIANGLEMESH_CONNECTED");

assert.throws(() => builder.addFace([0,1,3]));
assert.throws(() => builder.addFace([0,1,2], [0,2,0]));
assert.throws(() => builder.addFace([0,1,1.5]));
assert.throws(() => builder.addNormal([NaN,0,1]));
assert.throws(() => builder.addTriangle(Array(9).fill(Infinity)));
check(4, builder.build());
builder.addFace([0,0,1]);
assert.throws(() => builder.build());
await assert.rejects(writeConnectedObj(source, []));
await assert.rejects(writeConnectedObj(source, [{...c, normalIndices:[0,1,2]}]));
const implicit = {...c, normalIndices:[], normals:[0,0,1, 0,0,1, 0,0,1]};
assert.ok((await writeConnectedObj(source, [implicit])).endsWith("f 3//3 1//1 2//2\n"));
assert.ok((await writeConnectedObj(source, [{...c, normalIndices:[-1,0,1]}])).endsWith("f 3 1//1 2//2\n"));
console.log("Incremental connected meshes, exact C++ Wavefront text and re-import matched.");

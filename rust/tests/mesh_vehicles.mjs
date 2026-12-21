import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { inspectConnectedObj, parseConnectedObj } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(process.argv[2] ??
    "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const lines = async name => (await readFile(new URL(name, import.meta.url), "utf8")).trim().split("\n");
const paths = await lines("mesh-vehicles.txt");
const rows = await lines("mesh-vehicles.csv");
assert.equal(paths.length, 23);
assert.equal(rows.length, paths.length);

function checksum(values) {
    const word = new DataView(new ArrayBuffer(8));
    let hash = 2166136261;
    for (const value of values) {
        word.setFloat64(0, value === 0 ? 0 : value, true);
        for (let i = 0; i < 8; ++i) hash = Math.imul(hash ^ word.getUint8(i), 16777619);
    }
    return hash >>> 0;
}

let total = 0, rejected = 0;
for (const [i, path] of paths.entries()) {
    const bytes = await readFile(new URL("../../" + path, import.meta.url));
    const report = await inspectConnectedObj(source, bytes, {loadUV: true});
    const {positions, indices, normals, normalIndices, uv, uvIndices, degenerateFaces} = report;
    assert.deepEqual([
        positions.length/3, indices.length/3, normals.length/3, uv.length/2, degenerateFaces.length,
        ...[positions, indices, normals, normalIndices, uv, uvIndices].map(checksum),
    ], rows[i].split(",").map(Number), path);
    total += indices.length/3;
    const strict = parseConnectedObj(source, bytes, {loadUV: true});
    if (degenerateFaces.length) {
        await assert.rejects(strict);
        rejected++;
    } else {
        assert.deepEqual(Array.from((await strict).mesh.indices), Array.from(indices));
    }
}
assert.equal(total, 41433);
assert.equal(rejected, 5);
const points = "v 0 0 0\nv 1 1 0\nv 0 1 0\nv 1 0 0\n";
const report = await inspectConnectedObj(source, points + "f 1 2 3 4\nf 1 1 4\n");
assert.deepEqual([...report.crossingLines], [5]);
assert.deepEqual([...report.degenerateFaces], [2]);
assert.equal(report.incompleteLines.length, 0);
await assert.rejects(inspectConnectedObj(source, points + "f 1 2 5"));
await assert.rejects(inspectConnectedObj(source, points + "f 1/1 2 3"));
console.log("Matched 41,433 C++ triangles across 23 raw vehicle assets, five rejected for collision");

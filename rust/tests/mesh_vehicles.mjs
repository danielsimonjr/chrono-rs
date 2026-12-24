import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem, inspectConnectedObj, parseChronoObjSurface, parseConnectedObj } from "../web/chrono.mjs";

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
console.log("Matched 41,433 C++ triangles across 23 raw vehicle assets, five rejected by strict import");

const filtered = await lines("mesh-vehicle-surfaces.csv");
assert.equal(filtered.length,23);
const world = await createSystem(source);
let kept=0, dropped=0;
for (const [i,path] of paths.entries()) {
    const bytes = await readFile(new URL("../../"+path,import.meta.url));
    const s=await parseChronoObjSurface(source,bytes,{loadUV:true});
    const r=filtered[i].split(",").map(Number);
    assert.deepEqual([s.mesh.indices.length/3, ...[s.sourceFaces,s.degenerateFaces,s.mesh.indices,
        s.normalIndices,s.uvIndices].map(checksum)],r.slice(0,6),path);
    assert.equal(s.sourceFaces.length,r[0]);
    assert.ok(Math.abs(s.mesh.area-r[6]) < 1e-10*Math.max(1,r[6]),path);
    if (path.endsWith("hmmwv_chassis_col.obj")) assert.equal(s.incompleteLines.length,17);
    if (path.endsWith("JeepCherokee_col.obj")) assert.equal(s.crossingLines.length,2);
    world.reset([0,0,0]);
    const body=world.addBody({mesh:{...s.mesh,sweepRadius:0.001},fixed:true});
    assert.ok(body>=0);
    kept+=s.sourceFaces.length;
    dropped+=s.degenerateFaces.length;
}
assert.deepEqual([kept,dropped],[41403,30]);
const partial = "v 0 0 0\nv 1 0 0\nv 0 1 0\nvn 0 0 1\nvt 1 1\nf 1/1 1/1 2/1\nf 3//1 2/1 1\nf 1 1 1\n";
const clean = await parseChronoObjSurface(source,partial,{loadUV:true});
assert.deepEqual([...clean.degenerateFaces],[0,2]);
assert.deepEqual([...clean.sourceFaces],[1]);
assert.deepEqual([...clean.normalIndices],[0,-1,-1]);
assert.deepEqual([...clean.uvIndices],[-1,0,-1]);
await assert.rejects(parseChronoObjSurface(source,points+"f 1 1 1\n"));
await assert.rejects(parseChronoObjSurface(source,points+"f 1 1 5\n"));
console.log("Constructed 23 collision bodies from 41,403 retained C++ triangles");

// All three local edge IDs on the two joined triangles and a disconnected one.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { transformMesh, mergeMeshes, meshFromTriangles, meshFaces, splitMeshEdge, meshConnectivity,
    writeObj, writeStl, parseObj, parseStl } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const cases = (await readFile(new URL("mesh-edit.csv", import.meta.url),"utf8"))
    .trim().split("\n").map(row => row.split(",").map(Number));
const patch = { vertices: [[0,0,0],[1,0,0],[0,1,0],[1,1,0]], triangles: [[0,1,2],[1,3,2]] };
const extra = await meshFromTriangles(source,[[[-.5,1,0],[-.25,1,1],[-.5,1.5,1]]]);
assert.equal(cases.length,9);
for (const row of cases) {
    const [id,face,edge] = row;
    assert.equal(id,3*face+edge);
    const xyz = i => row.slice(i,i+3);
    const a = await transformMesh(source,patch,xyz(3),[6,9,12].map(xyz));
    const merged = await mergeMeshes(source,[a,extra]);
    const { bounds, edges } = await meshFaces(source,merged);
    assert.deepEqual(bounds,{ min: xyz(15), max: xyz(18) });
    assert.deepEqual(Array.from(edges.slice(2*id,2*id+2)),row.slice(21,23));
    const canonical = await meshFaces(source,merged,true);
    assert.deepEqual(Array.from(canonical.edges.slice(2*id,2*id+2)),row.slice(23,25));

    const list = fn => Array.from({length:7},(_,i)=>fn(i));
    const fields = [
        { kind: "scalar", data: list(i=>.25*i*i) },
        { kind: "integer", data: list(i=>2-i) },
        { kind: "flag", data: list(i=>i%3===1) },
        { kind: "vector", data: merged.positions },
    ];
    const split = await splitMeshEdge(source,merged,face,edge,fields);
    const { mesh, first, second, vertex } = split;
    assert.deepEqual(split.edge,row.slice(23,25));
    assert.equal(vertex,7);
    assert.deepEqual(first,row.slice(25,27));
    assert.deepEqual(second,row[27]<0 ? null : row.slice(27,29));
    for (let i=0; i<fields.length; ++i) {
        assert.equal(fields[i].kind,split.fields[i].kind);
        assert.deepEqual(split.fields[i].data.slice(0,fields[i].data.length),Array.from(fields[i].data));
    }
    assert.equal(split.fields[0].data.at(-1),row[29]);
    assert.equal(split.fields[1].data.at(-1),row[30]);
    assert.equal(split.fields[2].data.at(-1),Boolean(row[31]));
    assert.deepEqual(split.fields[3].data.slice(-3),xyz(32));
    assert.deepEqual(split.fields[3].data,Array.from(mesh.positions));
    const actual = [mesh.positions.length/3,mesh.indices.length/3,...mesh.positions,...mesh.indices];
    const { neighbors } = await meshConnectivity(source,mesh);
    for (let i=0; i<neighbors.length; i+=3) actual.push(i/3,...neighbors.subarray(i,i+3));
    const obj = await writeObj(source,mesh), stl = await writeStl(source,mesh);
    const bytes = new TextEncoder().encode(obj);
    actual.push(bytes.length,...bytes,stl.length,...stl);
    assert.deepEqual(actual,row.slice(35));
    const expanded = await meshFaces(source,mesh);
    for (const imported of [await parseObj(source,obj),await parseStl(source,stl)]) {
        const result = await meshFaces(source,imported);
        assert.deepEqual(result.positions,expanded.positions);
        assert.deepEqual(result.normals,expanded.normals);
    }
}
const flap = { vertices: [[0,0,0],[1,0,0],[0,1,0],[0,0,1],[0,0,-1]],
    triangles: [[0,1,2],[1,0,3],[0,1,4]] };
await assert.rejects(splitMeshEdge(source,flap,0,0),RangeError);
for (const args of [[0,-1],[2,0],[0,3],[0,0,[{ kind:"integer", data:[0,1,2,.5] }]],
    [0,0,[{kind:"flag",data:[false,true]}]],[0,0,[{kind:"scalar",data:[1,2,3,NaN]}]]]) {
    await assert.rejects(splitMeshEdge(source,patch,...args),RangeError);
}
await assert.rejects(mergeMeshes(source,[]),RangeError);
await assert.rejects(transformMesh(source,patch,[0,0,0],Array(3).fill([0,0,0])),RangeError);
await assert.rejects(meshFromTriangles(source,[]),RangeError);
const tiny = await meshFromTriangles(source,[[[1e9,0,0],[1e9+1,0,0],[1e9,1,0]]]);
await assert.rejects(writeStl(source,tiny),RangeError);
assert.deepEqual((await parseObj(source,await writeObj(source,tiny))).positions,tiny.positions);
console.log("Matched nine C++ edits and OBJ/STL byte streams");

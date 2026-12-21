// Replay each successive pass with the preceding pass's returned marks.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { refineMeshEdges, meshConnectivity } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("mesh-refine.csv", import.meta.url),"utf8"))
    .trim().split("\n").map(row => row.split(",").map(Number));
const patch = width => ({ vertices: [[0,0,0],[1,0,0],[0,1,0],[width,1,0]], triangles: [[0,1,2],[1,3,2]] });
assert.equal(rows.length,9);
let mesh, marked, fields;
for (const row of rows) {
    const [id,pass,threshold,nv,nf,nm,area,angle] = row;
    if (pass === 0) {
        mesh = patch(id === 1 ? 1 : 2);
        marked = id === 0 ? [1] : [1,4].includes(id) ? [0,1] : [0];
        fields = [{kind:"scalar",data:[0,1,4,9]}];
    }
    const metric = id === 4 ? [[2,1,0],[0,.25,0],[0,0,1]] : undefined;
    ({mesh,marked,fields} = await refineMeshEdges(source,mesh,marked,threshold,{metric,fields}));
    assert.deepEqual([mesh.positions.length,mesh.indices.length,marked.length],[3*nv,3*nf,nm]);
    assert.deepEqual([...mesh.positions,...mesh.indices,...marked,...fields[0].data],row.slice(8));
    assert.equal(mesh.area,area);
    assert.ok((await meshConnectivity(source,mesh)).edgeManifold);
    let min = Math.PI;
    for (let i=0; i<3*nf; ++i) {
        const point = n => 3*mesh.indices[i-i%3+(i+n)%3];
        const [a,b,c] = [0,1,2].map(point);
        const p = mesh.positions;
        const dx = j => p[j]-p[a], dy = j => p[j+1]-p[a+1];
        min = Math.min(min,Math.atan2(dx(b)*dy(c)-dx(c)*dy(b),dx(b)*dx(c)+dy(b)*dy(c)));
    }
    assert.ok(Math.abs(min-angle)<1e-14);
}

const input = patch(2);
const aux = [{kind:"flag",data:[false,false,true,false]},
    {kind:"integer",data:[5,6,2,7]}, {kind:"vector",data:input.vertices.flat()}];
await assert.rejects(refineMeshEdges(source,input,[0],.4,{maxSplits:1,fields:aux}));
const result = await refineMeshEdges(source,input,[0],.4,{maxSplits:2,fields:aux});
assert.deepEqual(input,patch(2));
assert.deepEqual(Array.from(result.splits),[2,3,1,2]);
assert.deepEqual(result.fields[0].data,[...aux[0].data,true,true]);
assert.deepEqual(result.fields[1].data,[...aux[1].data,7,6]);
assert.deepEqual(result.fields[2].data,Array.from(result.mesh.positions));
assert.equal((await refineMeshEdges(source,input,[1],2,{maxSplits:0})).splits.length,0);
for (const opts of [{maxSplits:-1},{maxSplits:65537},{metric:[[1,2,3]]},
    {metric:[[NaN,0,0],[0,1,0],[0,0,1]]}]) {
    await assert.rejects(refineMeshEdges(source,input,[0],1,opts));
}
await assert.rejects(refineMeshEdges(source,input,[2],1));
await assert.rejects(refineMeshEdges(source,input,[0],0));
// Projection onto X makes both radial edges tie, creating an oriented cycle.
const fan = { vertices:[[1,0,0],[1,1,0],[1,0,1],[0,0,0]], triangles:[[3,1,0],[3,2,1],[3,0,2]] };
await assert.rejects(refineMeshEdges(source,fan,[0],.5,{metric:[[1,0,0],[0,0,0],[0,0,0]]}));
console.log("Matched nine Chrono refinement passes and bounded failure cases");

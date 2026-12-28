import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { pointBounds, parseConnectedObj, mergeConnectedMeshes, transformConnectedMesh } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("mesh-channels.csv", import.meta.url),"utf8"))
    .trim().split("\n").map(row => row.split(",").map(Number));
const patch = mode => ({
    mesh:{vertices:[[0,0,0],[1,0,0],[0,1,0],[1,1,0]],triangles:[[0,1,2],[1,3,2]]},
    normals:[1,0,2,0,1,1,0,0,0], normalIndices:[0,1,0,1,2,2],
    uv:mode===2 ? [] : [0,0,1,0,0,1,1,1,...(mode===0 ? [.25,.5] : [])],
    uvIndices:mode===0 ? [0,1,2,4,3,2] : [],
    colors:mode===2 ? [] : [1,0,.125,0,1,.25,1,1,0,0,0,1],
    colorIndices:mode===0 ? [0,1,2,2,3,1] : [],
    materialIndices:[4,7],
    vertexProperties:[{name:"temperature",kind:"scalar",min:10,max:110,data:[100,90,60,50]}],
    faceProperties:[{name:"flow",kind:"vector",data:[1,2,3,4,5,6]}],
});
assert.equal(rows.length,7);
for (const row of rows) {
    const id = row[0], mode = Math.max(0,id-1)%3;
    const original = patch(mode);
    const moved = await transformConnectedMesh(source,original,[2,-1,.5],[[-1,.25,0],[0,2,.5],[1,0,1]]);
    const a = id===0 ? await mergeConnectedMeshes(source,[original]) :
        id<4 ? moved : await mergeConnectedMeshes(source,[original,moved]);
    original.vertexProperties[0].data[0] = -1;
    assert.equal(a.vertexProperties[0].data[0],100);
    assert.equal(a.vertexProperties[0].name,"temperature");
    if (id>=4) {
        // Compare the preservation extension independently of C++ Merge.
        assert.deepEqual(row.slice(9,12),[0,0,0]);
        assert.deepEqual([...a.materialIndices],[4,7,4,7]);
        assert.deepEqual([...a.vertexProperties[0].data],[100,90,60,50,100,90,60,50]);
        assert.deepEqual([...a.faceProperties[0].data],[1,2,3,4,5,6,1,2,3,4,5,6]);
        a.materialIndices = [];
        a.vertexProperties = [];
        a.faceProperties = [];
    }
    const data = [id,a.mesh.positions.length/3,a.mesh.indices.length/3,a.normals.length/3,
        a.normalIndices.length/3,a.uv.length/2,a.uvIndices.length/3,a.colors.length/3,
        a.colorIndices.length/3,a.materialIndices.length,a.vertexProperties.length,a.faceProperties.length,
        ...a.mesh.positions,...a.mesh.indices,...a.normals,...a.normalIndices,...a.uv,...a.uvIndices,
        ...a.colors,...a.colorIndices,...a.faceColors,...a.materialIndices];
    for (const property of [...a.vertexProperties,...a.faceProperties]) {
        data.push(property.min,property.max,...property.data);
    }
    const bounds = await pointBounds(source,[...a.mesh.positions,9,-3,0]);
    data.push(...bounds.min,...bounds.max);
    assert.equal(data.length,row.length);
    data.forEach((x,i)=>assert.ok(Math.abs(x-row[i])<1e-14,`case ${id}, column ${i}`));
}

const missing = patch(2);
missing.normalIndices[0] = -1;
delete missing.materialIndices;
const joined = await mergeConnectedMeshes(source,[patch(1),missing,patch(0)]);
assert.deepEqual([...joined.normalIndices.slice(6,9)],[-1,4,3]);
assert.deepEqual([...joined.uvIndices.slice(6,9)],[-1,-1,-1]);
assert.deepEqual([...joined.uvIndices.slice(15,18)],[8,7,6]);
assert.deepEqual([...joined.faceColors.slice(18,21)],Array(3).fill(Math.fround(.4)));
assert.deepEqual([...joined.materialIndices],[4,7,-1,-1,4,7]);

const obj = await parseConnectedObj(source,"v 0 0 0\nv 1 0 0\nv 0 1 0\nvn 1 0 0\nf 1//1 2 3");
obj.vertexProperties = [{name:"ω",kind:"quaternion",data:Array(3).fill([1,0,0,0]).flat()}];
obj.faceProperties = [{name:"c",kind:"color",data:[.5,0,1]}];
const both = await mergeConnectedMeshes(source,[obj,obj]);
assert.deepEqual([...both.normalIndices],[0,-1,-1,1,-1,-1]);
assert.equal(both.vertexProperties[0].name,"ω");
assert.deepEqual([...both.faceProperties[0].data],[.5,0,1,.5,0,1]);
for (const edit of [
    {uvIndices:[0,0,0]}, {materialIndices:[4]}, {normalIndices:[0,1,2,0,1,3]},
    {colors:[-1,1,0]}, {vertexProperties:[]}, {faceProperties:[{kind:"vector",data:[1]}]},
    {faceProperties:[{name:"other",kind:"vector",data:[1,2,3,4,5,6]}]},
]) {
    await assert.rejects(mergeConnectedMeshes(source,[patch(0),{...patch(0),...edit}]));
}
await assert.rejects(pointBounds(source,[]));
await assert.rejects(pointBounds(source,[0,0,NaN]));
const copy = await mergeConnectedMeshes(source,[patch(0)]);
copy.mesh.indices[2] = 999;
await assert.rejects(mergeConnectedMeshes(source,[copy]));
copy.mesh.indices[2] = 2;
copy.mesh.positions[3] = 0;
await assert.rejects(mergeConnectedMeshes(source,[copy]));
console.log("Matched seven Chrono copy, transform and merge channel cases");

for (const sx of [2, -2, 1, 0]) {
    const asset = patch(0);
    asset.mesh.vertices = [[0,0,0],[1,0,1],[0,1,0],[1,1,1]];
    asset.normals.splice(0, 3, -1, 0, 1);
    const moved = await transformConnectedMesh(source, asset, [1, 2, 3], [[sx,0,0],[0,1,0],[0,0,1]]);
    const [x, y, z] = moved.normals;
    assert.ok(Math.abs(sx*x + z) < 1e-14 && Math.abs(y) < 1e-14);
    assert.ok(Math.abs(Math.hypot(x,y,z) - 1) < 1e-14);
    assert.ok(sx < 0 ? x > 0 : x < 0);
    assert.deepEqual([...moved.normals.slice(6)], [1,0,0]);
    assert.deepEqual([...moved.normalIndices], asset.normalIndices);
}

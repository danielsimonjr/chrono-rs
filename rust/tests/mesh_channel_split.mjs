// Original SplitEdge and RefineMeshEdges with implicit and indexed channels.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { splitConnectedEdge, refineConnectedMesh } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("mesh-channel-split.csv", import.meta.url),"utf8"))
    .trim().split("\n").map(row => row.split(",").map(Number));

function patch(mode) {
    const indices = mode%2 ? [0,1,2,1,3,2] : [];
    return {
        mesh:{vertices:[[0,0,0],[1,0,0],[0,1,0],[1,1,0]],triangles:[[0,1,2],[1,3,2]]},
        normals:[0,0,1,1,0,1,0,1,1,1,1,1], normalIndices:indices,
        uv:[0,0,1,0,0,1,1,1,...(mode===4 ? [3,0,1,4] : [])],
        uvIndices:mode===4 ? [0,1,2,4,3,5] : indices,
        colors:[1,0,0,0,1,0,0,0,1,1,1,1], colorIndices:indices,
        materialIndices:[4,7],
        vertexProperties:[{name:"temperature",kind:"scalar",data:[0,1,4,9]}],
        faceProperties:[{name:"label",kind:"vector",data:[4,1,2,7,1,2]}],
    };
}

assert.equal(rows.length,10);
let asset, marked;
for (const row of rows) {
    const [mode,pass] = row;
    if (!pass) {
        asset=patch(mode);
        marked=[0,1];
    }
    const result = mode===2 || mode===3 ?
        await refineConnectedMesh(source,asset,marked,.4) :
        await splitConnectedEdge(source,asset,0,mode===5 ? 2 : 1);
    const old = asset.vertexProperties[0].data.length;
    ({asset,marked}=result);
    const {mesh,normals,normalIndices,colors,colorIndices,materialIndices,faceProperties,vertexProperties}=asset;
    let {uv,uvIndices}=asset;
    assert.equal(mesh.positions.length/3,old+result.splits.length/2);
    assert.equal(mesh.area,1);
    // Chrono leaves only the original two material IDs. Check inheritance
    // from each geometric parent independently using the original diagonal.
    assert.equal(materialIndices.length,mesh.indices.length/3);
    for (let i=0;i<materialIndices.length;++i) {
        const sum=mesh.indices.slice(3*i,3*i+3).reduce((s,v) => s+mesh.positions[3*v]+mesh.positions[3*v+1],0);
        const id=sum<3 ? 4 : 7;
        assert.equal(materialIndices[i],id);
        assert.deepEqual([...faceProperties[0].data.slice(3*i,3*i+3)],[id,1,2]);
    }
    if (mode===4) {
        // The original implementation reuses the first island's IDs.
        // Neither child on island B references that midpoint.
        assert.deepEqual([...uv.slice(-4)],[.5,.5,2,2]);
        assert.deepEqual([...uvIndices],[0,6,2,7,3,5,0,1,6,4,3,7]);
        uv=uv.slice(0,-2);
        uvIndices=[0,6,2,4,3,5,0,1,6,4,3,5];
    }
    const data=[mode,pass,mesh.positions.length/3,mesh.indices.length/3,normals.length/3,
        normalIndices.length/3,uv.length/2,uvIndices.length/3,colors.length/3,colorIndices.length/3,
        2,marked.length,...mesh.positions,...mesh.indices,...normals,...normalIndices,...uv,...uvIndices,
        ...colors,...colorIndices,4,7,...marked,...vertexProperties[0].data];
    assert.equal(data.length,row.length,`mode ${mode} pass ${pass}`);
    data.forEach((x,i)=>assert.ok(Math.abs(x-row[i])<1e-14,`mode ${mode} pass ${pass} column ${i}`));
}
const swapped=patch(1);
swapped.uvIndices=[1,2,1,1,1,2];
const corners=await splitConnectedEdge(source,swapped,0,1);
assert.deepEqual([...corners.asset.uvIndices],[1,4,1,5,1,2,1,2,4,1,1,5]);
assert.deepEqual([...corners.asset.uv.slice(-4)],[.5,.5,.5,.5]);
const partial=patch(1);
partial.normalIndices=[0,1,-1,1,3,2];
const split=await splitConnectedEdge(source,partial,0,1);
assert.deepEqual([...split.asset.normalIndices],[0,-1,-1,4,3,2,0,1,-1,1,3,4]);
const metric=[[3,0,0],[0,0,0],[0,0,0]];
const horizontal=await refineConnectedMesh(source,patch(0),[0],2,{metric});
assert.deepEqual([...horizontal.splits],[0,1]);
await assert.rejects(refineConnectedMesh(source,partial,[0],.4,{maxSplits:0}));
await assert.rejects(splitConnectedEdge(source,partial,0,3));
await assert.rejects(splitConnectedEdge(source,{...partial,uvIndices:[0,1,2]},0,1));
assert.deepEqual(partial.normalIndices,[0,1,-1,1,3,2]);
console.log("Connected mesh subdivision passed 10 C++ channel comparisons");

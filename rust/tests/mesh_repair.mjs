// Raw C++ weld followed by explicit face fixes and Chrono topology checks.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { meshConnectivity, repairConnectedMesh, createSurfaceIndex } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("mesh-repair.csv",import.meta.url),"utf8"))
    .trim().split("\n").map(row => row.split(",").map(Number));
assert.equal(rows.length,7);

const options = {dropCollapsed:true, dropDuplicates:true, orient:true};
for (const [id,tolerance,n,k,flip,closed,...data] of rows) {
    let cursor=0;
    const take = size => data.slice(cursor,(cursor+=size));
    const ids = Array.from({length:3*n},(_,i)=>i);
    const field = data => [{name:"id",kind:"scalar",data}];
    const input = {
        mesh:{positions:take(n*9),indices:ids},
        uv:ids.flatMap(i=>[i,-i]), uvIndices:ids,
        colors:ids.flatMap(i=>[i/32,0,1]),
        normals:[1,0,0,0,0,1], normalIndices:Array(n).fill([-1,0,1]).flat(),
        materialIndices:ids.slice(0,n).map(i=>i+10),
        vertexProperties:field(ids), faceProperties:field(ids.slice(0,n)),
    };
    const result = await repairConnectedMesh(source,input,tolerance,options);
    const {asset,merged,kept,flipped,collapsed,duplicates,remap} = result;
    const {mesh} = asset;
    assert.equal(merged,take(1)[0]);
    assert.deepEqual([...mesh.positions],take(3*(3*n-merged)));
    assert.deepEqual([...remap],take(3*n));
    asset.vertexProperties[0].data.forEach((old,i) => assert.equal(old,remap.indexOf(i)));
    assert.equal(kept.length,k);
    assert.deepEqual([...asset.uv],input.uv);
    assert.deepEqual([...asset.colors],input.colors);
    assert.deepEqual([...asset.normals],input.normals);
    assert.deepEqual([...asset.colorIndices],merged?[...asset.uvIndices]:[]);
    assert.deepEqual([...asset.faceProperties[0].data],[...kept]);
    assert.deepEqual([...flipped],[...kept].filter(i=>flip&(1<<i)));
    for(let j=0;j<k;++j){
        assert.equal(kept[j],take(1)[0]);
        assert.deepEqual([...mesh.indices.slice(3*j,3*j+3)],take(3));
        assert.deepEqual([...asset.uvIndices.slice(3*j,3*j+3)],take(3));
        assert.equal(asset.materialIndices[j],take(1)[0]);
        assert.deepEqual([...asset.normalIndices.slice(3*j,3*j+3)],
            flipped.includes(kept[j]) ? [-1,1,0] : [-1,0,1]);
    }
    const topology=await meshConnectivity(source,mesh);
    assert.deepEqual([...topology.neighbors],take(3*k));
    assert.equal(mesh.closed,Boolean(closed));
    if(closed) assert.ok(Math.abs(mesh.signedVolume-take(1)[0])<1e-15);
    assert.equal(cursor,data.length);
    if(id===4){
        assert.deepEqual([...collapsed],[2,4]);
        assert.deepEqual([...duplicates],[3]);
        await assert.rejects(repairConnectedMesh(source,input,tolerance));
        const tree=await createSurfaceIndex(source,mesh);
        assert.equal(kept[tree.closest([.25,-.1,.25]).face],5);
    }else{
        const original=await repairConnectedMesh(source,input,tolerance);
        assert.deepEqual(original.asset.mesh.indices,remap);
        assert.equal(original.flipped.length,0);
    }
}
const vertices=[[0,0,0],[1,0,0],[0,1,0],[0,0,1],[0,-1,0]];
for(const triangles of [[[0,1,2],[1,0,3],[0,1,4]],[[0,1,2],[0,2,1]]]){
    const a={mesh:{vertices,triangles}};
    await assert.rejects(repairConnectedMesh(source,a,0,options));
    const preserved=await repairConnectedMesh(source,a,0,{...options,orient:false});
    assert.deepEqual([...preserved.asset.mesh.indices],triangles.flat());
}
const triangle={mesh:{vertices:vertices.slice(0,3),triangles:[[0,1,2]]}};
for(const tolerance of [2,-1,NaN,Infinity]){
    await assert.rejects(repairConnectedMesh(source,triangle,tolerance,options));
}
await assert.rejects(repairConnectedMesh(source,triangle,0,{orient:1}));
assert.equal((await repairConnectedMesh(source,triangle,1,options)).merged,0);
const strip={mesh:{vertices:Array.from({length:6},(_,i)=>[i,i*i,0]),
    triangles:[[0,1,2],[1,3,2],[2,3,4],[3,5,4],[4,5,1],[5,0,1]]}};
assert.ok((await meshConnectivity(source,strip.mesh)).edgeManifold);
await assert.rejects(repairConnectedMesh(source,strip,0,options));
console.log("Connected mesh repair passed seven Chrono weld and adjacency comparisons");

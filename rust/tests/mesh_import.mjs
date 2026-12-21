import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { parseConnectedObj, parseConnectedStl, parseObj, meshConnectivity } from "../web/chrono.mjs";

const src = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("mesh-import.csv", import.meta.url),"utf8"))
    .trim().split("\n").map(row => row.split(",").map(Number));
assert.equal(rows.length,10);
for (const [id,stl,n,u,size,nv,nf,nn,nt,...data] of rows) {
    const bytes = Uint8Array.from(data.splice(0,size));
    const parse = stl ? parseConnectedStl : parseConnectedObj;
    const asset = await parse(src,bytes,{loadNormals:!!n,loadUV:!!u});
    const {mesh,normals,normalIndices,uv,uvIndices} = asset;
    assert.deepEqual([mesh.positions.length,mesh.indices.length,normals.length,uv.length],
        [3*nv,3*nf,3*nn,2*nt]);
    assert.deepEqual([...mesh.positions,...mesh.indices,...normals,...normalIndices,...uv,...uvIndices],data);
    if (id === 0) {
        assert.equal(mesh.closed,true);
        assert.equal(mesh.signedVolume,8);
        assert.equal((await meshConnectivity(src,mesh)).edgeManifold,true);
        const basic = await parseConnectedObj(src,new TextDecoder().decode(bytes));
        assert.deepEqual(basic.normalIndices,normalIndices);
        assert.equal(basic.uv.length,0);
    }
}

const points = "v 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\nvt 1 0\nvn 0 0 1\nf ";
for (const face of ["1 3 2 4","1/2 2 3","1//-2 2 3","1 2 3 2 4","1 ".repeat(4097)])
    await assert.rejects(parseConnectedObj(src,points+face));
await assert.rejects(parseConnectedObj(src,points+"1 2 3",{loadUV:1}));
await assert.rejects(parseConnectedStl(src,new Uint8Array(83)));
const tiny = "v 1 0 0\nv 1.000000001 0 0\nv 1 1 0\nf 1 2 3";
await assert.rejects(parseConnectedObj(src,tiny));
assert.ok((await parseObj(src,tiny)).area>0);
console.log("Matched ten Chrono OBJ/STL imports and independently indexed corner attributes");

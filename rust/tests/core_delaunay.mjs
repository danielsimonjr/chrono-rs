// Replays ChDelaunay2D's raw triples and connected mesh, including corner normals.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { bowyerWatson, delaunay2D, meshConnectivity } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("core-delaunay.csv", import.meta.url),"utf8");
const rows = csv.trim().split("\n").map(row => row.split(",").map(Number));
assert.equal(rows.length,16);
let total = 0;
for (const [index,row] of rows.entries()) {
    const [id,n,ok,nf] = row;
    assert.equal(id,index);
    assert.equal(row.length,4 + 3*n + 9*nf);
    total += nf;
    const positions = Float64Array.from(row.slice(4,4+3*n));
    const reference = row.slice(4+3*n);
    const channel = start => reference.filter((_,i) => i%9 >= start && i%9 < start+3);
    assert.deepEqual(Array.from(await bowyerWatson(source,positions)),channel(0));
    if (ok) {
        const asset = await delaunay2D(source,positions);
        assert.deepEqual(asset.mesh.positions,positions);
        assert.deepEqual(Array.from(asset.mesh.indices),channel(3));
        assert.deepEqual(asset.normals,Float64Array.from(positions,(_,i) => Number(i%3===2)));
        assert.deepEqual(Array.from(asset.normalIndices),channel(6));
    } else {
        assert.equal(nf,0);
        await assert.rejects(delaunay2D(source,positions));
    }
    const checked = delaunay2D(source,positions,{completeHull:true});
    if ([4,6,7,8,9].includes(id)) {
        await assert.rejects(checked);
        continue;
    }
    const {mesh} = await checked;
    const expected = {10:1,11:1,12:6,14:187,15:187}[id] ?? nf;
    assert.equal(mesh.indices.length,3*expected);
    assert.equal(new Set(mesh.indices).size,n);
    const topology = await meshConnectivity(source,mesh);
    assert.ok(topology.edgeManifold);
    assert.equal(topology.wings.length/4,n+expected-1);
    assert.ok(topology.faceNormals.every((v,i) => Math.abs(v-Number(i%3===2)) < 1e-14));
    // Thin and tiny triangles, near duplicates, regular grid, and two copies
    // of a cloud where the finite supertriangle cuts off one hull triangle.
    const area = {10:1/2048,11:5e-19,12:1,13:6,14:.8962675914491545,15:57.361125852745886}[id];
    if (area !== undefined) assert.ok(Math.abs(mesh.area-area)<2e-13*area);
}
assert.equal(total,526);
for (const bad of [[0,0,0,1,0,0,0,1,1],[1,2],[NaN,0,0],new Float64Array(4097*3)]) {
    await assert.rejects(bowyerWatson(source,bad));
    await assert.rejects(delaunay2D(source,bad));
}
await assert.rejects(delaunay2D(source,[0,0,0,1,0,0,0,1,0],{completeHull:1}));
console.log("Delaunay C++ reference passed for 16 clouds and 526 ordered faces");

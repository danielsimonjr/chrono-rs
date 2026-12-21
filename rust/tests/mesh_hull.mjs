// ChCollisionShapeConvexHull::Read and ChBodyEasyConvexHull reference.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { parseConvexHulls, createConvexHull } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("mesh-hull.csv",import.meta.url),"utf8"))
    .trim().split("\n").map(row => row.split(",").map(Number));
const text = rows.map(([, , n, ...data]) => "hull\r\n" +
    Array.from({length:n}, (_,i) => data.slice(i*3,i*3+3).map(x => Object.is(x,-0) ? "-0" : x).join(" ")).join("\r\n")
).join("\r\n");
const clouds = await parseConvexHulls(source, text);
assert.equal(clouds.length, 46);
const counts = [0,0,0,0];
const dirs = [[1,0,0],[0,-1,0],[0,0,1],[2,-3,5]];
for (const [k, {positions,bounds}] of clouds.entries()) {
    const [dataset,id,n,...values] = rows[k];
    assert.equal(counts[dataset]++,id);
    assert.deepEqual([...positions], values.slice(0,n*3));
    const data = values.slice(n*3);
    assert.ok([...bounds.min,...bounds.max].every((x,i) => x === data[i]));
    const h = await createConvexHull(source,positions,{density:2});
    assert.deepEqual(h.bounds,bounds);
    assert.deepEqual(dirs.map(d => h.support(d)), data.slice(6,10));
    assert.ok(h.mesh.closed && h.mesh.signedVolume > 0);
    assert.equal(h.mesh.indices.length/3,2*h.sourceIds.length-4);
    for (const [j,i] of h.sourceIds.entries()) {
        assert.deepEqual(h.mesh.positions.slice(3*j,3*j+3),positions.slice(3*i,3*i+3));
    }
    for (let i = 0; i < n; i++) assert.ok(h.contains(positions.slice(3*i,3*i+3)));
    assert.ok(h.contains(h.center));
    assert.ok(!h.contains([bounds.max[0]+1,bounds.max[1],bounds.max[2]]));
    if (!dataset) {
        assert.equal(h.sourceIds.length,[4,8,6,8,6][id]);
        [h.mass,...h.center,...h.inertia].forEach((x,i)=>assert.ok(Math.abs(x-data[10+i])<1e-11));
    }
}
assert.deepEqual(counts,[5,4,4,33]);
const box = await createConvexHull(source,clouds[1].positions);
const tetra = await createConvexHull(source,clouds[0].positions);
box.mesh.positions.fill(0);
assert.ok(box.contains([1.125,0,0],0.125));
assert.ok(!box.contains([1.125,0,0],0.12));
assert.ok(!tetra.contains([0,0,0]));
assert.throws(()=>box.contains([0,0,0],-1));
assert.throws(()=>box.support([0,0,0]));
assert.deepEqual(await parseConvexHulls(source,"hull\nhull"),[]);
await assert.rejects(parseConvexHulls(source,"0 NaN 1"));
await assert.rejects(createConvexHull(source,clouds[1].positions,{density:0}));
await assert.rejects(createConvexHull(source,[0,0,0,1,0,0,0,1,0,1,1,0]));
await assert.rejects(createConvexHull(source,new Float64Array(4097*3)));
console.log("Validated 46 convex point clouds and five C++ body mass tensors.");

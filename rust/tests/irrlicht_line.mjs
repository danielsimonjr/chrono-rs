import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createLinePath, createLinePoly, createLineBezier, createLineBSpline, createNurbs } from "../web/chrono.mjs";
const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("irrlicht-line.csv",import.meta.url),"utf8"))
    .trim().split("\n").map(row => row.split(",").map(Number));
const path = await createLinePath(source, {pieces:[
    {type:"segment",start:[0,0,0],end:[1,0,0],duration:.5},
    {type:"arc",angle1:0,angle2:Math.PI/2,counterclockwise:true,duration:1.5},
    {type:"segment",start:[0,1,0],end:[-.3,2,.7]},
]});
assert.equal(rows.length,8);
for (const [i,row] of rows.entries()) {
    const k = i%4;
    const points = [8,17,3,1][k];
    if (k===0 || k===2) path.setDuration(k===0 ? 3 : 1);
    const view = path.irrlichtLine({points,color:k===0 ? [.25,.5,.75] : [.125,.375,1]});
    assert.ok(view.positions instanceof Float32Array && view.indices instanceof Uint32Array);
    assert.equal(view.automaticCulling,false);
    const actual = [Math.floor(i/4),k,path.duration(),+view.wireframe,+view.lighting,+view.backfaceCulling,
        view.positions.length/3,view.indices.length,...view.bounds.min,...view.bounds.max];
    for (let j=0;j<points;j++) actual.push(...view.positions.subarray(3*j,3*j+3),1,0,0,view.argb);
    assert.deepEqual([...actual,...view.indices],row);
}
const points = [[0,0,0],[1,2,0],[1,1,1]];
for (const line of [
    await createLineBezier(source,{knots:points.map(p => [p,p,p])}),
    await createLineBSpline(source,{degree:2,points}),
    await createNurbs(source,{degree:2,points,weights:[1,.5,1]}),
    await createLinePoly(source,{points,closed:true}),
]) {
    const snapshot = line.irrlichtLine();
    assert.equal(snapshot.positions.length,600);
    assert.equal(snapshot.argb,0xffffffff);
    const view = line.irrlichtLine({points:4});
    assert.deepEqual([...view.positions],[0,0,.5,1].flatMap(u=>line.evaluate(u).map(Math.fround)));
    assert.deepEqual([...view.indices],[0,1,1,1,2,2,2,3,3]);
}
for (const count of [0,2,3.5,-1,65537,2**32+4,NaN]) assert.throws(()=>path.irrlichtLine({points:count}),RangeError);
for (const red of [1.01,-.1,NaN]) assert.throws(()=>path.irrlichtLine({color:[red,1,1]}),RangeError);
const huge = await createLinePoly(source,{points:[[1e100,0,0],[0,1,0]]});
assert.throws(()=>huge.irrlichtLine(),RangeError);

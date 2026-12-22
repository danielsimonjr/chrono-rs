import assert from "node:assert/strict";
import {readFile} from "node:fs/promises";
import {createSystem} from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(process.argv[2] ??
    "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("collision-proximities.csv",import.meta.url),"utf8")).trim().split("\n");
const world = await createSystem(source, [0,0,0]);
world.setNsc({});
assert.deepEqual(world.updateProximities(),[]);
const mesh = {vertices:[[-.5,-.25,0],[.5,-.25,0],[.5,.25,0],[-.5,.25,0]],
    triangles:[[0,1,2],[0,2,3]],sweepRadius:.0625};
const shapes = [{mesh},{box:[.75,.5,.5]}, {}, {capsule:[.1875,.625]},
    {radius:.375},{cylinder:[.3125,.5]},{mesh},{radius:.375}];
const poses = [[-1,0,0],[-.5,0,.125],[.75,-.375,.125],[.125,-.25,.25],
    [0,.25,.125],[.625,.25,0],[.5,0,.25],[.75,-.375,.125]];
for (const [i,shape] of shapes.entries()) {
    const id = world.addBody({...shape,mass:1,position:poses[i],fixed:i%3!==0});
    assert.equal(id,i);
    world.setCollisionEnvelope(id,i%2*.015625);
    world.setCollisionFilter(id,i%3,i===7 ? 5 : 7);
}
const added=[];
assert.throws(()=>world.registerAddProximityCallback(2),RangeError);
world.registerAddProximityCallback((a,b)=>added.push([a,b]));
let last=[],mask=7;
const totals=[0,0];
for (const [j,line] of rows.entries()) {
    const [mode,k,next,n,...ids]=line.split(",").map(Number);
    assert.equal(2*k+mode,j);
    assert.equal(ids.length,2*n);
    const x=-1+Math.min(k,32-k)/8;
    world.setReferenceToWorld(0,{position:[x,0,0]});
    world.setReferenceToWorld(6,{position:[-.5*x,0,.25]});
    if (next!==mask) world.setCollisionFilter(4,1,mask=next);
    const found=mode ? world.updateProximities() : world.collisionProximities();
    assert.deepEqual(found.flat(),ids,"row "+j);
    assert.deepEqual(added,mode ? found : []);
    added.length=0;
    if (mode) last=found;
    assert.deepEqual(world.proximities(),last);
    totals[mode]+=found.length;
}
assert.equal(rows.length,66);
assert.deepEqual(totals,[418,434]);
assert.deepEqual(world.contactReports(),[]);
const seen = [];
assert.ok(last.length>2);
assert.equal(world.reportProximities((a,b) => { seen.push([a,b]); return seen.length<2; }),2);
assert.deepEqual(seen,last.slice(0,2));
assert.equal(world.reportProximities(()=>{}),last.length);
assert.throws(() => world.reportProximities(null));
world.registerAddProximityCallback(null);
world.clearProximities();
assert.equal(world.reportProximities(()=>assert.fail()),0);
assert.deepEqual(world.proximities(),[]);
assert.deepEqual(world.updateProximities(),world.collisionProximities());
assert.equal(added.length,0);
console.log("Broadphase reports match fresh and retained C++ pairs",totals);

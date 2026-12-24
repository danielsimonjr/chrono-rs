import assert from "node:assert/strict";
import {readFile} from "node:fs/promises";
import {createSystem} from "../web/chrono.mjs";

// The generator of this scene uses no envelope unless a case sets one.
function addSharp(world, spec = {}) {
    const id = world.addBody(spec);
    world.setCollisionEnvelope(id, 0);
    return id;
}

const source=await WebAssembly.compile(await readFile(process.argv[2] ??
    "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const world=await createSystem(source);
const rows=(await readFile(new URL("mesh-manifolds.csv",import.meta.url),"utf8")).trim().split("\n");
const totals=[0,0,0];
const events=[];
function scene(mode,reverse) {
    world.reset();
    world.setNsc({});
    world.setMeshContactMode("scalar");
    world.setJointSolver("chrono-psor");
    for(let i=0;i<3;i++) {
        const role=reverse ? 2-i : i;
        const vertices=role ? [[0,-.125,0],[0,.125,0],[.25,0,.25]]
            : mode ? [[-2,-2,0],[2,-2,0],[2,2,0],[-2,2,0]] : [[-2,-2,0],[2,-2,0],[0,2,0]];
        const triangles=[[0,1,2]];
        if(!role && mode) triangles.push([0,2,3]);
        if(role && mode===2) {vertices.push([-.25,0,.25]);triangles.push([1,0,3]);}
        const shape=role && mode===3 ? {radius:.0625} : {mesh:{vertices,triangles,sweepRadius:.0625}};
        addSharp(world, {mass:1,position:[0,0,0],fixed:!role,...shape});
    }
    world.registerBroadphaseCallback((a,b)=>{events.push([a,b,0]);return true;});
    world.registerNarrowphaseCallback(({a,b})=>{
        const last=events.at(-1);
        assert.deepEqual(last.slice(0,2),[a,b]);
        last[2]++;
        return false;
    });
}
const z=[.1171875,.125,.12890625,.140625,.1875,.5,.125,.1171875];
for(const [i,line] of rows.entries()){
    const [mode,reverse,k,n,...expected]=line.split(",").map(Number);
    assert.equal(i,mode*66+reverse*33+k);
    if(k===0) scene(mode,reverse);
    const x=Math.min(k,32-k)/8-1;
    world.setReferenceToWorld(1,{position:[x,-.625,z[k%8]]});
    world.setReferenceToWorld(2-2*reverse,{position:[-x,.625,z[(k+3)%8]]});
    const slots=world.contactManifolds();
    assert.equal(slots.length,n,"slots row "+i);
    assert.deepEqual(slots.flatMap(({a,b,contacts})=>[a,b,contacts.length]),expected,"preview "+i);
    world.step(1/2048);
    assert.deepEqual(events.flat(),expected,"callbacks "+i);
    assert.deepEqual(world.contactReports(),[]);
    for(const [,,points] of events){
        totals[0]++;
        totals[1]+=points;
        if(!points) totals[2]++;
    }
    events.length=0;
}
assert.equal(rows.length,264);
assert.deepEqual(totals,[626,282,442]);
console.log("C++ dispatcher slots, witnesses and empty manifolds",totals);

const debugRows=(await readFile(new URL("mesh-debug.csv",import.meta.url),"utf8")).trim().split("\n");
let lineCount=0,peak=0;
const lines=[];
for(const [i,line] of debugRows.entries()){
    const [mode,reverse,k,flags,n,...expected]=line.split(",").map(Number);
    assert.equal(i,mode*10+reverse*5+k);
    if(!k){
        scene(mode,reverse);
        assert.equal(world.visualize(7),0);
        world.registerVisualizationCallback((from,to,color)=>lines.push(...from,...to,...color),.25);
    }
    const x=k/8-1;
    world.setReferenceToWorld(1,{position:[x,-.625,z[k]]});
    world.setReferenceToWorld(2-2*reverse,{position:[-x,.625,z[k+3]]});
    assert.equal(world.visualize(flags),n,"visualization row "+i);
    assert.equal(lines.length,n*9);
    assert.equal(expected.length,lines.length);
    for(let j=0;j<lines.length;j++){
        const delta=Math.abs(lines[j]-expected[j]);
        assert.ok(delta<=1e-6,"row "+i+" field "+j+" delta "+delta);
        peak=Math.max(peak,delta);
    }
    lines.length=0;
    lineCount+=n;
    world.stepFiltered(1/2048,{broadphase:()=>false});
}
assert.equal(lineCount,832);
assert.throws(()=>world.visualize(8),RangeError);
assert.throws(()=>world.registerVisualizationCallback(1),RangeError);
assert.throws(()=>world.collisionLines(1,Infinity),RangeError);
assert.equal(world.collisionLines(2).length,36);
world.registerVisualizationCallback(null);
assert.equal(world.visualize(7),0);
console.log("Debug lines and maximum component difference",lineCount,peak);

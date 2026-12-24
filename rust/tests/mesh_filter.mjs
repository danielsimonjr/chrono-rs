import assert from "node:assert/strict";
import {readFile} from "node:fs/promises";
import {createSystem} from "../web/chrono.mjs";

// The generator of this scene uses no envelope unless a case sets one.
function addSharp(world, spec = {}) {
    const id = world.addBody(spec);
    world.setCollisionEnvelope(id, 0);
    return id;
}

const source = await WebAssembly.compile(await readFile(process.argv[2] ??
    "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("mesh-filter.csv",import.meta.url),"utf8")).trim().split("\n");
const world = await createSystem(source);
function scene(reverse) {
    world.reset([0,0,-4]);
    world.setMeshContactMode("scalar");
    world.setJointSolver("chrono-psor");
    world.setNsc({friction:.125,restitution:0,recovery:1,maxRecoverySpeed:.01});
    world.setMaxPenetrationRecoverySpeed(.01);
    for(let i=0;i<3;++i) {
        const role=reverse ? 2-i : i;
        const vertices=role ? [[0,-.125,0],[0,.125,0],[.25,0,.25]] : [[-4,-3,0],[4,-3,0],[0,4,0]];
        const id=addSharp(world, {mass:2,inertia:[1,1,1],fixed:!role,
            position:role ? [role===1 ? -.75 : .75,0,.1171875] : [0,0,0],
            mesh:{vertices,triangles:[[0,1,2]],sweepRadius:.0625}});
        if(role) world.setVelocity(id,[0,0,role===1 ? -.5 : -.75]);
    }
}
const dt=1/2048;
const edited = (await readFile(new URL("mesh-callback.csv",import.meta.url),"utf8")).trim().split("\n");
replay(rows,false);
replay(edited,true);

function replay(rows,edit) {
    const peaks=[0,0,0,0,0],totals=[0,0,0];
    for (const [j,line] of rows.entries()) {
        const [phase,reverse,k,mode,b,n,count,...expected]=line.split(",").map(Number);
        assert.equal(phase*24+reverse*12+k,j);
        assert.equal(mode,(phase+Math.floor(k/3))%4);
        if(!k) scene(reverse);
        const role=id=>reverse ? 2-id : id;
        let broad=0,narrow=0;
        const callbacks={
            broadphase(a,b) {
                ++broad;
                return !(mode&1) || Math.max(role(a),role(b))!==2;
            },
            narrowphase(hit) {
                ++narrow;
                if (edit) {
                    const shift=hit.pointA[1]+hit.pointB[1]>0 ? .03125 : -.0625;
                    hit.pointA[0]+=shift;
                    hit.pointB[0]+=shift;
                    hit.depth=-1/1048576;
                }
                return !(mode&2) || hit.pointA[1]+hit.pointB[1]>0;
            },
        };
        if(edit) {
            world.registerBroadphaseCallback(callbacks.broadphase);
            world.registerNarrowphaseCallback(callbacks.narrowphase);
            assert.equal(world.getBroadphaseCallback(),callbacks.broadphase);
            assert.equal(world.getNarrowphaseCallback(),callbacks.narrowphase);
            world.step(dt);
        } else world.stepFiltered(dt,callbacks);
        const counts=[broad,narrow,world.contactReports().length];
        assert.deepEqual(counts,[b,n,count],"sample "+j);
        counts.forEach((v,i)=>totals[i]+=v);
        for(const [i,id] of [role(1),role(2)].entries()) {
            const {position,velocity,angularVelocity}=world.state(id);
            const {force,torque}=world.contactWrench(id);
            [position,velocity,angularVelocity,force,torque].forEach((xyz,k)=>{
                const start=15*i+3*k;
                peaks[k]=Math.max(peaks[k],Math.hypot(...xyz.map((v,l)=>v-expected[start+l])));
            });
        }
    }
    assert.equal(rows.length,96);
    assert.deepEqual(totals,[192,288,216]);
    console.log("Filtered mesh contact errors",peaks);
    peaks.forEach((v,i)=>assert.ok(v<[1e-13,1e-11,1e-11,1e-7,1e-7][i]));
}

scene(false);
for (const options of [{narrowphase:null}, {broadphase:1}, {narrowphase:()=>0},
    {broadphase:()=>Promise.resolve(false)}, {unknown:1}]) {
    assert.throws(()=>world.stepFiltered(dt,options),RangeError);
}
assert.throws(()=>world.stepFiltered(dt,{narrowphase(){throw Error("aborted");}}),/aborted/);
assert.equal(world.time,0);
world.stepFiltered(dt,{broadphase:()=>false,narrowphase:()=>assert.fail()});
assert.equal(world.contactReports().length,0);
world.stepFiltered(dt);
assert.equal(world.contactReports().length,4);
scene(false);
// A callback may issue another read. Mutation invalidates a stale mask.
// Independent operations called by user code keep their own effects.
assert.throws(()=>world.stepFiltered(dt,{broadphase() {
    world.setReferenceToWorld(1,{position:[0,0,2]});
    return true;
}}),RangeError);
assert.equal(world.time,0);
assert.deepEqual(world.state(1).position,[0,0,2]);
world.reset();
world.stepFiltered(dt,{broadphase:()=>assert.fail()});
assert.equal(world.time,dt);

scene(false);
const start=world.checkpoint();
assert.equal(world.getBroadphaseCallback(),null);
assert.equal(world.getNarrowphaseCallback(),null);
assert.throws(()=>world.registerBroadphaseCallback(true),RangeError);
assert.throws(()=>world.registerNarrowphaseCallback(0),RangeError);
world.registerBroadphaseCallback(()=>false);
for (let k=0;k<2;k++) {
    world.step(dt);
    assert.equal(world.contactReports().length,0);
}
world.registerBroadphaseCallback(null);
world.step(dt);
const before=world.contactReports(), t=world.time;
assert.equal(before.length,4);
for (const invalid of [{normal:[0,0,0]},{effectiveRadius:-1},{depth:NaN},{a:99}]) {
    world.registerNarrowphaseCallback(hit=>{Object.assign(hit,invalid);return true;});
    assert.throws(()=>world.step(dt),RangeError);
    assert.equal(world.time,t);
    assert.deepEqual(world.contactReports(),before);
}
world.restore(start);
assert.equal(world.getNarrowphaseCallback(),null);
world.step(dt);
assert.equal(world.contactReports().length,4);

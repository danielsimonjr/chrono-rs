import assert from "node:assert/strict";
import {readFile} from "node:fs/promises";
import {createSystem} from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(process.argv[2] ??
    "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const world = await createSystem(source);
const rows = (await readFile(new URL("mesh-ray.csv", import.meta.url),"utf8")).trim().split("\n");
function scene(index) {
    world.reset([0, 0, 0]);
    const add = (vertices, triangles, sweepRadius = 0, envelope = 0, z = 0) => {
        const id = world.addBody({mass:1, fixed:true, position:[0,0,z],
            mesh:{vertices, triangles, sweepRadius}});
        world.setCollisionEnvelope(id, envelope);
        return id;
    };
    if (index < 2) {
        const vertices = [[-1,-1,-1],[1,-1,-1],[1,1,-1],[-1,1,-1],
            [-1,-1,1],[1,-1,1],[1,1,1],[-1,1,1]].map(v => v.map(x => x*.1));
        const triangles = [[0,2,1],[0,3,2],[4,5,6],[4,6,7],[0,1,5],[0,5,4],
            [1,2,6],[1,6,5],[2,3,7],[2,7,6],[3,0,4],[3,4,7]];
        const id = add(vertices, triangles, index*.005, index*.02);
        const a = Math.PI/12, b = Math.PI/24;
        const {cos,sin} = Math;
        world.setOrientation(id, [cos(a)*cos(b), -sin(a)*sin(b), cos(a)*sin(b), sin(a)*cos(b)]);
    } else if (index === 2) {
        const vertices = [], triangles = [];
        for (let j=0;j<=16;j++) for (let i=0;i<=16;i++) {
            const x = i/8-1, y = j/8-1, k = j*17+i;
            vertices.push([x,y,.05*Math.sin(3*x)*Math.cos(2*y)+.02*x]);
            if (i<16 && j<16) triangles.push([k,k+1,k+18],[k,k+18,k+17]);
        }
        add(vertices,triangles);
    } else {
        const vertices = [[0,0,0],[1,0,0],[0,1,0]];
        world.setCollisionFilter(add(vertices,[[0,1,2]],.03125,.03125),0,1);
        world.setCollisionFilter(add(vertices,[[0,1,2]],.125,0,1),1,3);
    }
}

const hits=[0,0,0,0], peak=[0,0,0];
let current=-1;
for (const [k,line] of rows.entries()) {
    const row=line.split(",").map(Number);
    assert.equal(row.length,18);
    const [i,target,group,mask]=row;
    if (i!==current) scene(current=i);
    const options={group,mask};
    if (target>=0) options.body=target;
    const hit=world.rayHit(row.slice(4,7),row.slice(7,10),options);
    assert.equal(hit?.body ?? -1,row[10],"row "+k);
    if (!hit) continue;
    hits[i]++;
    const delta=(v,start)=>Math.hypot(...v.map((x,j)=>x-row[start+j]));
    const errors=[Math.abs(hit.fraction-row[11]),delta(hit.point,12),delta(hit.normal,15)];
    errors.forEach((e,j)=>{
        peak[j]=Math.max(peak[j],e);
        assert.ok(e<=1e-7,"row "+k+" field "+j+" error "+e);
    });
}
assert.equal(rows.length,1085);
assert.deepEqual(hits,[226,272,201,84]);
const a=[.25,.25,2], b=[.25,.25,-1];
for (const opts of [{group:-1},{mask:65536},{mask:.5},{body:2}]) {
    assert.throws(()=>world.rayHit(a,b,opts));
}
for (const end of [a,[NaN,0,0],[Number.MAX_VALUE,0,0]]) {
    assert.throws(()=>world.rayHit(a,end));
}
assert.equal(world.rayHit(a,b).body,1);
assert.equal(world.rayHit(a,b,{body:0}).body,0);
assert.equal(world.rayHit(a,b,{mask:0}),null);
console.log("Connected mesh ray hits",hits,"peak fraction, point and normal errors",peak);

const sphere=world.addBody({mass:1,position:[.25,.25,1.5],radius:.125});
world.setVelocity(sphere,[1,0,0]);
assert.equal(world.rayHit(a,b).body,sphere);
assert.equal(world.rayHit(b,a).body,0);
world.step(.25);
assert.equal(world.rayHit(a,b).body,1);
assert.deepEqual(world.contactReports(),[]);

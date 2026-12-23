// C++ uses unfiltered ChTriangleMeshConnected. The Rust collision loader
// keeps its nonzero-area triangles, including partial polygon output.
import assert from "node:assert/strict";
import {readFile} from "node:fs/promises";
import {createSystem, parseChronoObjSurface} from "../web/chrono.mjs";

// The generator of this scene uses no envelope unless a case sets one.
function addSharp(world, spec = {}) {
    const id = world.addBody(spec);
    world.setCollisionEnvelope(id, 0);
    return id;
}
const source=await WebAssembly.compile(await readFile(process.argv[2] ??
    "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const lines=async file=>(await readFile(new URL(file,import.meta.url),"utf8")).trim().split("\n");
const rows=await lines("mesh-vehicle-impact.csv");
const traversal=await lines("mesh-vehicle-edge.csv");
assert.equal(traversal.length,276);
const wedge=await lines("mesh-vehicle-wedge.csv");
assert.equal(wedge.length,276);
const paths=await lines("mesh-vehicles.txt");
const world=await createSystem(source);
const errors=[0,0,0,0,0];
const hits=[0,0,0];
assert.equal(rows.length,92);
assert.equal(paths.length,23);
for (const [i,path] of paths.entries()){
    const surface=await parseChronoObjSurface(source,await readFile(new URL("../../"+path,import.meta.url)),
        {loadNormals:false});
    for(let k=0;k<6;k++){
        const edge=k>=4, closed=k===5;
        const reverse=!edge && k>=2;
        const trace=edge ? (closed ? wedge : traversal).slice(i*12,i*12+12) : [rows[i*4+k]];
        const row=trace[0].split(",").map(Number);
        assert.ok(surface.sourceFaces.includes(row[2]));
        const v=start=>row.slice(start,start+3);
        world.reset(edge ? v(16) : [0,0,0]);
        world.setMeshContactMode("scalar");
        world.setJointSolver("chrono-psor");
        world.setNsc({friction:.125,restitution:0,recovery:1,maxRecoverySpeed:.01});
        world.setMaxPenetrationRecoverySpeed(.01);
        const plate={mass:2,fixed:true,mesh:{...surface.mesh,sweepRadius:row[3]}};
        const tip={mass:2,position:v(10),mesh:{vertices:[[0,0,0],v(4),v(7)],triangles:[[0,1,2]],sweepRadius:row[3]}};
        if (closed) {
            tip.mesh.vertices.push(v(19));
            tip.mesh.triangles=[[0,2,1],[0,1,3],[0,3,2],[1,2,3]];
        }
        const first=addSharp(world, reverse ? tip : plate);
        const second=addSharp(world, reverse ? plate : tip);
        const id=reverse ? first : second;
        world.setVelocity(id,v(13));
        for(const [step,line] of trace.entries()){
            const record=line.split(",").map(Number);
            assert.deepEqual(record.slice(0,2),[i,edge ? step+1 : k]);
            const expected=record.slice(closed ? 22 : edge ? 19 : 16);
            assert.equal(expected.length,closed ? 16 : 13);
            world.step(1/2048);
            const count=world.contactReports().length;
            const label=path+" case "+k+" step "+step;
            assert.equal(count,expected[0],label);
            hits[Number(edge)+Number(closed)]+=count;
            const {position,velocity,angularVelocity}=world.state(id);
            const {force,torque}=world.contactWrench(id);
            const values=[position,velocity,angularVelocity,force];
            if (closed) values.push(torque);
            values.forEach((value,j)=>{
                const delta=Math.hypot(...value.map((x,t)=>x-expected[1+3*j+t]));
                assert.ok(delta <= [1e-11,1e-9,1e-9,1e-6,1e-8][j],label+" field "+j+" error "+delta);
                errors[j]=Math.max(errors[j],delta);
            });
        }
    }
}
assert.deepEqual(hits,[49,124,234]);
console.log("Vehicle mesh contacts", hits, "maximum errors",errors);

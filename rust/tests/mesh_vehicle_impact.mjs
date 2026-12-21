// C++ uses unfiltered ChTriangleMeshConnected. The Rust collision loader
// keeps its nonzero-area triangles, including partial polygon output.
import assert from "node:assert/strict";
import {readFile} from "node:fs/promises";
import {createSystem, parseChronoObjSurface} from "../web/chrono.mjs";
const source=await WebAssembly.compile(await readFile(process.argv[2] ??
    "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const lines=async file=>(await readFile(new URL(file,import.meta.url),"utf8")).trim().split("\n");
const rows=await lines("mesh-vehicle-impact.csv");
const paths=await lines("mesh-vehicles.txt");
const world=await createSystem(source);
const errors=[0,0,0,0];
let hits=0;
assert.equal(rows.length,92);
assert.equal(paths.length,23);
for (const [i,path] of paths.entries()){
    const surface=await parseChronoObjSurface(source,await readFile(new URL("../../"+path,import.meta.url)),
        {loadNormals:false});
    for(let k=0;k<4;k++){
        const row=rows[i*4+k].split(",").map(Number);
        assert.equal(row.length,29);
        assert.deepEqual(row.slice(0,2),[i,k]);
        assert.ok(surface.sourceFaces.includes(row[2]));
        const v=start=>row.slice(start,start+3);
        world.reset([0,0,0]);
        world.setMeshContactMode("scalar");
        world.setJointSolver("chrono-psor");
        world.setNsc({friction:.125,restitution:0,recovery:1,maxRecoverySpeed:.01});
        world.setMaxPenetrationRecoverySpeed(.01);
        const plate={mass:2,fixed:true,mesh:{...surface.mesh,sweepRadius:row[3]}};
        const tip={mass:2,position:v(10),mesh:{vertices:[[0,0,0],v(4),v(7)],triangles:[[0,1,2]],sweepRadius:row[3]}};
        const first=world.addBody(k>=2 ? tip : plate);
        const second=world.addBody(k>=2 ? plate : tip);
        const id=k>=2 ? first : second;
        world.setVelocity(id,v(13));
        world.step(1/2048);
        const count=world.contactReports().length;
        assert.equal(count,row[16],path+" case "+k);
        hits+=count;
        const {position,velocity,angularVelocity}=world.state(id);
        [position,velocity,angularVelocity,world.contactWrench(id).force].forEach((value,j)=>{
            const expected=v(17+3*j);
            const delta=Math.hypot(...value.map((x,t)=>x-expected[t]));
            assert.ok(delta <= [1e-11,1e-9,1e-9,1e-6][j],path+" case "+k+" field "+j+" error "+delta);
            errors[j]=Math.max(errors[j],delta);
        });
    }
}
assert.equal(hits,49);
console.log("Vehicle mesh contacts", hits, "maximum errors",errors);

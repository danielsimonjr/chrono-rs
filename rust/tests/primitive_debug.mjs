import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("primitive-debug.csv",import.meta.url),"utf8"))
    .trim().split("\n").map(row => row.split(",").map(Number));
assert.equal(rows.length,8);
const shapes = [{radius:0.37},{box:[0.74,0.52,1.24]},{capsule:[0.37,1.24]},{cylinder:[0.37,1.24]}];
let count=0, peak=0;
for (const [kind,rotated,n,...expected] of rows) {
    const world = await createSystem(source,[0,0,0]);
    world.setNsc();
    const id = world.addBody({...shapes[kind],fixed:!!rotated,position:rotated?[1.25,-0.75,2.5]:[0,0,0]});
    if(rotated) world.setOrientation(id,[0.8,0.36,0.48,0]);
    world.setCollisionEnvelope(id,rotated?0.015:0);
    if(kind===1) world.setMeshBoxMargin(id,0.005);
    if(kind===3) world.setMeshCylinderMargin(id,0.005);
    const lines=world.collisionLines(1);
    assert.equal(lines.length,n);
    assert.equal(expected.length,n*9);
    count+=n;
    lines.forEach(({from,to,color},index)=>{
        assert.deepEqual(color,[1,1,1]);
        for(const [j,v] of [from,to,color].entries()){
            const error=Math.hypot(...v.map((x,k)=>x-expected[index*9+j*3+k]));
            assert.ok(error<=5e-7,`shape ${kind}, pose ${rotated}, edge ${index}, error ${error}`);
            peak=Math.max(peak,error);
        }
    });
}
assert.equal(count,792);
console.log("Primitive lines and peak error",count,peak);

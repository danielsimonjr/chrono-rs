import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("collision-bounds.csv",import.meta.url),"utf8"))
    .trim().split("\n").map(row => row.split(",").map(Number));
assert.equal(rows.length,24);
const zero = [0,0,0];
const vertices = [[-0.75,0.125,0.25],[0.32,-0.45,0.39],[0.75,0.125,-0.4],[0.2,0.55,0.5],[-3,4,9]];
const triangles = [[0,1,2],[0,2,3]];
function shape(kind,sweepRadius) {
    return [{radius:0.31}, {box:[0.53,0.375,0.628]}, {capsule:[0.21,0.376]},
        {cylinder:[0.221,0.628]}][kind] ?? {mesh:{vertices,triangles:triangles.slice(0,kind-3),sweepRadius}};
}
const bounds = (row,i) => ({min:row.slice(i,i+3), max:row.slice(i+3,i+6)});
for (let i=0; i<24; i+=6) {
    const world = await createSystem(source,zero);
    world.setSpringDamper();
    world.setNsc();
    for (const row of rows.slice(i,i+6)) {
        const [,kind,envelope,margin,sweep] = row;
        const id = world.addBody({...shape(kind,sweep),fixed:true,position:row.slice(5,8)});
        world.setOrientation(id,row.slice(8,12));
        world.setCollisionEnvelope(id,envelope);
        world.setCollisionFilter(id,3,0x7fff ^ (1<<3));
        if (kind===1) world.setMeshBoxMargin(id,margin);
        if (kind===3) world.setMeshCylinderMargin(id,margin);
        assert.deepEqual(world.modelBounds(id,true),bounds(row,12));
        assert.deepEqual(world.modelBounds(id),bounds(row,18));
        const b = bounds(row,18);
        assert.deepEqual(world.modelCenter(id),b.min.map((v,k)=>(v+b.max[k])/2));
    }
    assert.deepEqual(world.collisionBounds(),bounds(rows[i],24));
}
const world = await createSystem(source,zero);
world.setSpringDamper();
const bare = world.addBody({position:[100,0,0]});
assert.equal(world.modelBounds(bare),null);
assert.equal(world.modelCenter(bare),null);
assert.deepEqual(world.collisionBounds(),{min:zero,max:zero});
assert.throws(()=>world.modelBounds(1));
assert.throws(()=>world.modelBounds(bare,"false"));
const id = world.addBody({radius:0.25});
world.setCollisionEnvelope(id,0.125);
world.setCollisionFilter(id,0,0);
world.setReferenceToCom(id,{position:[0,0,1],orientation:[1,0,0,0]});
assert.deepEqual(world.collisionBounds().max,[0.25,0.25,1.25]);
world.setNsc();
assert.deepEqual(world.collisionBounds().max,[0.375,0.375,1.375]);
console.log("24 local and Bullet world models and four fresh collision systems match.");

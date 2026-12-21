// Compare current world geometry to Chrono's closest-hit callback.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("primitive-ray.csv",import.meta.url),"utf8"))
    .trim().split("\n").map(row => row.split(",").map(Number));
assert.equal(rows.length,528);
const shapes = [
    {radius:0.25}, {box:[0.5,0.375,0.625]}, {capsule:[0.25,0.375]}, {cylinder:[0.25,0.625]},
];
const counts = [0,0,0,0];
for (let i=0; i<rows.length; i+=33) {
    const [kind, , envelope, margin] = rows[i];
    const world = await createSystem(source,[0,0,0]);
    const id = world.addBody({...shapes[kind],position:rows[i].slice(4,7),fixed:true});
    world.setOrientation(id,rows[i].slice(7,11));
    world.setCollisionEnvelope(id,envelope);
    if (kind===1) world.setMeshBoxMargin(id,margin);
    if (kind===3) world.setMeshCylinderMargin(id,margin);
    for (let j=0; j<33; ++j) {
        const row=rows[i+j];
        assert.deepEqual(row.slice(0,11),rows[i].slice(0,11));
        assert.equal(row[11],j);
        const hit=world.rayHit(row.slice(12,15),row.slice(15,18));
        const context="C++ row "+(i+j+1);
        if (!row[18]) {
            assert.equal(hit,null,context);
            continue;
        }
        counts[kind]++;
        assert.equal(hit.body,id,context);
        assert.equal(hit.fraction,row[19],context);
        const vectors=[...hit.point,...hit.normal];
        assert.equal(vectors.length,6);
        vectors.forEach((x,k)=>assert.ok(Math.abs(x-row[20+k])<1e-14,context));
    }
}
assert.deepEqual(counts,[106,93,106,106]);
console.log("528 primitive ray casts match Chrono, including 411 hits.");

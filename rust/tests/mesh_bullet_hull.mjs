import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { bulletConvexHull, createConvexHull } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("mesh-bullet-hull.csv",import.meta.url),"utf8"))
    .trim().split("\n").map(row => row.split(",").map(Number));
const counts = [0,0,0,0];
for (const [g,id,n,...data] of rows) {
    assert.equal(counts[g]++,id);
    const points = data.splice(0,3*n);
    const [v,t] = data.splice(0,2);
    const {mesh,mass,center,inertia} = await bulletConvexHull(source,points,{density:2});
    assert.ok(mesh.closed);
    assert.equal(mesh.positions.length,3*v);
    assert.equal(mesh.indices.length,3*t);
    assert.ok(mesh.positions.every((x,i) => x === data[i]));
    assert.deepEqual([...mesh.indices],data.slice(3*v,3*v+3*t));
    assert.equal(data.length,3*v+3*t+13);
    const expected = data.slice(-13);
    [mass,...center,...inertia].forEach((x,i) => {
        const tolerance = i >= 1 && i <= 3 ? 2e-9 : 1e-12;
        assert.ok(Math.abs(x-expected[i]) < tolerance);
    });
    if (g === 0 && id !== 3) {
        assert.deepEqual([v,t],[8,12]);
        await assert.rejects(createConvexHull(source,points));
    }
}
assert.deepEqual(counts,[5,4,4,33]);
await assert.rejects(bulletConvexHull(source,[]));
await assert.rejects(bulletConvexHull(source,[0,0,0],{density:-1}));
await assert.rejects(bulletConvexHull(source,[Number.MAX_VALUE,0,1]));
await assert.rejects(bulletConvexHull(source,[0,0,0,1,1,1,2,2,2]));
console.log("46 Chrono Bullet meshes match ordered vertices, indices and body properties.");

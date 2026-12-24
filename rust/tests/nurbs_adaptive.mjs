import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createNurbsSurface } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("nurbs-adaptive.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));

const grid = fn => [0,1,2].map(i => [0,1,2].map(j => fn(i,j)));
const plane = await createNurbsSurface(source);
const cylinder = await createNurbsSurface(source, {
    degreeU:2, degreeV:2,
    points:grid((i,j) => [+(i !== 2), +(i !== 0), j/2]),
    weights:grid(i => i === 1 ? Math.SQRT1_2 : 1),
});
const corner = await createNurbsSurface(source, {
    degreeU:2, degreeV:2,
    points:grid((i,j) => [i/2,j/2,+(i===2 && j===2)]),
    weights:grid((i,j) => i===2 && j===2 ? 1.5 : 1),
});
const hole = [[[0,0],[1,0],[1,1],[0,1]],[[.375,.375],[.375,.625],[.625,.625],[.625,.375]]];
assert.equal(rows.length,10);
for (const row of rows) {
    const [id,tolerance,passes,error,area,n,m] = row;
    const patch = [plane,cylinder,corner,corner][id];
    const loops = id === 3 ? hole : [];
    const mesh = patch.tessellateAdaptive({loops,tolerance,maxFaces:m});
    assert.equal(mesh.passes,passes);
    assert.ok(mesh.maxDeviation <= tolerance && Math.abs(mesh.maxDeviation-error) < 2e-15);
    assert.ok(Math.abs(mesh.area-area) < 1e-13);
    assert.equal(mesh.positions.length,n*3);
    assert.equal(mesh.uv.length,n*2);
    for (let i=0;i<n;i++) {
        const k = 7+5*i;
        assert.equal(mesh.uv[2*i],row[k]);
        assert.equal(mesh.uv[2*i+1],row[k+1]);
        for (let j=0;j<3;j++) assert.ok(Math.abs(mesh.positions[i*3+j]-row[k+2+j]) < 2e-15);
    }
    assert.deepEqual([...mesh.indices],row.slice(7+5*n));
    assert.throws(() => patch.tessellateAdaptive({loops,tolerance,maxFaces:m-1}));
}
for (const tolerance of [0,-1,NaN,Infinity]) assert.throws(() => plane.tessellateAdaptive({tolerance}));
assert.throws(() => corner.tessellateAdaptive({tolerance:.1,loops:[hole[1],hole[0]]}));
const front = corner.tessellateAdaptive({loops:hole,tolerance:.025});
const back = corner.tessellateAdaptive({loops:hole,tolerance:.025,reverse:true});
assert.deepEqual(back.positions,front.positions);
for (let i=0;i<front.indices.length;i+=3) {
    const [a,b,c] = front.indices.subarray(i,i+3);
    assert.deepEqual([...back.indices.subarray(i,i+3)],[a,c,b]);
}
assert.deepEqual(back.normals,front.normals.map(x => -x));

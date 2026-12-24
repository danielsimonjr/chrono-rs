// ChIrrNodeShape::Update using real CDynamicMeshBuffer with the null driver.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createNurbsSurface } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("irrlicht-surface.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const points = [0,1,2].map(i => [0,1,2].map(j => [i-.75, j-.5, (i*j-1)/8]));
const surface = await createNurbsSurface(source, {
    degreeU: 2, degreeV: 2, points, weights: [[1,1,1],[1,2.5,1],[1,1,1]],
});
assert.equal(rows.length, 4);
let old;
for (const [k,row] of rows.entries()) {
    if (k === 2) surface.setControl(1,1,[.25,.5,2]);
    const wireframe = k === 1 || k === 2;
    const resolution = k < 2 ? [2,1] : [3,3];
    const color = k < 2 ? [.25,.5,.75] : [.125,.375,1];
    const view = surface.irrlichtSurface({wireframe,resolution,color});
    assert.deepEqual([k,...view.resolution,+view.wireframe,+view.lighting,+view.backfaceCulling,
        view.positions.length/3,view.indices.length,...view.bounds.min,...view.bounds.max], row.slice(0,14));
    assert.equal(view.normals.length, view.positions.length);
    let offset = 14;
    for (let i = 0; i < view.positions.length; i += 3) {
        for (const x of view.positions.subarray(i,i+3)) assert.equal(x, row[offset++]);
        for (const x of view.normals.subarray(i,i+3)) assert.equal(x, row[offset++]);
        assert.equal(view.argb, row[offset++]);
    }
    assert.deepEqual(Array.from(view.indices), row.slice(offset));
    if (!k) old = view;
}
assert.equal(old.bounds.max[2], .375);
assert.ok(Math.abs(old.positions[3*22+2]) < 1e-16);
const before = surface.evaluate(.5,.5);
assert.throws(() => surface.setControl(1,1,[1,2,3],0));
assert.throws(() => surface.setControl(2**32,0,[1,2,3]));
assert.deepEqual(surface.evaluate(.5,.5), before);
surface.setControl(1,1,[.25,.5,2],1);
assert.equal(surface.evaluate(.5,.5)[2],.5);
assert.equal(surface.irrlichtSurface().positions.length, 3*21*21);
assert.throws(() => surface.irrlichtSurface({resolution:[0,2]}));
assert.throws(() => surface.irrlichtSurface({resolution:[65536,65536]}));
assert.throws(() => surface.irrlichtSurface({color:[0,0,1.01]}));

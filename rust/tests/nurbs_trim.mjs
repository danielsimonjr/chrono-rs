// Compare patch samples to Chrono_core and the aperture to OpenCascade.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createNurbsSurface } from "../web/chrono.mjs";

const wasm = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = async name => (await readFile(new URL(name, import.meta.url), "utf8"))
    .trim().split("\n").map(s => s.split(",").map(Number));
const demo = await createNurbsSurface(wasm, {
    degreeU: 3, degreeV: 1, points: [
        [[1,2,3], [1,2,1]], [[1,3,3], [1,3,1]], [[2,3,3], [3,3,1]], [[2,4,3], [2,4,1]],
    ],
});
const cylinder = await createNurbsSurface(wasm, {
    degreeU: 2, degreeV: 1, points: [
        [[1,0,0], [1,0,2]], [[1,1,0], [1,1,2]], [[0,1,0], [0,1,2]],
    ],
    weights: [[1,1], [Math.SQRT1_2, Math.SQRT1_2], [1,1]],
});
const square = (a, b) => [[a,a],[b,a],[b,b],[a,b]];
const loops = [square(0,1), square(.25,.75)];
const samples = await rows("nurbs-trim.csv");
assert.equal(samples.length, 529);
for (const [id,u,v,...ref] of samples) {
    const patch = id === 0 ? demo : cylinder;
    patch.evaluate(u,v).forEach((x,i) => assert.ok(Math.abs(x-ref[i]) < 2e-14));
    patch.normal(u,v).forEach((x,i) => assert.ok(Math.abs(x-ref[i+3]) < 2e-7));
}
for (const [id, patch, opts, count] of [[0,demo,{ levels: 4 },289], [1,cylinder,{ loops, levels: 2 },80]]) {
    const t = patch.tessellate(opts);
    const back = patch.tessellate({ ...opts, reverse: true });
    assert.equal(t.closed, false);
    assert.equal(t.positions.length, count*3);
    assert.equal(t.uv.length, count*2);
    assert.deepEqual(t.positions, back.positions);
    assert.deepEqual(t.uv, back.uv);
    for (let i = 0; i < count; i++) {
        const [u,v] = t.uv.subarray(2*i, 2*i+2);
        const r = samples.find(([caseId,x,y]) => caseId === id && x === u && y === v);
        assert.ok(r);
        for (let j = 0; j < 3; j++) {
            assert.ok(Math.abs(t.positions[3*i+j]-r[3+j]) < 2e-14);
            assert.ok(Math.abs(t.normals[3*i+j]-r[6+j]) < 2e-7);
            assert.equal(t.normals[3*i+j], -back.normals[3*i+j]);
        }
    }
    for (let i = 0; i < t.indices.length; i += 3) {
        const [a,b,c] = t.indices.subarray(i,i+3);
        assert.deepEqual([...back.indices.subarray(i,i+3)], [a,c,b]);
    }
}

// Radial intersection from (0,0,z) along (x,y,0). Project the triangles
// onto a transverse plane and interpolate the distance at the origin.
function nearest({ positions: p, indices }, x, y, z) {
    let t = Infinity;
    for (let i = 0; i < indices.length; i += 3) {
        const a = 3*indices[i], b = 3*indices[i+1], c = 3*indices[i+2];
        const orient = (j,k) => (x*p[j+1]-y*p[j])*(p[k+2]-z) - (x*p[k+1]-y*p[k])*(p[j+2]-z);
        const u = orient(b,c), v = orient(c,a), w = orient(a,b);
        if (Math.min(u,v,w) < 0 && Math.max(u,v,w) > 0) continue;
        if (u+v+w === 0) continue;
        const d = j => x*p[j]+y*p[j+1];
        t = Math.min(t, (u*d(a)+v*d(b)+w*d(c))/(u+v+w));
    }
    return t;
}
const mesh = cylinder.tessellate({ loops, levels: 6 });
assert.equal(mesh.indices.length, 32768*3);
const rays = await rows("cascade-trim.csv");
assert.equal(rays.length, 6);
for (const [area,triArea,,,x,y,z,count,t] of rays) {
    assert.ok(Math.abs(mesh.area-area) < 1e-5);
    assert.ok(Math.abs(mesh.area-triArea) < 3e-4);
    const hit = nearest(mesh,x,y,z);
    assert.ok(count ? Math.abs(hit-t) < 1e-4 : hit === Infinity);
}
for (const opts of [
    { loops: [[...loops[0], [0,0]]] }, { loops: [square(0,1.5)] },
    { loops: [square(0,1),square(.25,.75),square(.4,.6)] },
    { loops: [square(0,.5),square(.75,.9)] }, { loops: [square(0,1),square(0,.5)] },
    { loops: [[[0,0],[1,1],[0,1],[1,0]]] }, { loops: [square(NaN,1)] },
    { loops, levels: 7 }, { levels: .5 }, { levels: -1 }, { reverse: 1 },
]) assert.throws(() => cylinder.tessellate(opts), RangeError);
assert.deepEqual(mesh, cylinder.tessellate({ loops, levels: 6 }));

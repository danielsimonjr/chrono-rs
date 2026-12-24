// Run in the directory holding box/ and cylinder/ from mesh-refresh.sh.
// node mesh-refresh-wasm.mjs /path/to/wasm-runtime
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { resolve } from "node:path";
import { pathToFileURL } from "node:url";

const runtime = pathToFileURL(resolve(process.argv[2]) + "/");
const { createSystem } = await import(new URL("chrono.mjs", runtime));
const world = await createSystem(await readFile(new URL("chrono_rs.wasm", runtime)));
const rows = async path => (await readFile(path, "utf8")).trim().split(/\r?\n/).slice(1);
const f = Math.fround;
const xyz = (t,i) => t.slice(i,i+3);

// Use the recorded Bullet matrix to verify the world coordinates independently
// of the API, which receives the original double-precision quaternion.
function transform(t, base, local) {
    return [0, 1, 2].map(i => {
        const product = j => f(t[base+3*i+j] * t[local+j]);
        const dot = f(f(product(0) + product(1)) + product(2));
        return f(dot + t[base+9+i]);
    });
}

function equalVec(actual, expected, label) {
    assert.ok(actual.length === 3 && actual.every((v,i) => v === expected[i]),
        label + " got " + actual + " expected " + expected);
}

for (const shape of ["box", "cylinder"]) {
    const poses = (await rows(shape + "/raw.csv")).map(line => {
        const x = line.split(",").slice(1).map(Number);
        assert.ok(x.every(Number.isFinite) && x.length === 23 + 11*x[22]);
        const primitive = {position:xyz(x,7), orientation:x.slice(13,17)};
        const mesh = {position:[0,0,0], orientation:[1,0,0,0]};
        // The compound floor at the seam always comes first in the manifold.
        const [a,b] = x[0] && !x[5] ? [primitive, mesh] : [mesh, primitive];
        return {a,b,expected:x[22],reported:0};
    });
    assert.equal(poses.length, 2880);
    const trace = await rows(shape + "/trace.csv");
    assert.equal(trace.length, shape === "box" ? 2208 : 2175);
    let retained = 0, reported = 0, last = 0, ordinal = 0;
    for (const line of trace) {
        const t = line.split(",").map(Number);
        assert.ok(t.length === 48 && t.every(Number.isFinite) && t[0] >= last);
        if (last !== t[0]) { last = t[0]; ordinal = 0; }
        assert.equal(t[1],ordinal++);
        const pose = poses[t[0]-1], {a,b} = pose;
        const label = shape + " trial " + t[0] + " ordinal " + t[1];
        equalVec(a.position.map(f),xyz(t,33),label);
        equalVec(b.position.map(f),xyz(t,45),label);
        const point = world.manifoldPointFromWorld(xyz(t,18), xyz(t,21), xyz(t,15), a, b);
        equalVec(point.localA,xyz(t,9),label);
        equalVec(point.localB,xyz(t,12),label);
        equalVec(point.normalOnB,xyz(t,15),label);
        const result = world.refreshManifoldPoint(point,a,b,t[2],t[8]);
        equalVec(result.pointA,transform(t,24,9),label);
        equalVec(result.pointB,transform(t,36,12),label);
        assert.ok(result.distance === t[4] && result.transverseSquared === t[5],label);
        assert.equal(result.retained,t[7] === 0,label);
        assert.equal(t[6],result.retained ? 2 : 0,label);
        assert.equal(result.reported,result.retained && t[4] < t[8],label);
        if (result.retained) retained++;
        if (result.reported) { pose.reported++; reported++; }
    }
    for (const [i,p] of poses.entries()) assert.equal(p.reported,p.expected,shape+" trial "+(i+1));
    console.log({shape,trials:poses.length,started:trace.length,retained,reported});
}

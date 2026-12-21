import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { meshSweep } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(process.argv[2] ??
    "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("mesh-sweep.csv", import.meta.url), "utf8");
const query = (...args) => meshSweep(source, ...args);
let hits = 0, misses = 0, peak = 0;
for (const row of csv.trim().split("\n")) {
    const values = row.split(",").map(Number);
    assert.equal(values.length, 35);
    const patches = [0, 12].map(i => ({
        positions: new Float64Array(values.slice(i, i + 12)),
        indices: new Uint32Array([0, 1, 2, 1, 3, 2]),
    }));
    const travel = [values.slice(24, 27), values.slice(27, 30)];
    for (const [a, b] of [[0, 1], [1, 0]]) {
        const hit = await query(patches[a], patches[b], [travel[a], travel[b]], [values[30+a], values[30+b]]);
        if (values[32] === -1) {
            assert.equal(hit, null);
            ++misses;
        } else {
            assert.deepEqual(hit.faces, [values[33+a], values[33+b]]);
            peak = Math.max(peak, Math.abs(hit.fraction - values[32]));
            ++hits;
        }
    }
}
assert.deepEqual([hits, misses], [140, 52]);
assert.ok(peak < 1e-11);

const zero = [0, 0, 0];
const floor = { vertices: [zero, [1, 0, 0], [0, 1, 0], [1, 1, 0]], triangles: [[0, 1, 2], [1, 3, 2]] };
const tip = { vertices: [zero, [1, 0, 1], [0, 1, 1]], triangles: [[0, 1, 2]], rotation: [0, 0, 0, 1] };
const cross = (z, dz) => query(floor, { ...tip, position: [.5, .5, z] }, [zero, [0, 0, dz]], [1/32, 1/32]);
assert.equal(await cross(4096, 0), null);
assert.equal(await cross(-4096, 0), null);
assert.deepEqual(await cross(4096, -8192), { fraction: .5 - 1/131072, faces: [0, 0] });
assert.deepEqual(await cross(1, -.9375), { fraction: 1, faces: [0, 0] });
assert.deepEqual(await cross(-.125, 1), { fraction: 0, faces: [0, 0] });

// A time-slab miss despite the collision of the two swept spatial boxes.
const patch = { ...floor, position: [2, 4, 0] };
assert.equal(await query(floor, patch, [zero, [-8, -4, 0]], [.125, 0]), null);

const strip = tri => {
    const vertices = [], triangles = [];
    for (let i = 255; i >= 0; --i) {
        const k = vertices.length;
        for (const [x, y, z] of tri) vertices.push([x + 4*i, y, z]);
        triangles.push([k, k+1, k+2]);
    }
    return { vertices, triangles, position: [1e20, 1e20, 1e20], rotation: [.5, .5, .5, .5] };
};
const edgeA = strip([[-1, 0, 0], [1, 0, 0], [0, 1, -1]]);
const edgeB = strip([[0, -1, 1], [0, 1, 1], [1, 0, 2]]);
assert.deepEqual(await query(edgeA, edgeB, [[1, 0, 0], [-1, 0, 0]], [0, .25]),
    { fraction: .375, faces: [0, 0] });

for (const bad of [{ rotation: [0, 0, 0, 0] }, { position: [0, NaN, 1] },
    { triangles: [[0, 0, 1]] }, { triangles: [[0, 1, 3]] }]) {
    await assert.rejects(query(floor, { ...tip, ...bad }, [zero, zero], [.25, 0]));
}
for (const radii of [[0, 0], [-.25, .5], [Infinity, 1]]) {
    await assert.rejects(query(floor, tip, [zero, zero], radii));
}
console.log({ hits, misses, peak });

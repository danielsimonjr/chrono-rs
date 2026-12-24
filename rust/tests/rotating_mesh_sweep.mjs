import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { rotatingMeshSweep } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(process.argv[2] ??
    "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const query = (...args) => rotatingMeshSweep(source, ...args);
const csv = await readFile(new URL("rotating-mesh-sweep.csv", import.meta.url), "utf8");
let hits = 0, misses = 0, peak = 0;
for (const row of csv.trim().split("\n")) {
    const values = row.split(",").map(Number);
    assert.equal(values.length, 55);
    const p = i => values.slice(i, i + 3);
    const meshes = [0, 1].map(i => ({
        positions: new Float64Array(values.slice(12*i, 12*i+12)),
        indices: new Uint32Array([0, 1, 2, 1, 3, 2]),
        position: p(24+7*i),
        rotation: values.slice(27+7*i, 31+7*i),
    }));
    for (const [a, b] of [[0, 1], [1, 0]]) {
        const hit = await query(meshes[a], meshes[b], [p(38+3*a), p(38+3*b)], [p(44+3*a), p(44+3*b)],
            [values[50+a], values[50+b]], 1e-10);
        const expected = values[52];
        if (expected === -1) {
            assert.equal(hit, null);
            ++misses;
        } else {
            const { lower, upper, faces } = hit;
            assert.deepEqual(faces, [values[53+a], values[53+b]]);
            assert.ok(lower >= 0 && lower <= upper && upper <= 1 && upper - lower <= 1e-10);
            assert.ok(lower <= expected + 1e-13 && upper >= expected - 1e-13);
            peak = Math.max(peak, Math.abs(upper - expected));
            ++hits;
        }
    }
}
assert.deepEqual([hits, misses], [178, 14]);

const zero = [0, 0, 0], still = [zero, zero], radii = [.0625, .0625];
const tau = 2 * Math.PI, rotation = [0, 0, 16*tau], depth = 1/65536;
const wall = { vertices: [[0, -4, -4], [0, 4, -4], [0, 0, 4]], triangles: [[0, 1, 2]] };
const blade = { vertices: [[1, 0, 0], [.5, 0, .25], [.5, 0, -.25], [.5, 0, 0]],
    triangles: [[0, 1, 3], [0, 3, 2]], position: [1.125-depth, 0, 0] };
const expected = Math.acos(depth-1)/(16*tau);
for (const hit of [await query(wall, blade, still, [zero, rotation], radii),
    await query(blade, wall, still, [rotation, zero], radii)]) {
    assert.deepEqual(hit.faces, [0, 0]);
    assert.ok(hit.lower <= expected && expected <= hit.upper && hit.upper-hit.lower <= 1e-9);
}
assert.equal(await query(wall, blade, still, still, radii), null);
const unresolved = { code: "SWEEP_NON_CONVERGENCE" };
await assert.rejects(query(wall, blade, still, [zero, rotation], radii, 1e-20), unresolved);
await assert.rejects(query(wall, blade, still, [zero, rotation], radii, 0), RangeError);
await assert.rejects(query(wall, blade, still, [zero, [0, 0, 1e7]], radii), RangeError);
await assert.rejects(query(wall, { ...blade, triangles: [[0, 0, 1]] }, still, still, radii), RangeError);

// The paths coincide over a turn, but the patches always have opposite phases.
const patch = { vertices: [[1, 0, 0], [2, 0, 0], [1, 0, 1], [2, 0, 1]], triangles: [[0, 1, 2], [1, 3, 2]] };
assert.equal(await query(patch, { ...patch, rotation: [0, 0, 0, 1] }, still, [rotation, rotation], radii), null);

// A numerically unresolved future grazing pass must not allow a later
// provisional hit, or hide a contact already present at time zero.
const trial = (tip, both) => query(wall, {
    vertices: [[tip, 0, 0], [.5, 0, .25], [.5, 0, -.25], [0, 1, 0], [0, .5, .25], [0, .5, -.25]],
    triangles: both ? [[0, 1, 2], [3, 4, 5]] : [[0, 1, 2]], position: [1.125+1e-14, 0, 0],
}, still, [zero, [0, 0, Math.PI]], radii);
assert.ok((await trial(1.25, false)).lower > .5);
await assert.rejects(trial(1.25, true), unresolved);
assert.deepEqual(await trial(-1.25, true), { lower: 0, upper: 0, faces: [0, 0] });
console.log({ hits, misses, peak });

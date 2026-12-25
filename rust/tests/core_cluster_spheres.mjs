// Replay core-cluster-spheres.csv through Wasm: clusterOfSpheres (ChBodyEasyClusterOfSpheres) mass, inertia and
// sphere centers relative to the barycenter, as core_cluster_spheres.rs does. Tolerance 1e-13 times the larger of 1
// and the magnitude of the reference value, as there.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { clusterOfSpheres, createSystem } from "../web/chrono.mjs";

const TOLERANCE = 1e-13;
const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("core-cluster-spheres.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 5);
const positions = [
    [[0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1]],
    [[0.1, -0.2, 0.3], [0.4, 0.5, -0.6], [-0.7, 0.8, 0.9], [1.1, -1.2, 1.3]],
    [[2, 2, 2], [2.5, 2, 2], [2, 2.5, 2], [2.25, 2.25, 2.75]],
    [[0, 0, 0], [0, 0, 0], [0.3, 0.1, -0.2], [-0.3, -0.1, 0.2]],
    [[-5, 1, 0.5], [-4.2, 1.3, 0.1], [-4.9, 0.4, 0.8], [-5.6, 1.9, -0.3]],
];
const radii = [[0.5, 0.25, 0.25, 0.25], [0.1, 0.2, 0.3, 0.4], [0.3, 0.3, 0.3, 0.3], [0.2, 0.2, 0.1, 0.1],
    [0.45, 0.15, 0.35, 0.05]];
const spheres = k => positions[k].map((position, i) => ({ position, radius: radii[k][i] }));
let worst = 0;
for (const r of rows) {
    const c = await clusterOfSpheres(module, spheres(r[0]), r[1]);
    const actual = [c.mass, ...c.inertia.flat(), ...c.offsets.flatMap((p, i) => [...p, radii[r[0]][i]])];
    assert.equal(actual.length + 2, r.length);
    actual.forEach((a, k) => {
        const e = r[2 + k];
        const error = Math.abs(a - e) / Math.max(1, Math.abs(e));
        worst = Math.max(worst, error);
        assert.ok(error <= TOLERANCE, `case ${r[0]} value ${k + 2}: ${a} vs ${e}`);
    });
}
// The body takes the mass and the tensor; invalid clusters are refused.
const c = await clusterOfSpheres(module, spheres(1), 7800);
const world = await createSystem(module, [0, 0, 0]);
const body = world.addBody({ mass: c.mass, position: [1, 2, 3], inertia: c.inertiaDiagonal, inertiaXY: c.inertiaXY });
const { inertia: tensor } = world.inertiaTensors(body);
const trace = m => m[0][0] + m[1][1] + m[2][2];
assert.ok(Math.abs(trace(tensor) - trace(c.inertia)) < 1e-9 * trace(c.inertia));
await assert.rejects(clusterOfSpheres(module, [], 1), RangeError);
await assert.rejects(clusterOfSpheres(module, spheres(0), 0), RangeError);
await assert.rejects(clusterOfSpheres(module, [{ position: [0, 0, 0], radius: -1 }], 1), RangeError);
await assert.rejects(clusterOfSpheres(module, [{ position: [0, 0, 0], radius: 1, color: 2 }], 1), RangeError);
console.log(`core-cluster-spheres: ${rows.length} clusters, largest scaled error ${worst.toExponential(2)}`);

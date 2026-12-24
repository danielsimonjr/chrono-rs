// Two three-tip rigid supports coupled through one deformable ChElementBar.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMesh } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("fea-static-bodies.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 6);

const tolerance = 1e-10;
// Chrono checks the previous link Jacobians before rotating the reactions
// into the final frame. Trial 2 has a 2.68e-9 N world force imbalance.
const forceTolerance = tolerance;
const mesh = await createMesh(module);
const points = [[0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1]];
const identity = [1, 0, 0, 0];
let poses = [0, 3].map(x => ({ position: [x, 0, 1], rotation: identity }));
const links = poses.flatMap(({ position: [x] }, body) => points.slice(0, 3).map(position => {
    const ids = points.map(([a, b, c], i) => mesh.addNode([x + position[0] + a, position[1] + b, c], i < 3));
    mesh.addTetra(ids, { density: 16, young: 400, poisson: 0.25 });
    return { body, node: ids[3], position, rotation: identity, axes: [true, true, true] };
}));
mesh.addBar(3, 15, { area: 0.25, density: 16, young: 400 });
assert.equal(mesh.bar(0).restLength, 3);

function cross([x, y, z], [u, v, w]) {
    return [y * w - z * v, z * u - x * w, x * v - y * u];
}

function rotate([w, ...axis], vector) {
    const first = cross(axis, vector);
    const second = cross(axis, first);
    return vector.map((v, i) => v + 2 * (w * first[i] + second[i]));
}

for (const [index, row] of rows.entries()) {
    const trial = index + 1;
    assert.deepEqual([row.length, row[0]], [73, trial]);
    const bodies = poses.map((pose, i) => ({
        ...pose, mass: 1, force: i === 0 ? row.slice(1, 4) : [0, 0, 0], torque: [0, 0, 0],
    }));
    const result = mesh.solveStaticBodies(bodies, links, 100, tolerance);
    // Recheck force balance after rotating reactions into the final frame.
    const extra = trial === 2 || trial === 5 ? 1 : 0;
    assert.equal(result.corrections, row[72] + extra, `trial ${trial}`);
    assert.deepEqual(result.forces.map(f => f.length), [3, 3, 3, 3, 3, 3]);
    assert.equal(mesh.time, 0);
    poses = result.poses;
    assert.equal(poses.length, 2);
    const tips = links.map(link => mesh.node(link.node).position);
    const bar = mesh.bar(0);
    if (trial === 3) assert.ok(Math.abs(bar.force) > 0.01);
    const transfer = tips[3].map((v, i) => (v - tips[0][i]) * bar.force / bar.length);

    for (const [body, { position, rotation }] of poses.entries()) {
        const base = 3 * body;
        const reactions = result.forces.slice(base, base + 3);
        const [w, x, y, z] = rotation;
        const local = reactions.map(f => rotate([w, -x, -y, -z], f));
        const state = [...position, ...rotation, ...tips.slice(base, base + 3).flat(),
            ...local.flat(), ...reactions.flat()];
        assert.equal(state.length, 34);
        state.forEach((value, i) => {
            const column = 4 + 34 * body + i;
            assert.ok(Math.abs(value - row[column]) < (i < 16 ? 1e-10 : 3e-9),
                `trial ${trial}, column ${column}: ${value} vs ${row[column]}`);
        });

        // Only the first tip of each body receives a bar force. Its sign
        // reverses between the loaded support and the unloaded support.
        const arms = links.slice(base, base + 3).map(link => rotate(rotation, link.position));
        const moments = arms.map((arm, i) => cross(arm, reactions[i]));
        const internal = arms.map((_, i) => mesh.tetraCorotated(base + i).forces[3]);
        for (const axis of [0, 1, 2]) {
            for (const i of [0, 1, 2]) {
                const barForce = i === 0 ? (body === 0 ? 1 : -1) * transfer[axis] : 0;
                const residual = internal[i][axis] + reactions[i][axis] + barForce;
                assert.ok(Math.abs(residual) <= forceTolerance);
                assert.ok(Math.abs(tips[base + i][axis] - position[axis] - arms[i][axis]) <= tolerance);
            }
            const net = reactions.reduce((sum, f) => sum + f[axis], 0);
            assert.ok(Math.abs(net - bodies[body].force[axis]) <= forceTolerance);
            assert.ok(Math.abs(moments.reduce((sum, m) => sum + m[axis], 0)) <= tolerance);
        }
    }
}

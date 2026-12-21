// EulerImplicitLinearized with a free rigid body linked to three tetrahedral tips.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMesh } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("fea-dynamic-body.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 32);

function cross([x, y, z], [u, v, w]) {
    return [y * w - z * v, z * u - x * w, x * v - y * u];
}

function toLocal([w, x, y, z], vector) {
    const axis = [-x, -y, -z];
    const first = cross(axis, vector);
    const second = cross(axis, first);
    return vector.map((v, i) => v + 2 * (w * first[i] + second[i]));
}

const dt = 1 / 128;
const mesh = await createMesh(module);
mesh.setCorotated(true);
const points = [[0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1]];
const links = points.slice(0, 3).map(position => {
    const ids = points.map((p, i) => mesh.addNode(p.map((v, j) => v + position[j]), i < 3));
    mesh.addTetra(ids, { density: 16, young: 400, poisson: 0.25 });
    return { body: 0, node: ids[3], position, rotation: [1, 0, 0, 0], axes: [true, true, true] };
});
const body = { mass: 2, inertia: [1, 2, 3], force: [1, 2, -0.5], torque: [0, 0, 0] };
let state = { position: [0, 0, 1], rotation: [1, 0, 0, 0], velocity: [0, 0, 0], angularVelocity: [0, 0, 0] };

for (const [index, row] of rows.entries()) {
    const step = index + 1;
    assert.deepEqual([row.length, row[0], row[1]], [51, step, dt * step]);
    // Use the actual incoming lever arms. The linearized constraints
    // permit a small drift from the nominal attachment coordinates.
    const arms = links.map(({ node }) => toLocal(state.rotation,
        mesh.node(node).position.map((v, i) => v - state.position[i])));
    const { states, forces } = mesh.stepChronoBodies(dt, [{ ...body, ...state }], links);
    assert.equal(states.length, 1);
    assert.deepEqual(forces.map(f => f.length), [3, 3, 3]);
    assert.equal(mesh.time, row[1]);
    const [next] = states;
    const tips = links.map(link => mesh.node(link.node));
    // Chrono assembles the constraint Jacobians in the incoming frame.
    const local = forces.map(f => toLocal(state.rotation, f));
    const values = [...next.position, ...next.rotation, ...next.velocity, ...next.angularVelocity,
        ...tips.flatMap(t => t.position), ...tips.flatMap(t => t.velocity), ...local.flat(), ...forces.flat()];
    assert.equal(values.length, 49);
    values.forEach((value, i) => {
        const expected = row[2 + i];
        assert.ok(Math.abs(value - expected) < (i < 31 ? 1e-11 : 1e-9),
            `step ${step}, column ${2 + i}: ${value} vs ${expected}`);
    });

    // The body receives the opposite reactions. Angular momentum and the
    // gyroscopic term are expressed in body axes, translation in world axes.
    const omega = state.angularVelocity;
    const gyro = cross(omega, omega.map((v, i) => body.inertia[i] * v));
    const moments = arms.map((arm, i) => cross(arm, local[i]));
    for (const axis of [0, 1, 2]) {
        const force = forces.reduce((net, f) => net - f[axis], body.force[axis]);
        const torque = moments.reduce((net, m) => net - m[axis], -gyro[axis]);
        const impulse = body.mass * (next.velocity[axis] - state.velocity[axis]);
        const angularImpulse = body.inertia[axis] * (next.angularVelocity[axis] - omega[axis]);
        assert.ok(Math.abs(impulse - dt * force) < 1e-12);
        assert.ok(Math.abs(angularImpulse - dt * torque) < 1e-12);
    }
    state = next;
}

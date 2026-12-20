// Two deformable triangles enter and leave contact with one moving floor.
// Contact order affects the projected solver, so compare without sorting.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMesh } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("fea-bullet-mobile-patches.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 128);

const dt = 1 / 128;
const faces = [[0, 1, 2], [3, 4, 5]];
const radii = [3 / 32, 1 / 32];
const settings = {
    envelopes: [1 / 64, 1 / 128], stabilization: 0.75, maxRecoverySpeed: 1 / 256, maxIterations: 4,
};
const initial = {
    vertices: [[-1, -1, 0], [9 / 8, -1, 0], [-1, 9 / 8, 0], [9 / 8, 9 / 8, 0]],
    faces: [[0, 1, 2], [1, 3, 2]],
    mass: 8, inertia: [2, 2, 2],
    position: [0, 0, 0], rotation: [1, 0, 0, 0], velocity: [0, 0, 0], angularVelocity: [0, 0, 0],
};
const points = [[-3 / 8, 3 / 8, 1 / 8], [3 / 8, -3 / 8, 5 / 32]]
    .flatMap(([x, y, z]) => [[x, y, z], [x + 1 / 4, y, z], [x, y + 1 / 4, z]]);

function rigidFace(body, point) {
    // Recover the index from the incoming floor pose and C++ witness.
    // The two faces share the body-local diagonal x + y = 1/8.
    const [w, x, y, z] = body.rotation;
    const [a, b, c] = point.map((v, j) => v - body.position[j]);
    const u = a + 2 * ((x * y + w * z) * b + (x * z - w * y) * c - (y * y + z * z) * a);
    const v = b + 2 * ((x * y - w * z) * a + (y * z + w * x) * c - (x * x + z * z) * b);
    assert.ok(Math.abs(u + v - 1 / 8) > 1e-6);
    return Number(u + v > 1 / 8);
}

for (const [trial, friction] of [0, 0.5].entries()) {
    const mesh = await createMesh(module);
    points.forEach(p => mesh.addNode(p));
    points.forEach(([x, y, z], i) => {
        const anchor = mesh.addNode([x, y, z + 1], true);
        mesh.addBar(i, anchor, { area: 0.25, density: 16, young: 400, damping: 1 / 64 });
    });
    let body = structuredClone(initial);
    const totals = [0, 0], loaded = [0, 0];
    for (let step = 1; step <= 64; step++) {
        const row = rows[trial * 64 + step - 1];
        const end = 40 + 14 * row[39];
        const label = `mu=${friction}, step ${step}`;
        assert.deepEqual([row.length, ...row.slice(0, 3)], [end + 19, friction, step, step * dt]);
        function compare(column, values, tolerance = 1e-13) {
            values.forEach((value, i) => {
                const expected = row[column + i];
                assert.ok(Math.abs(value - expected) < tolerance,
                    `${label}, field ${column + i}: ${value} vs ${expected}`);
            });
        }

        const lift = step <= 4 ? -8 : step <= 17 ? 24 : -20;
        points.forEach((_, i) => mesh.setLoad(i, [1, 0, i < 3 ? lift : -12]));
        const { body: next, contacts } = mesh.stepRigidMeshTracked(dt, body, faces, radii, friction, settings);
        assert.equal(mesh.time, row[2]);
        assert.equal(contacts.length, row[39], label);
        // Patch 0 leaves, then rejoins behind patch 1 in the contact list.
        const order = contacts.map(hit => hit.face[0] / 3).join("");
        if (step >= 8 && step <= 14) assert.equal(order, "000111", label);
        if (step >= 15 && step <= 40) assert.equal(order, "111", label);
        if (step >= 44 && step <= 54) assert.equal(order, "111000", label);
        for (const [i, hit] of contacts.entries()) {
            const offset = 40 + 14 * i;
            const patch = row[offset];
            assert.deepEqual(hit.face, faces[patch], label);
            assert.equal(hit.rigidFace, rigidFace(body, row.slice(offset + 8, offset + 11)), label);
            compare(offset + 1, hit.force, 4e-12);
            compare(offset + 4, [hit.distance, ...hit.normal, ...hit.pointA, ...hit.pointB]);
            totals[patch]++;
            if (Math.hypot(...hit.force) > 0) loaded[patch]++;
        }
        points.forEach((_, i) => {
            const node = mesh.node(i);
            compare(3 + 6 * i, [...node.position, ...node.velocity]);
        });

        const [floor] = mesh.triangleReactions(contacts, contacts.map(hit => hit.force), next.position);
        compare(end, [...floor.force, ...floor.torque], 4e-12);
        compare(end + 6, [...next.position, ...next.rotation, ...next.velocity, ...next.angularVelocity]);
        floor.force.forEach((f, j) => {
            const impulse = body.mass * (next.velocity[j] - body.velocity[j]);
            assert.ok(Math.abs(impulse - dt * f) < 1e-12, label);
        });
        body = next;
    }
    assert.deepEqual(totals, trial === 0 ? [110, 158] : [110, 156]);
    assert.deepEqual(loaded, trial === 0 ? [33, 62] : [36, 64]);
}

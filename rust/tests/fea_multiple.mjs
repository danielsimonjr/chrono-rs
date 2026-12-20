// A single XYZ patch on two independently moving triangular supports.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMesh } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("fea-bullet-multiple.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 128);

const dt = 1 / 128, faces = [[0, 1, 2]], radii = [3 / 32, 1 / 32];
const settings = {
    envelopes: [1 / 64, 1 / 128], stabilization: 0.75, maxRecoverySpeed: 1 / 256, maxIterations: 4,
};
const a = [-1, -1, 0], b = [9 / 8, -1, 0], c = [-1, 9 / 8, 0], d = [9 / 8, 9 / 8, 0];
const initial = [
    { vertices: [a, b, c], mass: 8, inertia: [2, 2, 2] },
    { vertices: [b, d, c], mass: 12, inertia: [4, 4, 4] },
];

async function truss() {
    const mesh = await createMesh(module);
    const points = [[0, 0, 1 / 8], [1 / 4, 0, 1 / 8], [0, 1 / 4, 1 / 8]];
    points.forEach(p => mesh.addNode(p));
    points.forEach(([x, y, z], i) => {
        const anchor = mesh.addNode([x, y, z + 1], true);
        mesh.addBar(i, anchor, { area: 0.25, density: 16, young: 400, damping: 1 / 64 });
    });
    return mesh;
}

function checkRollback(mesh, bodies) {
    const snapshot = () => [mesh.time, ...faces[0].map(i => mesh.node(i)), ...faces[0].map(i => mesh.bar(i)), bodies];
    const saved = structuredClone(snapshot());
    const [first, second] = bodies;
    for (const invalid of [
        [], Array(257).fill(first), [first, { ...second, mass: 0 }],
        [first, { ...second, inertia: [4, NaN, 4] }], [first, { ...second, rotation: [0, 0, 0, 0] }],
        [first, { ...second, vertices: [a, b, b] }], [first, { ...second, faces }],
    ]) {
        assert.throws(() => mesh.stepRigidTriangles(dt, invalid, faces, radii, 0, settings), RangeError);
        assert.deepEqual(snapshot(), saved);
    }
    for (const args of [
        [dt, bodies, [[0, 1, 6]], radii, 0], [dt, bodies, faces, [0, 0], 0],
        [dt, bodies, faces, radii, -1], [dt, bodies, faces, radii, 0, { maxIterations: 0 }],
        [Number.MAX_VALUE, bodies, faces, radii, 0, settings],
    ]) {
        assert.throws(() => mesh.stepRigidTriangles(...args), RangeError);
        assert.deepEqual(snapshot(), saved);
    }
}

for (const [trial, friction] of [0, 0.5].entries()) {
    const mesh = await truss();
    let bodies = structuredClone(initial);
    const counts = [0, 0], loaded = [0, 0];
    for (let step = 1; step <= 64; step++) {
        const row = rows[trial * 64 + step - 1];
        const end = 22 + 14 * row[21];
        const label = `mu=${friction}, step ${step}`;
        assert.deepEqual([row.length, ...row.slice(0, 3)], [end + 38, friction, step, step * dt]);
        function compare(column, values, tolerance = 1e-13) {
            values.forEach((value, i) => {
                const expected = row[column + i];
                assert.ok(Math.abs(value - expected) < tolerance,
                    `${label}, field ${column + i}: ${value} vs ${expected}`);
            });
        }

        for (const i of faces[0]) mesh.setLoad(i, step <= 32 ? [1, 0, -8] : [0, 0, 8]);
        if (step === 20) checkRollback(mesh, bodies);
        const before = structuredClone(bodies);
        const { bodies: next, contacts } = mesh.stepRigidTriangles(dt, bodies, faces, radii, friction, settings);
        assert.deepEqual(bodies, before);
        assert.equal(mesh.time, row[2]);
        assert.equal(next.length, bodies.length);
        assert.equal(contacts.length, row[21], label);
        for (const i of faces[0]) {
            const node = mesh.node(i);
            compare(3 + 6 * i, [...node.position, ...node.velocity]);
        }
        for (const [i, hit] of contacts.entries()) {
            const offset = 22 + 14 * i;
            assert.equal(hit.bodyIndex, row[offset], label);
            assert.deepEqual(hit.face, faces[0], label);
            compare(offset + 1, hit.force, 2e-12);
            compare(offset + 4, [hit.distance, ...hit.normal, ...hit.pointA, ...hit.pointB]);
            counts[hit.bodyIndex]++;
            if (Math.hypot(...hit.force) > 0) loaded[hit.bodyIndex]++;
        }

        // The floor triangles move independently. Each resultant uses only
        // the witnesses belonging to that support, about its updated center.
        for (const [i, body] of next.entries()) {
            const offset = end + 19 * i;
            const hits = contacts.filter(h => h.bodyIndex === i);
            const [reaction] = mesh.triangleReactions(hits, hits.map(h => h.force), body.position);
            compare(offset, [...reaction.force, ...reaction.torque], 2e-12);
            compare(offset + 6, [...body.position, ...body.rotation, ...body.velocity, ...body.angularVelocity]);
            assert.deepEqual([body.vertices, body.mass, body.inertia],
                [initial[i].vertices, initial[i].mass, initial[i].inertia]);
            reaction.force.forEach((f, j) => {
                const impulse = body.mass * (body.velocity[j] - (bodies[i].velocity?.[j] ?? 0));
                assert.ok(Math.abs(impulse - dt * f) < 1e-13, label);
            });
        }
        bodies = next;
    }
    assert.deepEqual(counts, [44, 88]);
    assert.deepEqual(loaded, [32, 64]);
}

// At the one-body limit both methods should agree, including force sign.
const single = await truss(), list = await truss();
for (const mesh of [single, list]) {
    for (const i of faces[0]) mesh.setLoad(i, [1, 0, -8]);
}
const one = single.stepRigidTriangle(dt, initial[0], faces, radii, 0.5, settings);
const many = list.stepRigidTriangles(dt, [initial[0]], faces, radii, 0.5, settings);
assert.ok(one.contacts.length > 0);
assert.deepEqual(many.bodies, [one.body]);
assert.deepEqual(many.contacts, one.contacts.map(hit => ({ ...hit, bodyIndex: 0 })));

// A single XYZ patch on two independently moving triangular supports.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMesh } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const dt = 1 / 128, faces = [[0, 1, 2]], radii = [3 / 32, 1 / 32];
const settings = {
    envelopes: [1 / 64, 1 / 128], stabilization: 0.75, maxRecoverySpeed: 1 / 256, maxIterations: 4,
};
const a = [-1, -1, 0], b = [9 / 8, -1, 0], c = [-1, 9 / 8, 0], d = [9 / 8, 9 / 8, 0];
const initial = [
    { vertices: [a, b, c], mass: 8, inertia: [2, 2, 2] },
    { vertices: [b, d, c], mass: 12, inertia: [4, 4, 4] },
];

const compound = [
    { ...initial[0], vertices: [a, b, c, d], faces: [[0, 1, 2], [1, 3, 2]] },
    { ...initial[1], vertices: [a, b, c, d].map(([x, y, z]) => [x, y - 1 / 8, z]), faces: [[0, 1, 3], [0, 3, 2]] },
];

// Inverse-rotate a world witness into its support's incoming frame.
function localWitness({ position = [0, 0, 0], rotation = [1, 0, 0, 0] }, point) {
    const [w, ...axis] = rotation;
    const cross = ([x, y, z], [u, v, t]) => [y * t - z * v, z * u - x * t, x * v - y * u];
    const r = point.map((value, i) => value - position[i]);
    const s = cross(axis, r);
    return cross(axis, s).map((value, i) => r[i] + 2 * (value - w * s[i]));
}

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

function checkRollback(mesh, bodies, advance) {
    const snapshot = () => [mesh.time, ...faces[0].map(i => mesh.node(i)), ...faces[0].map(i => mesh.bar(i)), bodies];
    const saved = structuredClone(snapshot());
    const [first, second] = bodies;
    for (const invalid of [
        [], Array(257).fill(first), [first, { ...second, mass: 0 }],
        [first, { ...second, inertia: [4, NaN, 4] }], [first, { ...second, rotation: [0, 0, 0, 0] }],
        [first, { ...second, vertices: [a, b, b] }],
        ...(second.faces ? [
            [first, { ...second, faces: [] }],
            [first, { ...second, faces: [[0, 1, 4]] }],
            [first, { ...second, faces: [[0, 1, 3], [3, 1, 0]] }],
            [first, initial[1]],
        ] : [[first, { ...second, faces }]]),
    ]) {
        assert.throws(() => advance(dt, invalid, faces, radii, 0, settings), RangeError);
        assert.deepEqual(snapshot(), saved);
    }
    for (const args of [
        [dt, bodies, [[0, 1, 6]], radii, 0], [dt, bodies, faces, [0, 0], 0],
        [dt, bodies, faces, radii, -1], [dt, bodies, faces, radii, 0, { maxIterations: 0 }],
        [Number.MAX_VALUE, bodies, faces, radii, 0, settings],
    ]) {
        assert.throws(() => advance(...args), RangeError);
        assert.deepEqual(snapshot(), saved);
    }
}

async function replay(file, supports, trial, rows) {
    const friction = trial / 2;
    const indexed = supports[0].faces !== undefined;
    const mesh = await truss();
    const advance = indexed ? mesh.stepRigidMeshes : mesh.stepRigidTriangles;
    let bodies = structuredClone(supports);
    const counts = [0, 0], loaded = [0, 0];
    for (let step = 1; step <= 64; step++) {
        const row = rows[trial * 64 + step - 1];
        const end = 22 + 14 * row[21];
        const label = `${file} mu=${friction}, step ${step}`;
        assert.deepEqual([row.length, ...row.slice(0, 3)], [end + 38, friction, step, step * dt]);
        function compare(column, values, tolerance = 1e-13) {
            values.forEach((value, i) => {
                const expected = row[column + i];
                assert.ok(Math.abs(value - expected) < tolerance,
                    `${label}, field ${column + i}: ${value} vs ${expected}`);
            });
        }

        for (const i of faces[0]) mesh.setLoad(i, step <= 32 ? [1, 0, -8] : [0, 0, 8]);
        if (step === 20) checkRollback(mesh, bodies, advance);
        const before = structuredClone(bodies);
        const { bodies: next, contacts } = advance(dt, bodies, faces, radii, friction, settings);
        assert.deepEqual(bodies, before);
        assert.equal(mesh.time, row[2]);
        assert.equal(next.length, bodies.length);
        assert.equal(contacts.length, row[21], label);
        if (indexed && step === 1) {
            assert.deepEqual(contacts.map(h => [h.bodyIndex, h.rigidFace]),
                [[1, 1], [1, 1], [1, 0], [0, 1], [0, 1], [0, 0]]);
        }
        for (const i of faces[0]) {
            const node = mesh.node(i);
            compare(3 + 6 * i, [...node.position, ...node.velocity]);
        }
        for (const [i, hit] of contacts.entries()) {
            const offset = 22 + 14 * i;
            assert.equal(hit.bodyIndex, row[offset], label);
            assert.deepEqual(hit.face, faces[0], label);
            if (indexed) {
                // The C++ callback reports only the body ID. Recover the face
                // from the reference witness and the support's local diagonal.
                const [x, y] = localWitness(bodies[hit.bodyIndex], row.slice(offset + 8, offset + 11));
                const side = hit.bodyIndex === 0 ? x + y - 1 / 8 : 1 / 8 - x + y;
                assert.ok(Math.abs(side) > 0.05, label);
                assert.equal(hit.rigidFace, Number(side > 0), label);
            }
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
            assert.deepEqual([body.vertices, body.faces, body.mass, body.inertia],
                [supports[i].vertices, supports[i].faces, supports[i].mass, supports[i].inertia]);
            reaction.force.forEach((f, j) => {
                const impulse = body.mass * (body.velocity[j] - (bodies[i].velocity?.[j] ?? 0));
                assert.ok(Math.abs(impulse - dt * f) < 1e-13, label);
            });
        }
        bodies = next;
    }
    const expectedCounts = indexed ? [[139, 153], [141, 154]][trial] : [44, 88];
    assert.deepEqual(counts, expectedCounts);
    assert.deepEqual(loaded, indexed ? [96, 96] : [32, 64]);
}

for (const [file, supports] of [["fea-bullet-multiple.csv", initial], ["fea-bullet-multiple-compound.csv", compound]]) {
    const csv = await readFile(new URL(file, import.meta.url), "utf8");
    const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
    assert.equal(rows.length, 128);
    for (const trial of [0, 1]) await replay(file, supports, trial, rows);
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

// Different per-body record lengths must preserve both local indices.
const mixed = await truss();
const supports = [{ ...initial[0], faces }, compound[1]];
const result = mixed.stepRigidMeshes(dt, supports, faces, radii, 0, settings);
assert.deepEqual(result.contacts.map(h => [h.bodyIndex, h.rigidFace]),
    [[1, 1], [1, 1], [1, 0], [0, 0]]);
for (const [i, body] of result.bodies.entries()) {
    assert.deepEqual(body.vertices, supports[i].vertices);
    assert.deepEqual(body.faces, supports[i].faces);
}

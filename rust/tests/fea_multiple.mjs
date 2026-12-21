// One or two XYZ patches on two independently moving triangular supports.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMesh } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const dt = 1 / 128, faces = [[0, 1, 2]], radii = [3 / 32, 1 / 32];
const settings = {
    envelopes: [1 / 64, 1 / 128], stabilization: 0.75, maxRecoverySpeed: 1 / 256, maxIterations: 4,
};
const materials = [
    { friction: 0.05, restitution: 0.6 },
    { friction: 0.5, restitution: 0.25 },
    { friction: 0.35, restitution: 0.4 },
];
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

async function truss(self = false) {
    const mesh = await createMesh(module);
    const points = [[0, 0, 1 / 8], [1 / 4, 0, 1 / 8], [0, 1 / 4, 1 / 8]];
    if (self) points.push(...points.map(([x, y, z]) => [x + 1 / 32, y + 1 / 32, z + 1 / 16]));
    points.forEach(p => mesh.addNode(p));
    points.forEach(([x, y, z], i) => {
        const anchor = mesh.addNode([x, y, z + 1], true);
        mesh.addBar(i, anchor, { area: 0.25, density: 16, young: 400, damping: 1 / 64 });
    });
    return mesh;
}

function checkRollback(mesh, bodies, advance, faces, input, options) {
    const ids = faces.flat();
    const snapshot = () => [mesh.time, ...ids.map(i => mesh.node(i)), ...ids.map(i => mesh.bar(i)), bodies];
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
        assert.throws(() => advance(dt, invalid, faces, radii, input, options), RangeError);
        assert.deepEqual(snapshot(), saved);
    }
    if (Array.isArray(input)) {
        const [left, right, skin] = input;
        for (const invalid of [
            0.5, [left, right], [...input, skin], [left, null, skin],
            [left, right, { friction: 0.35 }], [left, { restitution: 0.25 }, skin],
            [left, { ...right, friction: -1 }, skin], [{ ...left, friction: Infinity }, right, skin],
            [left, right, { ...skin, restitution: NaN }], [left, { ...right, restitution: 1.1 }, skin],
            [{ ...left, restitution: -0.1 }, right, skin], [left, right, { ...skin, extra: true }],
        ]) {
            assert.throws(() => advance(dt, bodies, faces, radii, invalid, options), RangeError);
            assert.deepEqual(snapshot(), saved);
        }
        for (const extra of [{ restitution: 0 }, { restitution: undefined }, { bounceThreshold: -1 }]) {
            assert.throws(() => advance(dt, bodies, faces, radii, input, { ...options, ...extra }), RangeError);
            assert.deepEqual(snapshot(), saved);
        }
    }
    for (const args of [
        [dt, bodies, [[0, 1, 2 * ids.length]], radii, input], [dt, bodies, faces, [0, 0], input],
        [dt, bodies, faces, radii, -1], [dt, bodies, faces, radii, input, { maxIterations: 0 }],
        [Number.MAX_VALUE, bodies, faces, radii, input, options],
    ]) {
        assert.throws(() => advance(...args), RangeError);
        assert.deepEqual(snapshot(), saved);
    }
}

async function replay({ file, supports, method, self, separate }, rows, trial) {
    const friction = separate ? materials[2].friction : trial / 2;
    const input = separate ? materials : friction;
    const options = separate ? { ...settings, bounceThreshold: 1 / 256 } : settings;
    const indexed = supports[0].faces !== undefined;
    const mesh = await truss(self);
    const advance = mesh[method];
    const patches = self ? [...faces, [3, 4, 5]] : faces;
    const ids = patches.flat();
    const start = self ? 40 : 22, stride = self ? 15 : 14;
    let bodies = structuredClone(supports);
    const counts = self ? [0, 0, 0] : [0, 0], loaded = counts.slice();
    for (let step = 1; step <= 64; step++) {
        const row = rows[trial * 64 + step - 1];
        const end = start + stride * row[start - 1];
        const label = `${file} mu=${friction}, step ${step}`;
        assert.deepEqual([row.length, ...row.slice(0, 3)], [end + 38, friction, step, step * dt]);
        function compare(column, values, tolerance = 1e-13) {
            values.forEach((value, i) => {
                const expected = row[column + i];
                assert.ok(Math.abs(value - expected) < tolerance,
                    `${label}, field ${column + i}: ${value} vs ${expected}`);
            });
        }

        for (const i of ids) mesh.setLoad(i, step <= 32 ? [1, 0, i < 3 ? -8 : -16] : [0, 0, 8]);
        if (step === 20) checkRollback(mesh, bodies, advance, patches, input, options);
        const before = structuredClone(bodies);
        const { bodies: next, contacts, selfContacts = [] } = advance(dt, bodies, patches, radii, input, options);
        assert.deepEqual(bodies, before);
        assert.equal(mesh.time, row[2]);
        assert.equal(next.length, bodies.length);
        assert.equal(contacts.length + selfContacts.length, row[start - 1], label);
        if (indexed && !self && step === 1) {
            assert.deepEqual(contacts.map(h => [h.bodyIndex, h.rigidFace]),
                [[1, 1], [1, 1], [1, 0], [0, 1], [0, 1], [0, 0]]);
        }
        for (const i of ids) {
            const node = mesh.node(i);
            compare(3 + 6 * i, [...node.position, ...node.velocity]);
        }
        // The C++ callback interleaves two lists. Compare both in report
        // order, including the forces produced by their shared solve.
        let rigidIndex = 0, selfIndex = 0;
        for (let base = start; base < end; base += stride) {
            const support = row[base], patch = self ? row[base + 1] : 0;
            const offset = base + stride - 13;
            const hit = support === 2 ? selfContacts[selfIndex++] : contacts[rigidIndex++];
            assert.ok(hit, label);
            if (support === 2) {
                assert.equal(patch, 1);
                assert.deepEqual([hit.first, hit.second], patches, label);
                assert.equal(hit.friction, separate ? Math.fround(friction) : friction);
            } else {
                assert.equal(hit.bodyIndex, support, label);
                assert.deepEqual(hit.face, patches[patch], label);
                if (indexed) {
                    // Recover the rigid face from the reference witness and local diagonal.
                    const [x, y] = localWitness(bodies[support], row.slice(offset + 7, offset + 10));
                    const side = support === 0 ? x + y - 1 / 8 : 1 / 8 - x + y;
                    assert.ok(Math.abs(side) > 0.05, label);
                    assert.equal(hit.rigidFace, Number(side > 0), label);
                }
            }
            if (separate) {
                // Chrono takes the minimum of the two float coefficients.
                const mu = Math.fround(Math.min(materials[support].friction, friction));
                const normal = hit.force.reduce((sum, f, j) => sum + f * hit.normal[j], 0);
                const tangent = Math.hypot(...hit.force.map((f, j) => f - normal * hit.normal[j]));
                assert.ok(normal >= 0 && tangent <= normal * mu + 1e-12, label);
            }
            compare(offset, hit.force, 2e-12);
            compare(offset + 3, [hit.distance, ...hit.normal, ...hit.pointA, ...hit.pointB]);
            counts[support]++;
            if (Math.hypot(...hit.force) > 0) loaded[support]++;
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
    if (separate) {
        assert.deepEqual(counts, [172, 189, 88]);
        assert.deepEqual(loaded, [31, 88, 28]);
        return;
    }
    if (self) {
        assert.deepEqual(counts, [[187, 197, 67], [189, 197, 64]][trial]);
        assert.deepEqual(loaded, [[86, 98, 33], [87, 101, 33]][trial]);
        return;
    }
    const expectedCounts = indexed ? [[139, 153], [141, 154]][trial] : [44, 88];
    assert.deepEqual(counts, expectedCounts);
    assert.deepEqual(loaded, indexed ? [96, 96] : [32, 64]);
}

for (const scene of [
    { file: "fea-bullet-multiple.csv", supports: initial, method: "stepRigidTriangles" },
    { file: "fea-bullet-multiple-compound.csv", supports: compound, method: "stepRigidMeshes" },
    { file: "fea-bullet-multiple-self.csv", supports: compound, method: "stepRigidMeshesWithSelfContact", self: true },
    { file: "fea-bullet-multiple-materials.csv", supports: compound, method: "stepRigidMeshesWithMaterials", self: true, separate: true },
]) {
    const csv = await readFile(new URL(scene.file, import.meta.url), "utf8");
    const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
    assert.equal(rows.length, scene.separate ? 64 : 128);
    for (let trial = 0; trial < rows.length / 64; trial++) await replay(scene, rows, trial);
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

// The 100 supports and 112 disjoint skin triangles can generate 33,600
// contacts. Moving 99 supports away leaves 336 hits (1,008 solver rows).
// Exercise the iteration budget on that actual count, including a retry.
{
    const mesh = await truss();
    const patches = [...faces];
    for (let i = 0; i < 111; i++) {
        const x = 1 + (i % 12) / 4, y = Math.floor(i / 12) / 4;
        patches.push([[x, y], [x + 1 / 16, y], [x, y + 1 / 16]].map(([u, v]) =>
            mesh.addNode([u, v, 1 / 8], true)));
    }
    const active = { ...initial[0], vertices: [[-8, -8, 0], [16, -8, 0], [-8, 16, 0]],
        position: [0, 0, 1 / 1024] };
    const dense = Array(100).fill(active);
    const sparse = dense.map((body, i) => i === 99 ? body : { ...body, position: [0, 0, -1 - i] });
    const indexed = bodies => bodies.map(body => ({ ...body, faces }));
    const snapshot = () => [mesh.time, ...faces[0].map(i => mesh.node(i)), mesh.bar(0)];
    const before = snapshot();
    const limit = Math.floor(100000000 / (9 * patches.length));
    const budget = { maxIterations: limit, tolerance: 1 };
    for (const [method, bodies, options] of [
        ["stepRigidTriangles", dense, settings],
        ["stepRigidMeshes", indexed(dense), settings],
        ["stepRigidMeshes", indexed(sparse), { ...budget, maxIterations: limit + 1 }],
    ]) {
        assert.throws(() => mesh[method](dt, bodies, patches, radii, 0, options), RangeError);
        assert.deepEqual(snapshot(), before);
    }
    const result = mesh.stepRigidMeshes(dt, indexed(sparse), patches, radii, 0, budget);
    assert.equal(mesh.time, dt);
    assert.equal(result.contacts.length, 3 * patches.length);
    assert.ok(result.contacts.every(hit => hit.bodyIndex === 99 && hit.rigidFace === 0));
}

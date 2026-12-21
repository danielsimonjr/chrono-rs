// Two deformable triangles enter and leave contact with one moving floor.
// Contact order affects the projected solver, so compare without sorting.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMesh } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));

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
const sideBySide = [[-3 / 8, 3 / 8, 1 / 8], [3 / 8, -3 / 8, 5 / 32]];
const stacked = [[0, 0, 1 / 8], [1 / 32, 1 / 32, 3 / 16]];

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

function invalidMaterials(mesh, body, materials, options) {
    const snapshot = () => [mesh.time, ...faces.flat().map(i => mesh.node(i)), body];
    const saved = structuredClone(snapshot());
    const [floor, skin] = materials;
    for (const invalid of [
        null, [], [floor], [floor, skin, skin], [floor, null],
        [{ friction: 0 }, skin], [floor, { restitution: 0 }],
        [{ ...floor, friction: -1 }, skin], [floor, { ...skin, friction: Infinity }],
        [{ ...floor, restitution: NaN }, skin], [floor, { ...skin, restitution: 1.01 }],
        [{ ...floor, restitution: -0.1 }, skin], [floor, { ...skin, extra: true }],
    ]) {
        assert.throws(() => mesh.stepRigidMeshWithMaterials(dt, body, faces, radii, invalid, options), RangeError);
        assert.deepEqual(snapshot(), saved);
    }
    for (const invalid of [{ restitution: 0 }, { restitution: undefined }, { bounceThreshold: -1 }]) {
        assert.throws(() => mesh.stepRigidMeshWithMaterials(dt, body, faces, radii, materials,
            { ...options, ...invalid }), RangeError);
        assert.deepEqual(snapshot(), saved);
    }
}

function singleBodyStack(mesh, delta, body, triangles, sweeps, input, options) {
    let result;
    if (Array.isArray(input)) {
        const [support, skin] = input;
        const { envelopes, ...projection } = options;
        const margins = sweeps.map((radius, i) => [radius, envelopes[i]]);
        result = mesh.stepRigidStackFaceMaterials(delta, [body], triangles, margins,
            [support, skin, skin], Array(3).fill([0, 0x7fff]), projection);
    } else {
        const law = { friction: input, restitution: 0 };
        result = mesh.stepRigidStack(delta, [body], triangles, sweeps, [law, law], options);
    }
    assert.deepEqual(result.pairs, []);
    assert.equal(result.bodies.length, 1);
    for (const hit of result.contacts) assert.equal(hit.bodyIndex, 0);
    return { ...result, body: result.bodies[0] };
}

async function makePatches(origins) {
    const points = origins.flatMap(([x, y, z]) => [[x, y, z], [x + 1 / 4, y, z], [x, y + 1 / 4, z]]);
    const mesh = await createMesh(module);
    points.forEach(p => mesh.addNode(p));
    points.forEach(([x, y, z], i) => {
        const anchor = mesh.addNode([x, y, z + 1], true);
        mesh.addBar(i, anchor, { area: 0.25, density: 16, young: 400, damping: 1 / 64 });
    });
    return { mesh, points };
}

async function replay(file, origins, friction, rows, materials, stack) {
    const self = origins === stacked;
    const { mesh, points } = await makePatches(origins);
    let body = structuredClone(initial);
    const advance = stack ? singleBodyStack.bind(null, mesh) : materials ? mesh.stepRigidMeshWithMaterials :
        self ? mesh.stepRigidMeshWithSelfContact : mesh.stepRigidMeshTracked;
    const options = materials ? { ...settings, bounceThreshold: 1 / 256 } : settings;
    const input = materials ?? friction;
    const totals = Array(self ? 3 : 2).fill(0), loaded = totals.slice();
    for (let step = 1; step <= 64; step++) {
        const row = rows[step - 1];
        const end = 40 + 14 * row[39];
        const label = `${file}, mu=${friction}, step ${step}`;
        assert.deepEqual([row.length, ...row.slice(0, 3)], [end + 19, friction, step, step * dt]);
        function compare(column, values, tolerance = 1e-13) {
            values.forEach((value, i) => {
                const expected = row[column + i];
                assert.ok(Math.abs(value - expected) < tolerance,
                    `${label}, field ${column + i}: ${value} vs ${expected}`);
            });
        }

        const lift = step <= 4 ? -8 : step <= 17 ? 24 : -20;
        // Predict each patch's momentum before applying the contact impulses.
        const momentum = faces.map(() => [0, 0, 0]);
        points.forEach((_, i) => {
            const load = self
                ? (step <= 32 ? [1, 0, i < 3 ? -8 : -16] : [0, 0, 8])
                : [1, 0, i < 3 ? lift : -12];
            mesh.setLoad(i, load);
            const node = mesh.node(i), anchor = mesh.node(i + points.length);
            const { force, length } = mesh.bar(i);
            load.forEach((f, j) => {
                const internal = force * (anchor.position[j] - node.position[j]) / length;
                momentum[Math.floor(i / 3)][j] += node.mass * node.velocity[j] + dt * (f + internal);
            });
        });
        if (!stack && materials && step === 20) invalidMaterials(mesh, body, materials, options);
        if (self && step === 38) {
            // A failed prediction must preserve both the state and the contact order on retry.
            const snapshot = () => [mesh.time, ...points.map((_, i) => mesh.node(i)), body];
            const before = structuredClone(snapshot());
            const away = { ...body, position: [0, 0, -10] };
            assert.throws(() => advance(Number.MAX_VALUE, away, faces, radii, input, options), RangeError);
            assert.deepEqual(snapshot(), before);
        }
        const { body: next, contacts, selfContacts = [] } = advance(dt, body, faces, radii, input, options);
        assert.equal(mesh.time, row[2]);
        assert.equal(contacts.length + selfContacts.length, row[39], label);
        if (!self) {
            // Patch 0 leaves, then rejoins behind patch 1 in the contact list.
            const order = contacts.map(hit => hit.face[0] / 3).join("");
            if (step >= 8 && step <= 14) assert.equal(order, "000111", label);
            if (step >= 15 && step <= 40) assert.equal(order, "111", label);
            if (step >= 44 && step <= 54) assert.equal(order, "111000", label);
        }
        // The C++ report interleaves rigid and self contacts. Consume each
        // result array in order and compare the combined dynamics below.
        let rigidIndex = 0, selfIndex = 0;
        for (let offset = 40; offset < end; offset += 14) {
            const patch = row[offset];
            const hit = patch === 2 ? selfContacts[selfIndex++] : contacts[rigidIndex++];
            assert.ok(hit, label);
            if (patch === 2) {
                assert.deepEqual([hit.first, hit.second], faces, label);
                assert.equal(hit.friction, materials ? Math.fround(friction) : friction);
            } else {
                assert.deepEqual(hit.face, faces[patch], label);
                assert.equal(hit.rigidFace, rigidFace(body, row.slice(offset + 8, offset + 11)), label);
            }
            if (materials) {
                // Chrono combines the two float-valued friction coefficients by minimum.
                const mu = Math.fround(patch === 2 ? friction : Math.min(materials[0].friction, friction));
                const normal = hit.force.reduce((sum, f, j) => sum + f * hit.normal[j], 0);
                const tangent = Math.hypot(...hit.force.map((f, j) => f - normal * hit.normal[j]));
                assert.ok(normal >= 0 && tangent <= mu * normal + 1e-12, label);
            }
            hit.force.forEach((f, j) => {
                if (patch === 2) momentum[0][j] -= dt * f;
                momentum[patch === 2 ? 1 : patch][j] += dt * f;
            });
            compare(offset + 1, hit.force, 4e-12);
            compare(offset + 4, [hit.distance, ...hit.normal, ...hit.pointA, ...hit.pointB]);
            totals[patch]++;
            if (Math.hypot(...hit.force) > 0) loaded[patch]++;
        }
        points.forEach((_, i) => {
            const node = mesh.node(i);
            compare(3 + 6 * i, [...node.position, ...node.velocity]);
            node.velocity.forEach((v, j) => { momentum[Math.floor(i / 3)][j] -= node.mass * v; });
        });
        for (const residual of momentum) assert.ok(Math.hypot(...residual) < 1e-12, label);

        const [floor] = mesh.triangleReactions(contacts, contacts.map(hit => hit.force), next.position);
        compare(end, [...floor.force, ...floor.torque], 4e-12);
        compare(end + 6, [...next.position, ...next.rotation, ...next.velocity, ...next.angularVelocity]);
        floor.force.forEach((f, j) => {
            const impulse = body.mass * (next.velocity[j] - body.velocity[j]);
            assert.ok(Math.abs(impulse - dt * f) < 1e-12, label);
        });
        body = next;
    }
    if (materials) {
        assert.deepEqual(totals, [119, 52, 92]);
        assert.deepEqual(loaded, [62, 22, 31]);
    } else if (self) {
        assert.deepEqual(totals, friction === 0 ? [119, 50, 64] : [123, 49, 106]);
        assert.deepEqual(loaded, friction === 0 ? [62, 22, 32] : [79, 0, 37]);
    } else {
        assert.deepEqual(totals, friction === 0 ? [110, 158] : [110, 156]);
        assert.deepEqual(loaded, friction === 0 ? [33, 62] : [36, 64]);
    }
}

for (const [file, origins, materials] of [
    ["fea-bullet-mobile-patches.csv", sideBySide],
    ["fea-bullet-mobile-self.csv", stacked],
    ["fea-bullet-mobile-materials.csv", stacked, [
        { friction: 0.05, restitution: 0.1 }, { friction: 0.35, restitution: 0.4 },
    ]],
]) {
    const csv = await readFile(new URL(file, import.meta.url), "utf8");
    const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
    const coefficients = materials ? [materials[1].friction] : [0, 0.5];
    assert.equal(rows.length, coefficients.length * 64);
    for (const [i, friction] of coefficients.entries()) {
        for (const stack of [false, true]) {
            await replay(file, origins, friction, rows.slice(64 * i, 64 * (i + 1)), materials, stack);
        }
    }
}

// 129 skin faces plus two floor faces exceed 8,333 possible pairs, but
// the separated patches must not consume any projected solver rows.
for (const stack of [false, true]) {
    const { mesh } = await makePatches(stacked);
    const patches = [...faces];
    for (let i = 2; i < 129; i++) {
        patches.push([[i, 0, 0], [i + 0.25, 0, 0], [i, 0.25, 0]].map(p => mesh.addNode(p, true)));
    }
    const advance = stack ? singleBodyStack.bind(null, mesh) : mesh.stepRigidMeshWithSelfContact;
    const { contacts, selfContacts } = advance(dt, initial, patches, radii, 0, settings);
    assert.equal(contacts.length, 3);
    assert.ok(contacts.every(hit => hit.face[0] === 0));
    assert.equal(selfContacts.length, 1);
    assert.deepEqual([selfContacts[0].first, selfContacts[0].second], faces);
}

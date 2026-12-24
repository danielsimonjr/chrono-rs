// ChSolverLumpedPSOR with a free rigid triangle below a three-bar patch.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMesh } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const dt = 1 / 128, faces = [[0, 1, 2]], radii = [3 / 32, 1 / 32];
const options = { stabilization: 0.75, maxRecoverySpeed: 1 / 256, maxIterations: 4 };
const initial = {
    vertices: [[-1, -1, 0], [2, -1, 0], [-1, 2, 0]],
    mass: 8, inertia: [2, 2, 2],
};

const compound = {
    ...initial,
    vertices: [[-1, -1, 0], [9 / 8, -1, 0], [-1, 9 / 8, 0], [9 / 8, 9 / 8, 0]],
    faces: [[0, 1, 2], [1, 3, 2]],
};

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

const cross = ([x, y, z], [a, b, c]) => [y * c - z * b, z * a - x * c, x * b - y * a];
function toLocal([w, ...axis], v) {
    const t = cross(axis, v);
    return cross(axis, t).map((u, i) => v[i] + 2 * (u - w * t[i]));
}

async function replay(file, friction, rows, settings, expected, start, tracked = false) {
    const mesh = await truss();
    const indexed = !!start.faces;
    const advance = tracked ? mesh.stepRigidMeshTracked : indexed ? mesh.stepRigidMesh : mesh.stepRigidTriangle;
    // Keep a second, independent tracker on the same trajectory. Clear it
    // just before separation and check that the first tracker is unaffected.
    const twin = tracked ? await truss() : null;
    let body = structuredClone(start);
    let count = 0, loaded = 0, separated = 0;
    for (let step = 1; step <= 64; step++) {
        const row = rows[step - 1];
        const label = `${file}, tracked=${tracked}, mu=${friction}, step ${step}`;
        const end = 22 + 13 * row[21];
        assert.deepEqual([row.length, ...row.slice(0, 3)], [end + 19, friction, step, step * dt]);
        const compare = (column, values, tolerance) => values.forEach((x, i) => {
            const expected = row[column + i];
            assert.ok(Math.abs(x - expected) < tolerance,
                `${label}, field ${column + i}: ${x} vs ${expected}`);
        });

        const load = step <= 32 ? [1, 0, -8] : [0, 0, 8];
        for (const i of faces[0]) {
            mesh.setLoad(i, load);
            twin?.setLoad(i, load);
        }
        const before = structuredClone(body);
        if (tracked && step === 44) {
            // An unsuccessful step must not discard the incoming manifold.
            const snapshot = () => [mesh.time, ...faces[0].map(i => mesh.node(i))];
            const saved = snapshot();
            const away = { ...body, position: [0, 0, -10] };
            assert.throws(() => advance(Number.MAX_VALUE, away, faces, radii, friction, settings), RangeError);
            assert.deepEqual(snapshot(), saved);
            twin.clearRigidHistory();
        }
        const cleared = twin?.stepRigidMeshTracked(dt, body, faces, radii, friction, settings);
        const { body: next, contacts } = advance(dt, body, faces, radii, friction, settings);
        if (tracked) {
            assert.deepEqual(cleared.contacts, step <= 43 ? contacts : [], label);
            assert.deepEqual(cleared.body, next, label);
            for (const i of faces[0]) assert.deepEqual(twin.node(i), mesh.node(i), label);
        }
        assert.deepEqual(body, before);
        assert.equal(mesh.time, row[2]);
        // Bullet retains unloaded compound witnesses on steps 44–48 after
        // separation. The stateless Rust query reports no new hits there.
        // Still compare all body and node states and both resultant vectors.
        if (indexed && step > 43) {
            assert.equal(contacts.length, tracked ? row[21] : 0, label);
            assert.equal(row[21], step === 44 ? 3 : step <= 48 ? 1 : 0, label);
            for (let offset = 22; offset < end; offset += 13) {
                assert.equal(Math.hypot(...row.slice(offset, offset + 3)), 0, label);
                assert.ok(row[offset + 3] > 0, label);
            }
        } else {
            assert.equal(contacts.length, row[21], label);
        }
        count += contacts.length;
        if (settings.envelopes && !tracked) assert.equal(contacts.length, step <= 43 ? 3 : 0, label);
        for (const i of faces[0]) {
            const node = mesh.node(i);
            compare(3 + 6 * i, [...node.position, ...node.velocity], 1e-13);
        }
        for (const [i, hit] of contacts.entries()) {
            assert.deepEqual(hit.face, faces[0]);
            const offset = 22 + 13 * i;
            if (indexed) {
                // The shared edge has local equation x + y = 1/8. Recover the
                // rigid face from the reference witness before the floor moves.
                const arm = row.slice(offset + 7, offset + 10).map((x, j) => x - (body.position?.[j] ?? 0));
                const [x, y] = toLocal(body.rotation ?? [1, 0, 0, 0], arm);
                assert.ok(Math.abs(x + y - 1 / 8) > 1e-6, label);
                assert.equal(hit.rigidFace, Number(x + y > 1 / 8), label);
            } else {
                assert.ok(!("rigidFace" in hit));
            }
            assert.equal(hit.force.length, 3);
            const active = Math.hypot(...hit.force) > 0;
            if (active) loaded++;
            if (settings.envelopes) {
                if (step === 1) assert.equal(hit.distance, 0, label);
                if (settings.restitution) {
                    assert.equal(hit.distance > 0, step > 1, label);
                    assert.equal(active, Math.hypot(...row.slice(offset, offset + 3)) > 0, label);
                    if (step === 1) {
                        // The floor starts at the origin with identity orientation.
                        // Four sweeps approach half the free closing speed (4 dt).
                        const floorSpeed = next.velocity[2] + cross(next.angularVelocity, hit.pointA)[2];
                        const rebound = mesh.node(i).velocity[2] - floorSpeed;
                        assert.ok(Math.abs(rebound - settings.restitution * 4 * dt) < 1e-5, label);
                    }
                } else {
                    assert.equal(active, step <= 32, label);
                }
            }
            if (hit.distance > 0) separated++;
            compare(offset, hit.force, 2e-12);
            compare(offset + 3, [hit.distance, ...hit.normal, ...hit.pointA, ...hit.pointB], 1e-13);
        }
        assert.deepEqual([next.vertices, next.mass, next.inertia], [start.vertices, start.mass, start.inertia]);
        if (indexed) assert.deepEqual(next.faces, start.faces);
        compare(end + 6, [...next.position, ...next.rotation, ...next.velocity, ...next.angularVelocity], 1e-13);

        // Chrono reports torque about the updated center. Angular impulse
        // uses the incoming lever arm and the incoming body orientation.
        const forces = contacts.map(hit => hit.force);
        const [floor] = mesh.triangleReactions(contacts, forces, next.position);
        compare(end, [...floor.force, ...floor.torque], 2e-12);
        const [incoming] = mesh.triangleReactions(contacts, forces, body.position);
        const local = toLocal(body.rotation ?? [1, 0, 0, 0], incoming.torque);
        for (let j = 0; j < 3; j++) {
            const dv = next.velocity[j] - (body.velocity?.[j] ?? 0);
            const dw = next.angularVelocity[j] - (body.angularVelocity?.[j] ?? 0);
            assert.ok(Math.abs(body.mass * dv - dt * floor.force[j]) < 1e-12, label);
            assert.ok(Math.abs(body.inertia[j] * dw - dt * local[j]) < 1e-12, label);
        }
        body = next;
    }
    assert.deepEqual([count, loaded, separated], expected);
}

const envelope = { ...options, envelopes: [1 / 64, 1 / 128] };
const bounce = { ...envelope, restitution: 0.5, bounceThreshold: 1 / 256 };
for (const [file, settings, counts, start = initial] of [
    ["fea-bullet-mobile.csv", options, [[86, 84, 0], [89, 87, 0]]],
    ["fea-bullet-mobile-envelope.csv", envelope, [[129, 96, 112], [129, 96, 85]]],
    ["fea-bullet-mobile-bounce.csv", bounce, [[129, 54, 126], [129, 59, 126]]],
    ["fea-bullet-mobile-compound.csv", envelope, [[129, 96, 114], [129, 96, 84]], compound],
]) {
    const csv = await readFile(new URL(file, import.meta.url), "utf8");
    const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
    assert.equal(rows.length, 128);
    await replay(file, 0, rows.slice(0, 64), settings, counts[0], start);
    await replay(file, 0.5, rows.slice(64), settings, counts[1], start);
    if (start === compound) {
        await replay(file, 0, rows.slice(0, 64), settings, [136, 96, 121], start, true);
        await replay(file, 0.5, rows.slice(64), settings, [136, 96, 91], start, true);
    }
}

// Fail after the first free step, when the triangles already overlap.
const mesh = await truss();
for (const i of faces[0]) mesh.setLoad(i, [1, 0, -8]);
const { body } = mesh.stepRigidTriangle(dt, initial, faces, radii, 0, options);
const state = () => [mesh.time, ...faces[0].map(i => mesh.node(i)), ...faces[0].map(i => mesh.bar(i)), body];
const before = structuredClone(state());
for (const invalid of [
    { mass: 0 }, { mass: Infinity }, { inertia: [0, 2, 2] }, { inertia: [1, 2] },
    { position: [0, 1, NaN] }, { rotation: [0, 0, 0, 0] },
    { velocity: [0, Infinity, 0] }, { angularVelocity: [0, 0] },
    { vertices: initial.vertices.slice(1) }, { vertices: [[0, 0, 0], [1, 0, 0], [2, 0, 0]] },
]) {
    assert.throws(() => mesh.stepRigidTriangle(dt, { ...body, ...invalid }, faces, radii, 0), RangeError);
    assert.deepEqual(state(), before);
}
for (const envelopes of [
    [], [0], [1, 2, 3], [-1, 1], [1, -1], [0, NaN], [Infinity, 0], [Number.MAX_VALUE, Number.MAX_VALUE],
]) {
    assert.throws(() => mesh.stepRigidTriangle(dt, body, faces, radii, 0, { envelopes }), RangeError);
    assert.deepEqual(state(), before);
}
for (const invalid of [
    { restitution: -1 }, { restitution: 1.01 }, { restitution: NaN }, { restitution: null },
    { bounceThreshold: -1 }, { bounceThreshold: Infinity }, { bounceThreshold: null },
]) {
    assert.throws(() => mesh.stepRigidTriangle(dt, body, faces, radii, 0, { ...bounce, ...invalid }), RangeError);
    assert.deepEqual(state(), before);
}
for (const args of [
    [0, body, faces, radii, 0], [Number.MAX_VALUE, body, faces, radii, 0],
    [dt, body, [[0, 1, 6]], radii, 0], [dt, body, [[0, 0, 1]], radii, 0],
    [dt, body, faces, [0, 0], 0], [dt, body, faces, [-1, 2], 0],
    [dt, body, faces, radii, -1], [dt, body, faces, radii, 0, { method: "rk4" }],
    [dt, body, faces, radii, 0, { maxIterations: 0 }],
]) {
    assert.throws(() => mesh.stepRigidTriangle(...args), RangeError);
    assert.deepEqual(state(), before);
}
const retry = mesh.stepRigidTriangle(dt, body, faces, radii, 0, options);
assert.equal(retry.contacts.length, 3);
assert.equal(mesh.time, 2 * dt);

const control = await truss();
for (const i of faces[0]) control.setLoad(i, [1, 0, -8]);
const first = control.stepRigidTriangle(dt, initial, faces, radii, 0, options);
assert.deepEqual(retry, control.stepRigidTriangle(dt, first.body, faces, radii, 0, options));
for (const i of faces[0]) assert.deepEqual(mesh.node(i), control.node(i));

// Invalid rigid connectivity must not advance the FEA state. A valid
// one-face mesh then gives the same result as the triangle entry point.
const saved = structuredClone(state());
for (const invalid of [
    { vertices: [] }, { vertices: [...compound.vertices, [0, NaN, 0]] },
    { faces: [] }, { faces: [[0, 1]] }, { faces: [[0, 1, 1]] },
    { faces: [[0, 1, 2], [1, 4, 2]] }, { faces: [[0, 1.5, 2]] },
    { faces: [[0, -1, 2]] }, { faces: [[0, 1, 2], [2, 1, 0]] },
]) {
    const bad = { ...compound, ...invalid };
    const copy = structuredClone(bad);
    assert.throws(() => mesh.stepRigidMesh(dt, bad, faces, radii, 0, envelope), RangeError);
    assert.deepEqual(bad, copy);
    assert.deepEqual(state(), saved);
}
const single = mesh.stepRigidMesh(dt, { ...retry.body, faces }, faces, radii, 0, envelope);
const triangle = control.stepRigidTriangle(dt, retry.body, faces, radii, 0, envelope);
assert.deepEqual(single.body, { ...triangle.body, faces });
assert.deepEqual(single.contacts, triangle.contacts.map(hit => ({ ...hit, rigidFace: 0 })));
for (const i of faces[0]) assert.deepEqual(mesh.node(i), control.node(i));

// A large floor reaches all 11,112 disjoint faces. Its 33,336 actual
// contacts exceed the solver's 100,000 rows. The small floor reaches
// just the original patch, despite the identical candidate count.
{
    const specimen = await truss();
    const patches = [...faces];
    for (let i = 0; i < 11111; i++) {
        const x = 4 + (i % 128) / 8, y = Math.floor(i / 128) / 8;
        patches.push([[x, y], [x + 1 / 16, y], [x, y + 1 / 16]].map(([u, v]) =>
            specimen.addNode([u, v, 1 / 8], true)));
    }
    const small = { ...initial, position: [0, 0, 1 / 1024] };
    const large = { ...small, vertices: initial.vertices.map(p => p.map(x => x * 32)) };
    const snapshot = () => [specimen.time, ...faces[0].map(i => specimen.node(i)), specimen.bar(0)];
    const saved = snapshot();
    for (const [method, floor] of [
        ["stepRigidTriangle", large],
        ["stepRigidMeshTracked", { ...large, faces }],
    ]) {
        assert.throws(() => specimen[method](dt, floor, patches, radii, 0, options), RangeError);
        assert.deepEqual(snapshot(), saved);
    }
    const expected = await truss();
    const result = specimen.stepRigidTriangle(dt, small, patches, radii, 0, options);
    assert.equal(result.contacts.length, 3);
    assert.deepEqual(result, expected.stepRigidTriangle(dt, small, faces, radii, 0, options));
    for (const id of faces[0]) assert.deepEqual(specimen.node(id), expected.node(id));
}

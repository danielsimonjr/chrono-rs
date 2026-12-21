// A three-bar XYZ patch loaded against a stack of contacting rigid triangles.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMesh } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const dt = 1 / 128, faces = [[0, 1, 2]], radii = [3 / 32, 1 / 32];
const settings = {
    envelopes: [1 / 64, 1 / 128], stabilization: 0.75, maxRecoverySpeed: 1 / 256, maxIterations: 4, bounceThreshold: 1 / 256,
};
const two = [
    { vertices: [[-2, -2, 0], [4, -2, 0], [-2, 4, 0]], faces,
        mass: 8, inertia: [2, 2, 2], position: [0, 0, -3 / 16] },
    { vertices: [[-1, -1, 0], [2, -1, 0], [-1, 2, 0]], faces, mass: 12, inertia: [4, 4, 4] },
];

const three = [
    { vertices: [[-3, -3, 0], [6, -3, 0], [-3, 6, 0]], faces,
        mass: 16, inertia: [8, 8, 8], position: [0, 0, -3 / 8] },
    ...two,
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

function checkRollback(mesh, bodies, materials) {
    const upper = bodies.at(-1), lower = bodies.slice(0, -1);
    const quad = { ...upper, vertices: [...upper.vertices, [2, 2, 0]], faces: [[0, 1, 2], [1, 3, 2]] };
    const snapshot = () => [mesh.time, ...faces[0].map(i => mesh.node(i)), ...faces[0].map(i => mesh.bar(i)), bodies];
    const before = structuredClone(snapshot());
    for (const args of [
        [dt, [upper], faces, radii, materials.slice(-2)],
        [dt, [...lower, quad], faces, radii, materials],
        [dt, [...lower, { ...upper, mass: 0 }], faces, radii, materials],
        [dt, bodies, faces, radii, materials.slice(1)],
        [dt, bodies, faces, radii, materials, { restitution: 0 }],
        [Number.MAX_VALUE, bodies, faces, radii, materials, settings],
    ]) {
        assert.throws(() => mesh.stepRigidStack(...args), RangeError);
        assert.deepEqual(snapshot(), before);
    }
}

// Accumulate a support's reported loads about its post-step center, including
// the opposite reactions on the two sides of the rigid pair.
function wrench(index, center, contacts, pairs) {
    const result = [0, 0, 0, 0, 0, 0];
    function add(point, force, sign) {
        const [x, y, z] = point.map((p, i) => p - center[i]);
        const [a, b, c] = force;
        const values = [a, b, c, y * c - z * b, z * a - x * c, x * b - y * a];
        values.forEach((v, i) => { result[i] += sign * v; });
    }
    for (const hit of contacts) if (hit.bodyIndex === index) add(hit.pointA, hit.force, -1);
    for (const hit of pairs) {
        if (hit.bodies[0] === index) add(hit.pointA, hit.force, -1);
        else if (hit.bodies[1] === index) add(hit.pointB, hit.force, 1);
    }
    return result;
}

async function replay(rows, initial, trial) {
    const friction = trial / 2, n = initial.length;
    const mesh = await truss();
    const materials = Array.from({ length: n + 1 }, () => ({ friction, restitution: 0 }));
    let bodies = structuredClone(initial);
    const counts = Array(n + 1).fill(0), loaded = counts.slice();
    for (let step = 1; step <= 64; step++) {
        const row = rows[trial * 64 + step - 1], end = 22 + 14 * row[21];
        const label = `${n} supports, mu=${friction}, step ${step}`;
        assert.deepEqual([row.length, ...row.slice(0, 3)], [end + 19 * n, friction, step, dt * step]);
        function compare(column, values, tolerance = 1e-13) {
            values.forEach((value, i) => {
                const expected = row[column + i];
                assert.ok(Math.abs(value - expected) < tolerance,
                    `${label}, field ${column + i}: ${value} vs ${expected}`);
            });
        }
        for (const id of faces[0]) mesh.setLoad(id, step <= 32 ? [1, 0, -8] : [0, 0, 8]);
        if (step === 20) checkRollback(mesh, bodies, materials);
        const before = structuredClone(bodies);
        const { bodies: next, contacts, selfContacts, pairs } =
            mesh.stepRigidStack(dt, bodies, faces, radii, materials, settings);
        assert.deepEqual(bodies, before);
        assert.equal(mesh.time, row[2]);
        assert.equal(next.length, n);
        assert.deepEqual(selfContacts, []);
        assert.equal(contacts.length + pairs.length, row[21], label);
        for (const i of faces[0]) {
            const node = mesh.node(i);
            compare(3 + 6 * i, [...node.position, ...node.velocity]);
        }
        let rigid = 0, skin = 0;
        for (let base = 22; base < end; base += 14) {
            const code = row[base];
            const hit = code >= 2 ? pairs[rigid++] : contacts[skin++];
            assert.ok(hit, label);
            if (code >= 2) {
                // The reference numbers interfaces from the top down.
                assert.deepEqual(hit.bodies, [n - code, n - code + 1], label);
                assert.deepEqual(hit.faces, [0, 0], label);
            } else {
                assert.equal(code, 1, label);
                assert.equal(hit.bodyIndex, n - 1, label);
                assert.equal(hit.rigidFace, 0, label);
                assert.deepEqual(hit.face, faces[0], label);
            }
            compare(base + 1, hit.force, 2e-12);
            compare(base + 4, [hit.distance, ...hit.normal, ...hit.pointA, ...hit.pointB]);
            counts[code]++;
            if (Math.hypot(...hit.force) > 0) loaded[code]++;
        }
        for (const [i, body] of next.entries()) {
            const offset = end + 19 * i;
            const load = wrench(i, body.position, contacts, pairs);
            compare(offset, load, 2e-12);
            compare(offset + 6, [...body.position, ...body.rotation, ...body.velocity, ...body.angularVelocity]);
            assert.deepEqual([body.vertices, body.faces, body.mass, body.inertia],
                [initial[i].vertices, initial[i].faces, initial[i].mass, initial[i].inertia]);
            body.velocity.forEach((v, j) => {
                const impulse = body.mass * (v - (bodies[i].velocity?.[j] ?? 0));
                assert.ok(Math.abs(impulse - dt * load[j]) < 1e-13, label);
            });
        }
        bodies = next;
    }
    if (n === 2) {
        assert.deepEqual(counts, [0, 132, 192]);
        assert.deepEqual(loaded, [0, 96, trial === 0 ? 160 : 102]);
    } else {
        assert.deepEqual(counts, [0, 135, 192, 192]);
        assert.deepEqual(loaded, trial === 0 ? [0, 96, 170, 191] : [0, 96, 158, 168]);
    }
}

for (const [file, initial] of [["fea-bullet-stack.csv", two], ["fea-bullet-stack-three.csv", three]]) {
    const csv = await readFile(new URL(file, import.meta.url), "utf8");
    const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
    assert.equal(rows.length, 128);
    for (const trial of [0, 1]) await replay(rows, initial, trial);
}

// Four witnesses per potential pair, including the skin, allow 129 total
// triangles (8,256 pairs). Adding one triangle would require 8,385 pairs.
const mesh = await truss();
const material = { friction: 0, restitution: 0 };
const separated = Array.from({ length: 127 }, (_, i) => ({ ...two[0], position: [0, 0, -2 - i] }));
const run = bodies => mesh.stepRigidStack(dt, bodies, faces, radii, Array(bodies.length + 1).fill(material), settings);
const state = () => [mesh.time, ...faces[0].map(i => mesh.node(i))];
const before = state();
assert.throws(() => run([two[0], ...separated, two[1]]), RangeError);
assert.deepEqual(state(), before);
const largest = run([two[0], ...separated.slice(1), two[1]]);
assert.equal(largest.bodies.length, 128);
assert.deepEqual(largest.pairs.map(p => p.bodies), [[0, 127], [0, 127], [0, 127]]);
assert.deepEqual(largest.contacts.map(c => c.bodyIndex), [127, 127, 127]);
assert.equal(mesh.time, dt);

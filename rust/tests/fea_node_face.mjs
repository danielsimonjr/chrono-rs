// ChSolverLumpedPSOR with an independently moving node and triangular face.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMesh } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const dt = 1 / 128, radius = 1 / 8;
const initial = [[0, 0, radius], [-1, -1, 0], [1, -1, 0], [0, 1, 0]];
const material = { area: 0.25, density: 16, young: 400, damping: 1 / 64 };
const contact = { node: 0, face: [1, 2, 3], radius, friction: 0 };
const options = { stabilization: 0.75, maxRecoverySpeed: 1 / 256, maxIterations: 4 };

async function truss(pinned = []) {
    const mesh = await createMesh(module);
    initial.forEach((p, i) => mesh.addNode(p, pinned.includes(i)));
    initial.forEach(([x, y, z], i) => mesh.addNode([x, y, z + (i === 0 ? 1 : -1)], true));
    initial.forEach((_, i) => mesh.addBar(i, i + 4, material));
    return mesh;
}

const subtract = (a, b) => a.map((x, i) => x - b[i]);
const dot = (a, b) => a.reduce((s, x, i) => s + x * b[i], 0);

// The fixture stays over the triangle interior. Project the incoming node
// onto the moving face independently using its two nonorthogonal edges.
function projection([point, a, b, c]) {
    const p = subtract(point, a), u = subtract(b, a), v = subtract(c, a);
    const uu = dot(u, u), uv = dot(u, v), vv = dot(v, v);
    const det = uu * vv - uv * uv;
    const s = (dot(p, u) * vv - dot(p, v) * uv) / det;
    const t = (dot(p, v) * uu - dot(p, u) * uv) / det;
    assert.ok(s > 0 && t > 0 && s + t < 1);
    const distance = Math.hypot(...p.map((x, j) => x - s * u[j] - t * v[j]));
    return { distance, weights: [1 - s - t, s, t] };
}

async function replay(file, select, impact = {}) {
    const csv = await readFile(new URL(file, import.meta.url), "utf8");
    const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
    assert.equal(rows.length, 128);
    for (const [id, friction] of [0, 0.5].entries()) {
        const mesh = await truss();
        const fixed = initial.map((_, i) => mesh.node(i + 4));
        const faces = [{ ...contact, friction }];
        for (let step = 1; step <= 64; step++) {
            const [mu, index, time, ...data] = rows[id * 64 + step - 1];
            assert.deepEqual([mu, index, time, data.length], [friction, step, dt * step, 28]);
            const load = step <= 32 ? [1, 0, -8] : [0, 0, 8];
            if (step === 1 || step === 33) mesh.setLoad(0, load);
            const before = initial.map((_, i) => mesh.node(i));
            const bars = initial.map((_, i) => mesh.bar(i));
            const { distance, weights } = projection(before.map(n => n.position));
            const label = `${file}, ${select ? "detected" : "explicit"} mu=${mu}, step ${step}`;
            assert.equal(Number(distance <= radius), data[24], label);
            const active = select ? mesh.nodeFaceContacts([0], [contact.face], radius, friction) : faces;
            assert.deepEqual(active, select && !data[24] ? [] : faces, label);
            const pairs = active.map(pair => ({ ...pair, ...impact }));
            const reactions = mesh.stepProjectedFaces(dt, [], pairs, options);
            assert.equal(mesh.time, time);
            assert.deepEqual(initial.map((_, i) => mesh.node(i + 4)), fixed);
            assert.ok(Array.isArray(reactions) && reactions.length === active.length);
            const [force = [0, 0, 0]] = reactions;
            assert.ok(Array.isArray(force) && force.length === 3);
            force.forEach((x, j) => assert.ok(Math.abs(x - data[25 + j]) < 5e-12,
                `${label}, force ${j}: ${x} vs ${data[25 + j]}`));
            if (!data[24]) assert.equal(Math.hypot(...force), 0);
            const after = initial.map((_, i) => mesh.node(i));
            after.flatMap(n => [...n.position, ...n.velocity]).forEach((x, j) =>
                assert.ok(Math.abs(x - data[j]) < 1e-12, `${label}, state ${j}: ${x} vs ${data[j]}`));

            // Subtract the external and bar impulses. Each face vertex receives
            // its barycentric share of the impulse opposite to the contact node.
            before.forEach(({ position, velocity, mass }, i) => {
                const axis = subtract(fixed[i].position, position);
                const scale = i === 0 ? 1 : -weights[i - 1];
                force.forEach((f, j) => {
                    const passive = axis[j] * bars[i].force / bars[i].length + (i === 0 ? load[j] : 0);
                    const impulse = mass * (after[i].velocity[j] - velocity[j]) - dt * passive;
                    assert.ok(Math.abs(impulse - dt * scale * f) < 1e-13, `${label}, impulse ${i},${j}`);
                });
            });
        }
    }
}

for (const select of [false, true]) {
    await replay("fea-node-face.csv", select);
    await replay("fea-node-rebound.csv", select, { restitution: 0.5, bounceThreshold: 1 / 256 });
}

// The approaching velocity comes entirely from the face. The free prediction
// gives all three vertices +2 dt, so the relative rebound speed is dt.
// At exact threshold, the node should settle onto the moving face.
for (const [bounceThreshold, rebound] of [[dt / 2, dt], [dt, 0]]) {
    const moving = await truss();
    for (const i of contact.face) moving.setLoad(i, [0, 0, 4]);
    const pair = { ...contact, restitution: 0.5, bounceThreshold };
    const [force] = moving.stepProjectedFaces(dt, [], [pair], options);
    const vz = i => moving.node(i).velocity[2];
    const faceSpeed = (vz(1) + vz(2) + 2 * vz(3)) / 4;
    assert.ok(Math.abs(vz(0) - faceSpeed - rebound) < 1e-13);
    assert.ok(Math.abs(force[2] * dt * (11 / 16) - (2 * dt + rebound)) < 1e-13);
}

const mesh = await truss([1, 2]);
mesh.setLoad(0, [0, 0, -8]);
const snapshot = () => [mesh.time, ...initial.map((_, i) => mesh.node(i)), ...initial.map((_, i) => mesh.bar(i))];
const before = snapshot();
for (const invalid of [
    { node: 4 }, { node: 8 }, { node: 1.5 }, { face: [0, 2, 3] }, { face: [1, 2, 2] },
    { face: [1, 2] }, { face: [1, 2, 3, 4] }, { face: [-1, 2, 3] }, { face: [1, 2, 8] },
    { radius: 0 }, { radius: -1 }, { radius: NaN }, { friction: Infinity }, { friction: -1 },
    { restitution: -1 }, { restitution: 1.1 }, { restitution: NaN },
    { bounceThreshold: -1 }, { bounceThreshold: Infinity }, { bounceThreshold: null },
    ...Object.keys(contact).map(key => ({ [key]: undefined })),
]) {
    assert.throws(() => mesh.stepProjectedFaces(dt, [], [contact, { ...contact, ...invalid }]), RangeError);
    assert.deepEqual(snapshot(), before);
}
assert.throws(() => mesh.stepProjectedFaces(Number.MAX_VALUE, [], [contact]), RangeError);
assert.deepEqual(snapshot(), before);

// Only the apex moves with weight 1/2. Effective inverse mass is (1 + 1/4)/2.
const [reaction] = mesh.stepProjectedFaces(dt, [], [contact]);
assert.ok(Math.abs(reaction[2] - 6.4) < 1e-12);
assert.ok(Math.abs(mesh.node(3).velocity[2] + 1.6 * dt) < 1e-14);
for (const i of [1, 2]) assert.deepEqual(mesh.node(i), before[i + 1]);

// A square split across the diagonal x + y = 1. Input order breaks exact
// feature ties. The face or edge with the closer witness wins otherwise.
{
    const patch = await createMesh(module);
    for (const p of [[0, 0, 0], [1, 0, 0], [0, 1, 0], [1, 1, 0]]) patch.addNode(p, true);
    const edge = patch.addNode([0.5, 0.5, radius]);
    const vertex = patch.addNode([1 + 1 / 32, -1 / 32, 1 / 16]);
    const interior = patch.addNode([0.5 + 1 / 32, 0.5 + 1 / 32, 1 / 16]);
    const side = patch.addNode([1 + 1 / 32, 1 / 32, 1 / 16]);
    const outside = patch.addNode([0.5, 0.5, radius + 1 / 1024]);
    const left = [0, 1, 2], right = [1, 3, 2];
    const hit = (node, face) => ({ node, face, radius, friction: 0.25 });
    for (const faces of [[left, right], [right, left]]) {
        const nodes = [side, edge, outside, interior, vertex];
        assert.deepEqual(patch.nodeFaceContacts(nodes, faces, radius, 0.25), [
            hit(side, right), hit(edge, faces[0]), hit(interior, right), hit(vertex, faces[0]),
        ]);
    }
    assert.deepEqual(patch.nodeFaceContacts([edge], [[edge, 0, 1], right], radius, 0.25), [hit(edge, right)]);

    const before = Array.from({ length: 9 }, (_, i) => patch.node(i));
    for (const args of [
        [null, [left]], [[edge], null], [[0], [left]], [[edge, edge], [left]], [[-1], [left]], [[9], [left]], [[0.5], [left]],
        [[edge], [left, left]], [[edge], [left, [2, 1, 0]]], [[edge], [left, [1, 2, 0]]],
        [[edge], [[0, 0, 1]]], [[edge], [[0, 1]]], [[edge], [[0, 1, 2, 3]]],
        [[edge], [[0, 1, 9]]], [[edge], [[0, 1, -1]]], [[edge], [[0, 1, 1.5]]],
        [[edge], [left], 0], [[edge], [left], -1], [[edge], [left], NaN],
        [[edge], [left], radius, -1], [[edge], [left], radius, Infinity],
    ]) {
        const [nodes, faces, r = radius, mu = 0] = args;
        assert.throws(() => patch.nodeFaceContacts(nodes, faces, r, mu), RangeError);
    }
    assert.equal(patch.time, 0);
    assert.deepEqual(before.map((_, i) => patch.node(i)), before);
    const middle = patch.addNode([0.5, 0, 0], true);
    assert.throws(() => patch.nodeFaceContacts([edge], [[0, 1, middle]], radius, 0), RangeError);
}

// Independent faces in reach of both probes keep the supplied ordering.
{
    const layers = await createMesh(module);
    const faces = [0, 1 / 8].map(z =>
        [[-1, -1, z], [1, -1, z], [0, 1, z]].map(p => layers.addNode(p, true)));
    const nodes = [1 / 32, 3 / 32].map(z => layers.addNode([0, 0, z]));
    faces.reverse();
    nodes.reverse();
    const expected = nodes.flatMap(node => faces.map(face => ({ node, face, radius, friction: 0 })));
    assert.deepEqual(layers.nodeFaceContacts(nodes, faces, radius, 0), expected);
}

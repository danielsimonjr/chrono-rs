// Coupled ChSolverLumpedPSOR contact blocks sharing one free tip.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMesh } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("fea-mixed.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
const dt = 1 / 128, radius = 1 / 8;
const initial = [[0, 0, radius], [-1, -1, 0], [1, -1, 0], [0, 1, 0],
    [1, 0, radius], [3 / 8, -5 / 8, 0], [3 / 8, 3 / 8, 0]];
const face = { node: 0, face: [1, 2, 3], radius, friction: 0 };
const edge = { first: [0, 4], second: [5, 6], radius, friction: 0 };
const options = { stabilization: 0.75, maxRecoverySpeed: 1 / 256, maxIterations: 4 };
assert.equal(rows.length, 128);

async function truss() {
    const mesh = await createMesh(module);
    initial.forEach(p => mesh.addNode(p));
    initial.forEach(([x, y, z], i) => mesh.addNode([x, y, z + (i === 0 || i === 4 ? 1 : -1)], true));
    initial.forEach((_, i) => mesh.addBar(i, i + 7, { area: 0.25, density: 16, young: 400, damping: 1 / 64 }));
    mesh.setLoad(0, [1, 0, -8]);
    return mesh;
}

const nodes = mesh => initial.map((_, i) => mesh.node(i));
const snapshot = mesh => [mesh.time, ...nodes(mesh), ...initial.map((_, i) => mesh.bar(i))];

async function replay(select) {
    for (const [id, friction] of [0, 0.5].entries()) {
        const mesh = await truss();
        const faces = [{ ...face, friction }], edges = [{ ...edge, friction }];
        const fixed = initial.map((_, i) => mesh.node(i + 7));
        for (let step = 1; step <= 64; step++) {
            const [mu, index, time, ...data] = rows[id * 64 + step - 1];
            const label = `${select ? "detected" : "explicit"} mu=${mu}, step ${step}`;
            assert.deepEqual([mu, index, time, data.length], [friction, step, step * dt, 49]);
            if (step === 33) mesh.setLoad(0, [0, 0, 8]);
            const mask = data[42];
            const expected = { faces: mask & 1 ? faces : [], edges: mask & 2 ? edges : [] };
            assert.deepEqual(mesh.nodeFaceContacts([0], [face.face], radius, friction), expected.faces, label);
            assert.deepEqual(mesh.edgeContacts([edge.first, edge.second], radius, friction), expected.edges, label);
            const active = select
                ? mesh.mixedContacts([0], [face.face], [edge.first, edge.second], radius, friction)
                : { faces, edges };
            if (select) assert.deepEqual(active, expected, label);
            const reactions = mesh.stepProjectedMixed(dt, [], active.faces, active.edges, options);
            assert.equal(mesh.time, time);
            assert.equal(reactions.length, active.faces.length + active.edges.length);
            const tip = active.faces.length ? reactions[0] : [0, 0, 0];
            const upper = active.edges.length ? reactions[active.faces.length] : [0, 0, 0];
            [tip, upper].forEach((force, k) => {
                assert.ok(Array.isArray(force) && force.length === 3);
                if (!(mask & (1 << k))) assert.equal(Math.hypot(...force), 0);
                force.forEach((x, j) => {
                    const expected = data[43 + 3 * k + j];
                    assert.ok(Math.abs(x - expected) < 2e-12, `${label}, force ${k},${j}: ${x} vs ${expected}`);
                });
            });
            nodes(mesh).flatMap(n => [...n.position, ...n.velocity]).forEach((x, j) =>
                assert.ok(Math.abs(x - data[j]) < 1e-13, `${label}, state ${j}: ${x} vs ${data[j]}`));
        }
        assert.deepEqual(initial.map((_, i) => mesh.node(i + 7)), fixed);
    }
}

await replay(false);
await replay(true);

// A vertical segment ends just above the boundary of a horizontal face.
// The same witness is found by both queries. Shifting it slightly into
// the face makes the two witnesses distinct, so both contacts survive.
for (const x of [0, -(2 ** -12), 2 ** -20]) {
    const patch = await createMesh(module);
    patch.addNode([x, 0, radius / 2]);
    for (const p of [[0, -1, 0], [0, 1, 0], [1, 0, 0], [x, 0, 1]]) patch.addNode(p, true);
    const state = () => [patch.time, ...[0, 1, 2, 3, 4].map(i => patch.node(i))];
    const before = state();
    for (const [first, second] of [[[0, 4], [1, 2]], [[2, 1], [4, 0]]]) {
        const inputs = [[0], [face.face], [first, second], radius, 0];
        const original = structuredClone(inputs);
        assert.deepEqual(patch.nodeFaceContacts([0], [face.face], radius, 0), [face]);
        const edges = [{ first, second, radius, friction: 0 }];
        assert.deepEqual(patch.edgeContacts([first, second], radius, 0), edges);
        assert.deepEqual(patch.mixedContacts(...inputs), { faces: [face], edges: x > 0 ? edges : [] });
        assert.deepEqual(inputs, original);
        assert.deepEqual(state(), before);
    }
}

// Probing both ends of the same vertex pair yields one contact owned
// by the first probe, even when both edges also select those vertices.
{
    const corners = await createMesh(module);
    for (const sign of [-1, 1]) {
        const d = sign / 32;
        corners.addNode([d, 0, 0]);
        corners.addNode([sign, 0, 0], true);
        corners.addNode([d, sign, 0], true);
    }
    const faces = [[0, 1, 2], [3, 4, 5]];
    const edges = [[0, 1], [3, 4]];
    for (const order of [[0, 3], [3, 0]]) {
        const node = order[0], opposite = node === 0 ? faces[1] : faces[0];
        const expected = { node, face: opposite, radius, friction: 0 };
        assert.deepEqual(corners.mixedContacts(order, faces, edges, radius, 0), { faces: [expected], edges: [] });
    }
}

// With only one type of constraint the two interfaces must agree exactly.
const bounce = { ...face, restitution: 0.5, bounceThreshold: 1 / 256, friction: 0.5 };
for (const [links, faces, edges] of [
    [[], [], []], [[[0, 7]], [], []], [[], [bounce], []], [[], [], [{ ...edge, friction: 0.5 }]],
]) {
    const mesh = await truss(), reference = await truss();
    for (let i = 0; i < 4; i++) {
        const expected = faces.length ? reference.stepProjectedFaces(dt, links, faces, options)
            : edges.length ? reference.stepProjectedEdges(dt, links, edges, options)
            : reference.stepProjected(dt, links, options);
        assert.deepEqual(mesh.stepProjectedMixed(dt, links, faces, edges, options), expected);
        assert.deepEqual(snapshot(mesh), snapshot(reference));
    }
}

// Pin endpoint 4 at its initial location. Even a bad final edge must leave
// all three constraint groups and the underlying mesh ready for retry.
const mesh = await truss();
const links = [[4, mesh.addNode(initial[4], true)]];
const before = snapshot(mesh);
const triangles = [face.face], segments = [edge.first, edge.second];
assert.deepEqual(mesh.mixedContacts([], [], [], radius, 0), { faces: [], edges: [] });
assert.deepEqual(mesh.mixedContacts([0], triangles, [], radius, 0), { faces: [face], edges: [] });
assert.deepEqual(mesh.mixedContacts([], [], segments, radius, 0), { faces: [], edges: [edge] });
assert.deepEqual(snapshot(mesh), before);
for (const [ids, faces, edges, r = radius, mu = 0] of [
    [[0, 0], triangles, segments], [[7], triangles, segments], [[0], [[1, 2, 3], [3, 2, 1]], segments],
    [[0], [[1, 2, -1]], segments], [[0], triangles, [[0, 4], [4, 0]]], [[0], triangles, [[5, 6], [2, 2]]],
    [[0], triangles, segments, 0], [[0], triangles, segments, NaN],
    [[0], triangles, segments, radius, -1], [[0], triangles, segments, radius, Infinity],
]) {
    assert.throws(() => mesh.mixedContacts(ids, faces, edges, r, mu), RangeError);
    assert.deepEqual(snapshot(mesh), before);
}
for (const args of [
    [[[4, 4]], [face], [edge]], [links, [{ ...face, bounceThreshold: -1 }], [edge]],
    [links, [{ ...face, node: 7 }], [edge]], [links, [face], [{ ...edge, first: [0, 5] }]],
    [links, [face], [edge, { ...edge, first: [7, 8], second: [9, 10] }]],
    [links, [face], [edge], { maxIterations: 0 }],
]) {
    assert.throws(() => mesh.stepProjectedMixed(dt, ...args), RangeError);
    assert.deepEqual(snapshot(mesh), before);
}

// First-step impulses at nodes 0 and 4 determine the three reaction slots.
// Each free node has mass 2. Edge weights are 5/8 and 3/8 at first contact.
const forces = mesh.stepProjectedMixed(dt, links, [face], [edge], options);
assert.equal(forces.length, 3);
const [pin, tip, upper] = forces;
for (const f of forces) assert.ok(Math.hypot(...f) > 0);
for (const [j, load] of [1, 0, -8].entries()) {
    assert.ok(Math.abs(2 * mesh.node(0).velocity[j] - dt * (load + tip[j] + 5 / 8 * upper[j])) < 1e-13);
    assert.ok(Math.abs(2 * mesh.node(4).velocity[j] - dt * (pin[j] + 3 / 8 * upper[j])) < 1e-13);
}

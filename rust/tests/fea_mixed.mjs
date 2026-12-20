// Coupled ChSolverLumpedPSOR contact blocks sharing one free tip.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMesh } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const dt = 1 / 128, radius = 1 / 8;
const initial = [[0, 0, radius], [-1, -1, 0], [1, -1, 0], [0, 1, 0],
    [1, 0, radius], [3 / 8, -5 / 8, 0], [3 / 8, 3 / 8, 0]];
const face = { node: 0, face: [1, 2, 3], radius, friction: 0 };
const edge = { first: [0, 4], second: [5, 6], radius, friction: 0 };
const options = { stabilization: 0.75, maxRecoverySpeed: 1 / 256, maxIterations: 4 };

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

async function replay(file, select, { edgeSettings, impact = {}, radii } = {}) {
    const csv = await readFile(new URL(file, import.meta.url), "utf8");
    const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
    assert.equal(rows.length, 128);
    for (const [id, friction] of [0, 0.5].entries()) {
        const mesh = await truss();
        const faceLaw = { radius, friction };
        const edgeLaw = edgeSettings ? edgeSettings(friction) : faceLaw;
        const faces = [{ ...face, ...faceLaw }];
        const edges = radii ? [{ first: edge.first, second: edge.second, radii, friction }] : [{ ...edge, ...edgeLaw }];
        const fixed = initial.map((_, i) => mesh.node(i + 7));
        for (let step = 1; step <= 64; step++) {
            const [mu, index, time, ...data] = rows[id * 64 + step - 1];
            const label = `${file}, ${select ? "detected" : "explicit"} mu=${mu}, step ${step}`;
            assert.deepEqual([mu, index, time, data.length], [friction, step, step * dt, 49]);
            if (step === 33) mesh.setLoad(0, [0, 0, 8]);
            const mask = data[42];
            const expected = { faces: mask & 1 ? faces : [], edges: mask & 2 ? edges : [] };
            assert.deepEqual(mesh.nodeFaceContacts([0], [face.face], radius, friction), expected.faces, label);
            const segments = [edge.first, edge.second];
            const separate = radii ? mesh.sweptEdgeContacts(segments, radii, friction)
                : mesh.edgeContacts(segments, edgeLaw.radius, edgeLaw.friction);
            assert.deepEqual(separate, expected.edges, label);
            let active = { faces, edges };
            if (select) {
                const inputs = [[0], [face.face], segments];
                if (radii) active = mesh.sweptMixedContacts(...inputs, radii, faceLaw, friction);
                else if (edgeSettings) active = mesh.mixedContactsWith(...inputs, faceLaw, edgeLaw);
                else active = mesh.mixedContacts(...inputs, radius, friction);
                assert.deepEqual(active, expected, label);
            }
            const pairs = active.edges.map(e => ({ ...e, ...impact }));
            const reactions = mesh.stepProjectedMixed(dt, [], active.faces, pairs, options);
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

const impact = { restitution: 0.5, bounceThreshold: 1 / 256 };
for (const select of [false, true]) {
    await replay("fea-mixed.csv", select);
    await replay("fea-mixed-rebound.csv", select, { impact });
    await replay("fea-mixed-radii.csv", select, { impact, radii: [1 / 32, 3 / 32] });
}
await replay("fea-materials.csv", true, {
    edgeSettings: mu => ({ radius: radius + 1 / 1024, friction: 0.5 - mu }),
});

// A split pair and a combined-radius pair can share the same solve.
// The inactive pair keeps its output slot even when it precedes the hit.
{
    const combined = await truss(), split = await truss();
    const miss = { ...edge, radius: radius / 2 };
    const direct = { first: edge.first, second: edge.second, friction: 0, radii: [0, radius], ...impact };
    const swapped = { ...direct, first: edge.second, second: edge.first, radii: [radius, 0] };
    const [tip, upper, absent] = combined.stepProjectedMixed(dt, [], [face], [direct, miss], options);
    const [otherTip, gap, lower] = split.stepProjectedMixed(dt, [], [face], [miss, swapped], options);
    assert.equal(Math.hypot(...absent, ...gap), 0);
    assert.ok(upper[2] > 0);
    tip.forEach((x, j) => assert.ok(Math.abs(x - otherTip[j]) < 1e-12));
    upper.forEach((x, j) => assert.ok(Math.abs(x + lower[j]) < 1e-12));
}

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
        // Only identical boundary witnesses compete. The larger reach wins
        // even if its sliding coefficient is smaller. Equal reach favors the face.
        const targets = inputs.slice(0, 3);
        for (const edgeRadius of [radius / 2 + 1 / 64, radius, radius + 1 / 64]) {
            const faceLaw = Object.freeze({ radius, friction: 0.75 });
            const edgeLaw = Object.freeze({ radius: edgeRadius, friction: 0.125 });
            assert.deepEqual(patch.mixedContactsWith(...targets, faceLaw, edgeLaw), {
                faces: x > 0 || radius >= edgeRadius ? [{ ...face, ...faceLaw }] : [],
                edges: x > 0 || edgeRadius > radius ? [{ first, second, ...edgeLaw }] : [],
            });
            const radii = [1 / 32, edgeRadius - 1 / 32];
            assert.deepEqual(patch.sweptMixedContacts(...targets, radii, faceLaw, edgeLaw.friction), {
                faces: x > 0 || radius >= edgeRadius ? [{ ...face, ...faceLaw }] : [],
                edges: x > 0 || edgeRadius > radius ? [{ first, second, radii, friction: edgeLaw.friction }] : [],
            });
        }
        assert.deepEqual(inputs, original);
        assert.deepEqual(state(), before);
    }
}

// Two incident probe edges and the node-face query share a witness.
// Only the second edge reaches farther than the face. Reducing that
// edge to a tie must give the face ownership again.
{
    const patch = await createMesh(module);
    patch.addNode([0, 0, 1 / 16]);
    for (const p of [[0, -1, 0], [0, 1, 0], [1, 0, 0], [0, 0, 1], [-1, 0, 1]]) patch.addNode(p, true);
    const segments = [[0, 4], [0, 5], [1, 2]];
    const select = r => patch.sweptMixedContacts([0], [face.face], segments,
        [1 / 32, r, 1 / 16], { radius, friction: 0 }, 0.5);
    assert.deepEqual(select(3 / 32), {
        faces: [],
        edges: [{ first: segments[1], second: segments[2], radii: [3 / 32, 1 / 16], friction: 0.5 }],
    });
    assert.deepEqual(select(1 / 16), { faces: [face], edges: [] });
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
    [[], [], [{ ...edge, ...impact }]],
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

// In a single sweep the resting face is visited before the approaching
// lower edge. Only the edge has restitution, with a predicted rebound of dt.
for (const [bounceThreshold, rebound] of [[dt / 2, dt], [dt, 0]]) {
    const moving = await truss();
    moving.setLoad(0, [0, 0, 0]);
    for (const i of edge.second) moving.setLoad(i, [0, 0, 4]);
    const pair = { ...edge, restitution: 0.5, bounceThreshold };
    const [resting, hit] = moving.stepProjectedMixed(dt, [], [face], [pair], { maxIterations: 1 });
    assert.equal(Math.hypot(...resting), 0);
    assert.ok(Math.abs(hit[2] * dt * (17 / 32) - (2 * dt + rebound)) < 1e-13);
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
// Both gaps start at exactly 1/8. Vary each contact distance independently.
const touching = { radius, friction: 0.25 }, short = { radius: radius - 1 / 1024, friction: 0.5 };
const detect = (a, b) => mesh.mixedContactsWith([0], triangles, segments, a, b);
for (const a of [short, touching]) {
    for (const b of [short, touching]) {
        assert.deepEqual(detect(a, b), {
            faces: a === touching ? [{ ...face, ...a }] : [],
            edges: b === touching ? [{ ...edge, ...b }] : [],
        });
    }
}
for (const bad of [null, undefined, { radius }, { friction: 0 }, { ...touching, radius: 0 },
    { ...touching, radius: Infinity }, { ...touching, friction: -1 }, { ...touching, friction: NaN },
    { ...touching, unknown: true }]) {
    assert.throws(() => mesh.sweptMixedContacts([0], triangles, segments, [0, radius], bad, 0), RangeError);
    assert.throws(() => detect(bad, touching), RangeError);
    assert.throws(() => detect(touching, bad), RangeError);
}
const swept = (radii, mu = 0) => mesh.sweptMixedContacts([0], triangles, segments, radii, touching, mu);
assert.deepEqual(swept([0, 0]), { faces: [{ ...face, ...touching }], edges: [] });
assert.deepEqual(swept(new Float64Array([0, radius])), {
    faces: [{ ...face, ...touching }], edges: [{ first: edge.first, second: edge.second, radii: [0, radius], friction: 0 }],
});
for (const invalid of [[radius], [0, 0, 0], [-1, 2], [Infinity, 0], [0, NaN], [Number.MAX_VALUE, Number.MAX_VALUE]]) {
    assert.throws(() => swept(invalid), RangeError);
}
assert.throws(() => swept([radius, 0], -1), RangeError);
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
    [links, [face], [{ ...edge, restitution: 1.1 }]], [links, [face], [{ ...edge, restitution: NaN }]],
    [links, [face], [{ ...edge, bounceThreshold: -1 }]], [links, [face], [{ ...edge, bounceThreshold: Infinity }]],
    [links, [face], [edge, { ...edge, radii: [0, radius] }]],
    ...[[0, 0], [2, -1], [Infinity, 0], [Number.MAX_VALUE, Number.MAX_VALUE], [radius]]
        .map(radii => [links, [face], [edge, { first: edge.first, second: edge.second, friction: 0, radii }]]),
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

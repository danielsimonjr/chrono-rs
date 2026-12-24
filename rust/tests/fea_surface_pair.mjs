// Select inter-surface contact from indexed triangles, then solve the pairs.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMesh } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("fea-edge-radii.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
const dt = 1 / 128, radius = 1 / 8, radii = [1 / 32, 3 / 32];
const options = { stabilization: 0.75, maxRecoverySpeed: 1 / 256, maxIterations: 4 };
const empty = { faces: [], edges: [] };
assert.equal(rows.length, 128);

// Embed each moving edge in a triangle. Its far corner points away from
// the opposing segment, so only the reference edge pair can carry load.
for (const [id, friction] of [0, 0.5].entries()) {
    const mesh = await createMesh(module);
    const points = [[-3 / 8, 0, radius], [5 / 8, 0, radius], [0, -5 / 8, 0], [0, 3 / 8, 0]];
    points.forEach(p => mesh.addNode(p));
    points.forEach(([x, y, z], i) => mesh.addNode([x, y, z + (i < 2 ? 1 : -1)], true));
    points.forEach((_, i) => mesh.addBar(i, i + 4, { area: 0.25, density: 16, young: 400, damping: 1 / 64 }));
    mesh.addNode([1 / 8, 0, 4], true);
    mesh.addNode([0, -1 / 8, -4], true);
    const edge = { first: [0, 1], second: [2, 3], radii, friction };
    for (let step = 1; step <= 64; step++) {
        const [mu, index, time, ...data] = rows[id * 64 + step - 1];
        const label = `mu=${mu}, step ${step}`;
        assert.deepEqual([mu, index, time, data.length], [friction, step, step * dt, 28]);
        mesh.setLoad(0, step <= 32 ? [1, 0, -8] : [0, 0, 8]);
        const active = mesh.surfacePairContacts([[0, 1, 8]], [[2, 3, 9]], radii, friction);
        assert.deepEqual(active, { faces: [], edges: data[24] ? [edge] : [] }, label);
        const edges = active.edges.map(e => ({ ...e, restitution: 0.5, bounceThreshold: 1 / 256 }));
        const forces = mesh.stepProjectedMixed(dt, [], active.faces, edges, options);
        assert.equal(mesh.time, time);
        assert.equal(forces.length, data[24]);
        const [force = [0, 0, 0]] = forces;
        force.forEach((x, j) => assert.ok(Math.abs(x - data[25 + j]) < 5e-12,
            `${label}, force ${j}: ${x} vs ${data[25 + j]}`));
        const state = points.map((_, i) => mesh.node(i)).flatMap(n => [...n.position, ...n.velocity]);
        state.forEach((x, j) => assert.ok(Math.abs(x - data[j]) < 1e-12,
            `${label}, state ${j}: ${x} vs ${data[j]}`));
    }
}

// Both sides supply free probes. Each probe touches a shared edge of the
// opposite square. The first incident triangle owns the witness.
{
    const patch = await createMesh(module);
    function side(x) {
        const base = patch.addNode([x, 0, radius]);
        const tip = [[x - 1, 0, 1], [x + 1, 0, 1]].map(p => patch.addNode(p, true));
        const [a, b, c, d] = [[-1, -1], [1, -1], [1, 1], [-1, 1]].map(([dx, y]) =>
            patch.addNode([-x + dx, y, 0], true));
        return [[base, ...tip], [a, b, c], [a, c, d]];
    }
    const left = side(-4), right = side(4);
    for (const [a, b] of [[left, right], [right, left]]) {
        const faces = [a, b].map((surface, i) => ({
            node: surface[0][0], face: (i ? a : b)[1], radius, friction: 0.25,
        }));
        assert.deepEqual(patch.surfacePairContacts(a, b, radii, 0.25), { faces, edges: [] });
        assert.deepEqual(patch.surfacePairContacts(a, b, [0, radius - 1 / 1024], 0.25), empty);
    }
}

// Reciprocal vertex probes identify a single boundary contact. Only the
// first free probe owns it, and no edge-endpoint pair duplicates it.
{
    const patch = await createMesh(module);
    for (const sign of [-1, 1]) {
        patch.addNode([sign / 16, 0, 0]);
        patch.addNode([sign, 0, 0], true);
        patch.addNode([sign / 16, sign, 0], true);
    }
    const a = [0, 1, 2], b = [3, 4, 5];
    for (const [first, second] of [[a, b], [b, a]]) {
        assert.deepEqual(patch.surfacePairContacts([first], [second], radii, 0), {
            faces: [{ node: first[0], face: second, radius, friction: 0 }], edges: [],
        });
    }
}

// The upper edge is shared. Both opposite corners must point away from
// the lower edge for an interior edge contact. A flat neighbor also vetoes it.
{
    const patch = await createMesh(module);
    for (const p of [[-1, 0, radius], [1, 0, radius], [0, -1, 2], [0, 1, 2],
        [0, -1, 0], [0, 1, 0], [0, 0, -2], [0, 1, radius], [0, 2, -1]]) patch.addNode(p, false);
    const first = [[0, 1, 2], [1, 0, 3]], second = [[4, 5, 6]];
    const query = (a, b, r = radii, mu = 0) => patch.surfacePairContacts(a, b, r, mu);
    const edge = { first: [0, 1], second: [4, 5], radii, friction: 0 };
    assert.deepEqual(query(first, second), { faces: [], edges: [edge] });
    assert.deepEqual(query([new Uint32Array(second[0])], first, new Float64Array([0, radius])), {
        faces: [], edges: [{ first: edge.second, second: edge.first, radii: [0, radius], friction: 0 }],
    });
    for (const vertex of [7, 8]) {
        const result = query([first[0], [1, 0, vertex]], second);
        assert.ok(!result.edges.some(e => e.first.includes(0) && e.first.includes(1)));
    }

    const middle = patch.addNode([0, 0, radius], true);
    const snapshot = () => [patch.time, ...Array.from({ length: 10 }, (_, i) => patch.node(i))];
    const before = snapshot();
    for (const args of [
        [null, second], [first, null], [[[0, 1]], second], [[[0, 1, 2, 3]], second],
        [[[0, 0, 1]], second], [[[0, 1, -1]], second], [first, [[4, 5, 10]]], [first, [[4, 5, 0.5]]],
        [[[0, 1, middle]], second], [first, [[0, 4, 5]]], [[...first, [2, 1, 0]], second], [first, [...second, second[0]]],
        ...[null, [radius], [0, radius, 0], [0, 0], [-1, 2], [NaN, 0], [0, Infinity],
            [Number.MAX_VALUE, Number.MAX_VALUE]].map(r => [first, second, r]),
        [first, second, radii, -1], [first, second, radii, Infinity],
    ]) {
        assert.throws(() => query(...args), RangeError);
        assert.deepEqual(snapshot(), before);
    }
}

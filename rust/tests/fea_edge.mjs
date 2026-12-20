// ChSolverLumpedPSOR with two deforming segments and four endpoint masses.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMesh } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("fea-edge.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
const dt = 1 / 128, radius = 1 / 8;
const initial = [[-3 / 8, 0, radius], [5 / 8, 0, radius], [0, -5 / 8, 0], [0, 3 / 8, 0]];
const material = { area: 0.25, density: 16, young: 400, damping: 1 / 64 };
const pair = { first: [0, 1], second: [2, 3], radius, friction: 0 };
const options = { stabilization: 0.75, maxRecoverySpeed: 1 / 256, maxIterations: 4 };
assert.equal(rows.length, 128);

async function truss(points, fixedLower = false) {
    const mesh = await createMesh(module);
    points.forEach((p, i) => mesh.addNode(p, fixedLower && i >= 2));
    points.forEach(([x, y, z], i) => mesh.addNode([x, y, z + (i < 2 ? 1 : -1)], true));
    points.forEach((_, i) => mesh.addBar(i, i + 4, material));
    return mesh;
}

const sub = (a, b) => a.map((x, i) => x - b[i]);
const dot = (a, b) => a.reduce((s, x, i) => s + x * b[i], 0);

// Both closest points remain interior in this trajectory. The connecting
// vector is orthogonal to both segment directions.
function witnesses([a, b, c, d]) {
    const u = sub(b, a), v = sub(d, c), p = sub(c, a);
    const uu = dot(u, u), uv = dot(u, v), vv = dot(v, v);
    const det = uu * vv - uv * uv;
    const s = (dot(p, u) * vv - dot(p, v) * uv) / det;
    const t = (dot(p, u) * uv - dot(p, v) * uu) / det;
    assert.ok(s > 0 && s < 1 && t > 0 && t < 1);
    const distance = Math.hypot(...p.map((x, j) => x - s * u[j] + t * v[j]));
    return { distance, weights: [1 - s, s, t - 1, -t] };
}

for (const [id, friction] of [0, 0.5].entries()) {
    const mesh = await truss(initial);
    const fixed = initial.map((_, i) => mesh.node(i + 4));
    const nodes = () => initial.map((_, i) => mesh.node(i));
    const edges = [{ ...pair, friction }];
    for (let step = 1; step <= 64; step++) {
        const [mu, index, time, ...data] = rows[id * 64 + step - 1];
        assert.deepEqual([mu, index, time, data.length], [friction, step, dt * step, 28]);
        const load = step <= 32 ? [1, 0, -8] : [0, 0, 8];
        mesh.setLoad(0, load);
        const before = nodes();
        const bars = initial.map((_, i) => mesh.bar(i));
        const { distance, weights } = witnesses(before.map(n => n.position));
        const label = `mu=${mu}, step ${step}`;
        assert.equal(Number(distance <= radius), data[24], label);
        const reactions = mesh.stepProjectedEdges(dt, [], edges, options);
        assert.equal(mesh.time, time);
        assert.ok(Array.isArray(reactions) && reactions.length === 1);
        const [force] = reactions;
        assert.ok(Array.isArray(force) && force.length === 3);
        force.forEach((x, j) => assert.ok(Math.abs(x - data[25 + j]) < 5e-12,
            `${label}, force ${j}: ${x} vs ${data[25 + j]}`));
        if (!data[24]) assert.equal(Math.hypot(...force), 0);
        const after = nodes();
        after.flatMap(n => [...n.position, ...n.velocity]).forEach((x, j) =>
            assert.ok(Math.abs(x - data[j]) < 1e-12, `${label}, state ${j}: ${x} vs ${data[j]}`));

        // Compare the impulse at each endpoint after removing bar and applied loads.
        before.forEach(({ velocity, position, mass }, i) => {
            const axis = sub(fixed[i].position, position);
            force.forEach((f, j) => {
                const passive = axis[j] * bars[i].force / bars[i].length + (i === 0 ? load[j] : 0);
                const impulse = mass * (after[i].velocity[j] - velocity[j]) - dt * passive;
                assert.ok(Math.abs(impulse - dt * weights[i] * f) < 1e-13, `${label}, impulse ${i},${j}`);
            });
        });
    }
    assert.deepEqual(initial.map((_, i) => mesh.node(i + 4)), fixed);
}

// The fixed lower edge touches the upper edge one quarter of the way along.
// Inverse effective mass is ((3/4)^2 + (1/4)^2) / 2 = 5/16. Reversing the
// pair changes the reported force direction but keeps the same endpoint motion.
const skew = [[-1, 0, radius], [3, 0, radius], [0, -1, 0], [0, 1, 0]];
for (const reverse of [false, true]) {
    const mesh = await truss(skew, true);
    for (const i of pair.first) mesh.setLoad(i, [0, 0, -8]);
    const edge = reverse ? { ...pair, first: pair.second, second: pair.first } : pair;
    const [miss, force] = mesh.stepProjectedEdges(dt, [], [{ ...edge, radius: radius / 2 }, edge]);
    assert.equal(Math.hypot(...miss), 0);
    assert.ok(Math.abs(force[2] - (reverse ? -1 : 1) * 64 / 5) < 1e-12);
    assert.ok(Math.abs(mesh.node(0).velocity[2] - 0.8 * dt) < 1e-13);
    assert.ok(Math.abs(mesh.node(1).velocity[2] + 2.4 * dt) < 1e-13);
    for (const i of pair.second) assert.deepEqual(mesh.node(i).position, skew[i]);
}

// Coincident witnesses have no unique normal. A zero-length segment is
// invalid even when its two node IDs are different.
const mesh = await truss(skew);
const duplicate = mesh.addNode(skew[0], true);
const crossing = [[0, -1, radius], [0, 1, radius]].map(p => mesh.addNode(p, true));
mesh.setLoad(0, [0, 0, -8]);
const snapshot = () => [mesh.time, ...skew.map((_, i) => mesh.node(i)), ...skew.map((_, i) => mesh.bar(i))];
const before = snapshot();
for (const invalid of [
    { first: [0, duplicate] }, { second: crossing }, { first: [4, 5], second: [6, 7] },
    { first: [0, 0] }, { second: [1, 2] }, { first: [1, 3] }, { second: [2, 2] },
    { first: [0] }, { second: [2, 3, 4] }, { first: [-1, 1] }, { second: [2, 11] },
    { first: [0, 1.5] }, { radius: 0 }, { radius: -1 }, { radius: Infinity },
    { friction: NaN }, { friction: -1 }, { unknown: true },
    ...Object.keys(pair).map(key => ({ [key]: undefined })),
]) {
    assert.throws(() => mesh.stepProjectedEdges(dt, [], [pair, { ...pair, ...invalid }]), RangeError);
    assert.deepEqual(snapshot(), before);
}
assert.throws(() => mesh.stepProjectedEdges(Number.MAX_VALUE, [], [pair]), RangeError);
assert.deepEqual(snapshot(), before);
assert.ok(mesh.stepProjectedEdges(dt, [], [pair])[0][2] > 0);

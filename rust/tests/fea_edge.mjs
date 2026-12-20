// ChSolverLumpedPSOR with two deforming segments and four endpoint masses.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMesh } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const dt = 1 / 128, radius = 1 / 8;
const initial = [[-3 / 8, 0, radius], [5 / 8, 0, radius], [0, -5 / 8, 0], [0, 3 / 8, 0]];
const material = { area: 0.25, density: 16, young: 400, damping: 1 / 64 };
const pair = { first: [0, 1], second: [2, 3], radius, friction: 0 };
const options = { stabilization: 0.75, maxRecoverySpeed: 1 / 256, maxIterations: 4 };

async function truss(points, fixedLower = false) {
    const mesh = await createMesh(module);
    points.forEach((p, i) => mesh.addNode(p, fixedLower && i % 4 >= 2));
    points.forEach(([x, y, z], i) => mesh.addNode([x, y, z + (i % 4 < 2 ? 1 : -1)], true));
    points.forEach((_, i) => mesh.addBar(i, i + points.length, material));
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

async function replay(file, select, { radii, ...impact } = {}) {
    const csv = await readFile(new URL(file, import.meta.url), "utf8");
    const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
    assert.equal(rows.length, 128);
    for (const [id, friction] of [0, 0.5].entries()) {
        const mesh = await truss(initial);
        const fixed = initial.map((_, i) => mesh.node(i + 4));
        const nodes = () => initial.map((_, i) => mesh.node(i));
        const segments = [pair.first, pair.second];
        const edges = radii ? [{ first: pair.first, second: pair.second, radii, friction }] : [{ ...pair, friction }];
        for (let step = 1; step <= 64; step++) {
            const [mu, index, time, ...data] = rows[id * 64 + step - 1];
            assert.deepEqual([mu, index, time, data.length], [friction, step, dt * step, 28]);
            const load = step <= 32 ? [1, 0, -8] : [0, 0, 8];
            mesh.setLoad(0, load);
            const before = nodes();
            const bars = initial.map((_, i) => mesh.bar(i));
            const { distance, weights } = witnesses(before.map(n => n.position));
            const label = `${file}, ${select ? "detected" : "explicit"} mu=${mu}, step ${step}`;
            assert.equal(Number(distance <= radius), data[24], label);
            let active = edges;
            if (select) {
                active = radii ? mesh.sweptEdgeContacts(segments, radii, friction)
                    : mesh.edgeContacts(segments, radius, friction);
                assert.deepEqual(active, data[24] ? edges : [], label);
            }
            const pairs = active.map(e => ({ ...e, ...impact }));
            const reactions = mesh.stepProjectedEdges(dt, [], pairs, options);
            assert.equal(mesh.time, time);
            assert.ok(Array.isArray(reactions) && reactions.length === active.length);
            const [force = [0, 0, 0]] = reactions;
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
}

const impact = { restitution: 0.5, bounceThreshold: 1 / 256 };
for (const select of [false, true]) {
    await replay("fea-edge.csv", select);
    await replay("fea-edge-rebound.csv", select, impact);
    await replay("fea-edge-radii.csv", select, { ...impact, radii: [1 / 32, 3 / 32] });
}

// Tilt only the upper edge during prediction. The offset of its surface
// point affects rebound, and must follow that edge when order is reversed.
async function strike(radii, reverse) {
    const mesh = await truss(initial);
    mesh.setLoad(0, [1, 0, -8]);
    const [first, second] = reverse ? [pair.second, pair.first] : [pair.first, pair.second];
    const split = { first, second, radii, friction: 0.5, ...impact };
    const [miss, force] = mesh.stepProjectedEdges(dt, [], [{ ...pair, radius: radius / 2 }, split], options);
    assert.equal(Math.hypot(...miss), 0);
    return { force, motion: initial.flatMap((_, i) => mesh.node(i).velocity) };
}
for (const radii of [[1 / 32, 3 / 32], [0, radius], [radius, 0]]) {
    const direct = await strike(radii, false);
    const reversed = await strike(new Float64Array([...radii].reverse()), true);
    direct.force.forEach((x, j) => assert.ok(Math.abs(x + reversed.force[j]) < 1e-12));
    direct.motion.forEach((x, j) => assert.ok(Math.abs(x - reversed.motion[j]) < 1e-13));
}

// Two independent contacts in one call. A combined radius must still
// give equal surface offsets when another pair uses asymmetric radii.
{
    const twin = await truss([...initial, ...initial.map(([x, y, z]) => [x + 4, y, z])]);
    for (const i of [0, 4]) twin.setLoad(i, [1, 0, -8]);
    const split = { first: [4, 5], second: [6, 7], radii: [1 / 32, 3 / 32], friction: 0.5, ...impact };
    const [equal, unequal] = twin.stepProjectedEdges(dt, [], [{ ...pair, friction: 0.5, ...impact }, split], options);
    for (const [force, radii] of [[equal, [1 / 16, 1 / 16]], [unequal, split.radii]]) {
        const single = await strike(radii, false);
        force.forEach((x, j) => assert.ok(Math.abs(x - single.force[j]) < 1e-12));
    }
    assert.notEqual(equal[2], unequal[2]);
}

// The lower edge translates without tilting, so every point approaches
// at 2 dt. With restitution 1/2, equality at dt must not rebound.
for (const [threshold, rebound] of [[dt / 2, dt], [dt, 0], [2 * dt, 0], [undefined, 0]]) {
    const mesh = await truss(initial);
    for (const i of pair.second) mesh.setLoad(i, [0, 0, 4]);
    const edge = { ...pair, restitution: 0.5 };
    if (threshold !== undefined) edge.bounceThreshold = threshold;
    const [force] = mesh.stepProjectedEdges(dt, [], [edge], options);
    const vz = i => mesh.node(i).velocity[2];
    const relative = (5 * vz(0) + 3 * vz(1) - 3 * vz(2) - 5 * vz(3)) / 8;
    assert.ok(Math.abs(relative - rebound) < 1e-13);
    assert.ok(Math.abs(dt * force[2] * (17 / 32) - (2 * dt + rebound)) < 1e-13);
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
    { restitution: -1 }, { restitution: 1.01 }, { restitution: Infinity },
    { bounceThreshold: -1 }, { bounceThreshold: NaN }, { bounceThreshold: null },
    { radii: [0, radius] },
    ...[null, [radius], [0, radius, 0], [0, 0], [-1, 2], [2, -1], [NaN, 1], [1, Infinity],
        [Number.MAX_VALUE, Number.MAX_VALUE]].map(radii => ({ radius: undefined, radii })),
    ...Object.keys(pair).map(key => ({ [key]: undefined })),
]) {
    assert.throws(() => mesh.stepProjectedEdges(dt, [], [pair, { ...pair, ...invalid }]), RangeError);
    assert.deepEqual(snapshot(), before);
}
for (const edges of [
    null, [pair.first, pair.first], [pair.first, [1, 0]], [pair.first, crossing], [[0, duplicate], pair.second],
    [[1, 1]], [[-1, 2]], [[0, 1.5]], [[0, 11]], [[0]], [[0, 1, 2]], Array(4473).fill(pair.first),
]) {
    assert.throws(() => mesh.edgeContacts(edges, radius, 0), RangeError);
    assert.deepEqual(snapshot(), before);
}
for (const [r, mu] of [[0, 0], [-1, 0], [Infinity, 0], [radius, -1], [radius, NaN]]) {
    assert.throws(() => mesh.edgeContacts([pair.first, pair.second], r, mu), RangeError);
    assert.deepEqual(snapshot(), before);
}
// Zero reach suppresses the pair before a coincident witness needs a normal.
assert.deepEqual(mesh.sweptEdgeContacts([pair.first, crossing], [0, 0], 0), []);
for (const invalid of [null, [radius], [0, 0, 0], [-1, 2], [2, -1], [Infinity, 0], [0, NaN],
    [Number.MAX_VALUE, Number.MAX_VALUE]]) {
    assert.throws(() => mesh.sweptEdgeContacts([pair.first, pair.second], invalid, 0), RangeError);
}
assert.throws(() => mesh.sweptEdgeContacts([pair.first, pair.second], [0, radius], -1), RangeError);
assert.deepEqual(snapshot(), before);
assert.throws(() => mesh.stepProjectedEdges(Number.MAX_VALUE, [], [pair]), RangeError);
assert.deepEqual(snapshot(), before);
assert.ok(mesh.stepProjectedEdges(dt, [], [pair])[0][2] > 0);

// A fixed crossbar passing the joint between two horizontal edges. When
// both closest points are the shared endpoint the first pair owns it.
// A small shift puts the closest point inside the right edge instead.
{
    const joint = await createMesh(module);
    for (const x of [-1, 0, 1]) joint.addNode([x, 0, 0]);
    const crossbar = (x, z) => [-1, 1].map(y => joint.addNode([x, y, z], true));
    const left = [0, 1], right = [1, 2];
    const touching = crossbar(0, radius);
    const shifted = crossbar(1 / 32, radius / 2);
    const distant = crossbar(0, radius + 1 / 1024);
    const detect = edges => joint.edgeContacts(edges, radius, 0.25);
    const hit = (first, second) => ({ first, second, radius, friction: 0.25 });
    assert.deepEqual(detect([left, right]), []);
    assert.deepEqual(detect([new Uint32Array(left), touching]), [hit(left, touching)]);
    assert.deepEqual(detect([touching, shifted]), []);
    assert.deepEqual(detect([left, right, distant]), []);
    assert.deepEqual(detect([left, right, touching]), [hit(left, touching)]);
    assert.deepEqual(detect([touching, right, left]), [hit(touching, right)]);
    assert.deepEqual(detect([left, right, shifted]), [hit(right, shifted)]);
    assert.deepEqual(detect([shifted, left, right]), [hit(shifted, right)]);

    // At a shared endpoint, greater combined radius takes priority over list order.
    const swept = (edges, radii) => joint.sweptEdgeContacts(edges, new Float64Array(radii), 0.25);
    const split = (first, second, radii) => ({ first, second, radii, friction: 0.25 });
    const small = 3 / 32, bar = 1 / 32;
    assert.deepEqual(swept([left, right, touching], [small, radius, bar]), [split(right, touching, [radius, bar])]);
    assert.deepEqual(swept([touching, left, right], [bar, small, radius]), [split(touching, right, [bar, radius])]);
    assert.deepEqual(swept([left, right, touching], [small, small, bar]), [split(left, touching, [small, bar])]);
}

// Three independent edges at different heights produce exactly three
// interior pairs in input order, even with the endpoints reversed.
{
    const group = await createMesh(module);
    const segment = (x, y, z) => [1, -1].map(sign => group.addNode([sign * x, sign * y, z]));
    const a = segment(1, 0, 0), b = segment(0, 1, radius / 2), c = segment(1, 1, radius);
    const edges = [c, a, b];
    const expected = [[c, a], [c, b], [a, b]].map(([first, second]) => ({ first, second, radius, friction: 0 }));
    assert.deepEqual(group.edgeContacts(edges, radius, 0), expected);
    // Only the middle edge has a radius. Both touching pairs keep their
    // input orientation, while the two zero-radius edges never interact.
    assert.deepEqual(group.sweptEdgeContacts(edges, [0, radius, 0], 0), [
        { first: c, second: a, radii: [0, radius], friction: 0 },
        { first: a, second: b, radii: [radius, 0], friction: 0 },
    ]);
}

// A subtraction at the AABB boundary rounds differently from the sum of
// the sweep radii. Keep the exact tangent, then reject a slightly wider gap.
for (const z of [0.1 + 0.2, 0.1 + 0.2 + Number.EPSILON]) {
    const mesh = await truss([[-1, 0, 0], [1, 0, 0], [0, -1, z], [0, 1, z]]);
    const hits = mesh.sweptEdgeContacts([[0, 1], [2, 3]], [0.1, 0.2], 0);
    assert.equal(hits.length, z === 0.1 + 0.2 ? 1 : 0);
}

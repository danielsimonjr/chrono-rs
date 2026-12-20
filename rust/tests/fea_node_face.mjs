// ChSolverLumpedPSOR with an independently moving node and triangular face.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMesh } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("fea-node-face.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
const dt = 1 / 128, radius = 1 / 8;
const initial = [[0, 0, radius], [-1, -1, 0], [1, -1, 0], [0, 1, 0]];
const material = { area: 0.25, density: 16, young: 400, damping: 1 / 64 };
const contact = { node: 0, face: [1, 2, 3], radius, friction: 0 };
const options = { stabilization: 0.75, maxRecoverySpeed: 1 / 256, maxIterations: 4 };
assert.equal(rows.length, 128);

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
        const label = `mu=${mu}, step ${step}`;
        assert.equal(Number(distance <= radius), data[24], label);
        const reactions = mesh.stepProjectedFaces(dt, [], faces, options);
        assert.equal(mesh.time, time);
        assert.deepEqual(initial.map((_, i) => mesh.node(i + 4)), fixed);
        assert.ok(Array.isArray(reactions) && reactions.length === 1);
        const [force] = reactions;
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

const mesh = await truss([1, 2]);
mesh.setLoad(0, [0, 0, -8]);
const snapshot = () => [mesh.time, ...initial.map((_, i) => mesh.node(i)), ...initial.map((_, i) => mesh.bar(i))];
const before = snapshot();
for (const invalid of [
    { node: 4 }, { node: 8 }, { node: 1.5 }, { face: [0, 2, 3] }, { face: [1, 2, 2] },
    { face: [1, 2] }, { face: [1, 2, 3, 4] }, { face: [-1, 2, 3] }, { face: [1, 2, 8] },
    { radius: 0 }, { radius: -1 }, { radius: NaN }, { friction: Infinity }, { friction: -1 },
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

// ChSolverLumpedPSOR as a node crosses two moving triangles sharing edge 1–2.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMesh } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("fea-seam.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
const radius = 1 / 8, dt = 1 / 128;
const initial = [[-1 / 32, 0, radius], [0, -1, 0], [0, 1, 0], [-1, 0, 0], [1, 0, 0]];
const faces = [[1, 2, 3], [2, 1, 4]];
const settings = { stabilization: 0.75, maxRecoverySpeed: 1 / 256, maxIterations: 4 };
assert.equal(rows.length, 192);

const sub = (a, b) => a.map((x, i) => x - b[i]);
const dot = (a, b) => a.reduce((s, x, i) => s + x * b[i], 0);

// Every active witness in this fixture lies inside its triangle. Reconstruct
// the share of the equal and opposite impulse at each of its three vertices.
function weights(nodes, [i, j, k]) {
    const a = nodes[i].position;
    const p = sub(nodes[0].position, a), u = sub(nodes[j].position, a), v = sub(nodes[k].position, a);
    const uu = dot(u, u), uv = dot(u, v), vv = dot(v, v);
    const det = uu * vv - uv * uv;
    const s = (dot(p, u) * vv - dot(p, v) * uv) / det;
    const t = (dot(p, v) * uu - dot(p, u) * uv) / det;
    assert.ok(s > 0 && t > 0 && s + t < 1);
    return [1 - s - t, s, t];
}

for (const [id, friction] of [0, 0.125].entries()) {
    const mesh = await createMesh(module);
    initial.forEach(p => mesh.addNode(p));
    initial.forEach(([x, y, z], i) => mesh.addNode([x, y, z + (i ? -1 : 1)], true));
    initial.forEach((_, i) => mesh.addBar(i, i + 5, { area: 0.25, density: 16, young: 400, damping: 1 / 64 }));
    const fixed = initial.map((_, i) => mesh.node(i + 5));
    const nodes = () => initial.map((_, i) => mesh.node(i));
    let lastLeft = 0, firstRight = 0;
    for (let step = 1; step <= 96; step++) {
        const [mu, index, time, ...data] = rows[id * 96 + step - 1];
        assert.deepEqual([mu, index, time, data.length], [friction, step, step * dt, 37]);
        const label = `mu=${mu}, step ${step}`;
        const load = step <= 64 ? [4, 0, -8] : [0, 0, 8];
        mesh.setLoad(0, load);
        const before = nodes();
        const bars = initial.map((_, i) => mesh.bar(i));
        const active = mesh.nodeFaceContacts([0], faces, radius, friction);
        const mask = data[30];
        const expected = faces.filter((_, i) => mask & (1 << i));
        assert.deepEqual(active, expected.map(face => ({ node: 0, face, radius, friction })), label);
        if (mask & 1) lastLeft = step;
        if (mask & 2) firstRight ||= step;
        const reactions = mesh.stepProjectedFaces(dt, [], active, settings);
        assert.equal(reactions.length, active.length);
        assert.equal(mesh.time, time);
        const after = nodes();
        after.flatMap(n => [...n.position, ...n.velocity]).forEach((x, j) =>
            assert.ok(Math.abs(x - data[j]) < 1e-12, `${label}, state ${j}: ${x} vs ${data[j]}`));

        const contact = initial.map(() => [0, 0, 0]);
        faces.forEach((face, i) => {
            const slot = expected.indexOf(face);
            const force = slot < 0 ? [0, 0, 0] : reactions[slot];
            force.forEach((x, j) => {
                const reference = data[31 + 3 * i + j];
                assert.ok(Math.abs(x - reference) < 5e-12, `${label}, face ${i}, force ${j}: ${x} vs ${reference}`);
            });
            if (slot < 0) return;
            const w = weights(before, face);
            force.forEach((x, j) => {
                contact[0][j] += x;
                face.forEach((node, k) => contact[node][j] -= w[k] * x);
            });
        });
        before.forEach(({ velocity, position, mass }, i) => {
            const axis = sub(fixed[i].position, position);
            velocity.forEach((v, j) => {
                const passive = axis[j] * bars[i].force / bars[i].length + (i ? 0 : load[j]);
                const impulse = mass * (after[i].velocity[j] - v);
                assert.ok(Math.abs(impulse - dt * (passive + contact[i][j])) < 1e-13,
                    `${label}, impulse ${i},${j}`);
            });
        });
    }
    // The frictionless crossover loads both faces together. Sliding friction
    // instead produces three steps of separation between the two faces.
    assert.deepEqual([lastLeft, firstRight], friction ? [25, 29] : [23, 23]);
    assert.deepEqual(initial.map((_, i) => mesh.node(i + 5)), fixed);
}

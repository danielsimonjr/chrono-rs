// Lumped semi-implicit steps of ChElementTetraCorot_4 under a persistent tip load.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMesh } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("fea-tetra-step.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 64);

const dt = 1 / 512, load = [1, 2, -0.5];
const mesh = await createMesh(module);
const points = [[0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1]];
const ids = points.map(p => mesh.addNode(p));
mesh.addTetra(ids, { density: 16, young: 400, poisson: 0.25 });
mesh.setCorotated(true);
mesh.setPositions([[1, [0.8, 0.6, 0]], [2, [-0.6, 0.8, 0]]]);
mesh.setLoad(3, load);

for (const [index, row] of rows.entries()) {
    const step = index + 1;
    assert.deepEqual([row.length, row[0], row[1]], [38, step, step * dt]);
    if (step === 33) {
        const positions = ids.map(i => mesh.node(i).position);
        mesh.relax();
        assert.equal(mesh.corotated(), true);
        assert.deepEqual(ids.map(i => mesh.referencePosition(i)), positions);
        for (const i of ids) assert.deepEqual(mesh.node(i).velocity, [0, 0, 0]);
    }
    // C++ samples the internal force at the start of each step, before
    // adding the external load. Node state is sampled after the update.
    const { forces } = mesh.tetraCorotated(0);
    const before = ids.map(i => mesh.node(i));
    mesh.step(dt);
    assert.equal(mesh.time, row[1]);
    const after = ids.map(i => mesh.node(i));
    const state = after.flatMap(node => [...node.position, ...node.velocity]);
    [...forces.flat(), ...state].forEach((value, i) => {
        const tolerance = i < 12 ? 1e-9 : 1e-11;
        assert.ok(Math.abs(value - row[i + 2]) < tolerance,
            `step ${step}, column ${i + 2}: ${value} vs ${row[i + 2]}`);
    });
    for (const i of ids) {
        assert.equal(after[i].mass, 2 / 3);
        for (const axis of [0, 1, 2]) {
            const force = forces[i][axis] + (i === 3 ? load[axis] : 0);
            const impulse = after[i].mass * (after[i].velocity[axis] - before[i].velocity[axis]);
            assert.ok(Math.abs(impulse - dt * force) < 1e-13);
        }
    }
}

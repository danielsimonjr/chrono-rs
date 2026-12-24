// ChLinkNodeFrameGeneric: a tetrahedron tip constrained in a rotated frame.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMesh } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("fea-static-frame.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
const masks = [1, 6, 7];
assert.equal(rows.length, masks.length * 8);

const position = [0, 0, 1], rotation = [0.8, 0, 0.6, 0];
// The attachment is rotated about Y. Project world vectors onto its axes.
function local([x, y, z]) {
    return [0.28 * x - 0.96 * z, y, 0.96 * x + 0.28 * z];
}

const tolerance = 1e-11;
for (const [group, mask] of masks.entries()) {
    const mesh = await createMesh(module);
    const points = [[0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1]];
    const ids = points.map((p, i) => mesh.addNode(p, i < 3));
    mesh.addTetra(ids, { density: 16, young: 400, poisson: 0.25 });
    mesh.setPositions([[1, [0.8, 0.6, 0]], [2, [-0.6, 0.8, 0]]]);
    const axes = [1, 2, 4].map(bit => Boolean(mask & bit));
    const frames = [{ node: 3, position, rotation, axes }];

    for (let trial = 1; trial <= 8; trial++) {
        const row = rows[group * 8 + trial - 1];
        const label = `mask ${mask}, trial ${trial}`;
        assert.deepEqual([row.length, ...row.slice(0, 3)], [49, mask, trial, Number(trial === 5)]);
        if (row[2]) mesh.relax();
        const load = row.slice(3, 6);
        mesh.setLoad(3, load);
        const { corrections, forces } = mesh.solveStaticFrames(frames, 100, tolerance);
        assert.equal(corrections, row[48], label);
        assert.deepEqual(forces.map(f => f.length), [3]);
        assert.equal(mesh.time, 0);
        const nodes = ids.map(i => mesh.node(i));
        for (const node of nodes) assert.deepEqual(node.velocity, [0, 0, 0]);
        const solid = mesh.tetraCorotated(0);
        const reaction = local(forces[0]);
        const state = [...nodes.flatMap(n => n.position), ...solid.strain, ...solid.stress,
            ...solid.forces.flat(), ...reaction, ...forces[0]];
        assert.equal(state.length, 42);
        state.forEach((value, i) => {
            const expected = row[i + 6];
            assert.ok(Math.abs(value - expected) < (i < 18 ? 1e-11 : 1e-9),
                `${label}, column ${i + 6}: ${value} vs ${expected}`);
        });

        // Locked directions have zero displacement, free directions zero
        // reaction. The tip must balance all three forces in world XYZ.
        const delta = local(nodes[3].position.map((v, i) => v - position[i]));
        for (const i of [0, 1, 2]) {
            assert.ok(Math.abs(axes[i] ? delta[i] : reaction[i]) <= tolerance, label);
            assert.ok(Math.abs(load[i] + solid.forces[3][i] + forces[0][i]) <= tolerance, label);
        }
    }
}

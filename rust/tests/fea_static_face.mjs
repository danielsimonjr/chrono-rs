// ChLinkNodeFace static equilibria on a deforming tetrahedral face.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMesh } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("fea-static-face.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 16);

// The offset follows the current unit normal, not the normal at setup.
function attachment([a, b, c], [s2, s3], offset) {
    const [x, y, z] = b.map((v, i) => v - a[i]);
    const [u, v, w] = c.map((p, i) => p - a[i]);
    const normal = [y * w - z * v, z * u - x * w, x * v - y * u];
    const length = Math.hypot(...normal);
    return a.map((p, i) => (1 - s2 - s3) * p + s2 * b[i] + s3 * c[i] + offset * normal[i] / length);
}

const tolerance = 1e-11;
for (const [group, offset] of [0, 1 / 8].entries()) {
    const mesh = await createMesh(module);
    const points = [[0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1]];
    const corners = points.map((p, i) => mesh.addNode(p, i < 3));
    mesh.addTetra(corners, { density: 16, young: 400, poisson: 0.25 });
    mesh.setPositions([[1, [0.8, 0.6, 0]], [2, [-0.6, 0.8, 0]]]);
    const node = mesh.addNode([0.2 + 0.6 * offset, 0.15 - 0.8 * offset, 0.5], false, 2);
    const face = [0, 1, 3], area = [0.25, 0.5];
    const links = [{ node, face, area, offset }];

    for (let trial = 1; trial <= 8; trial++) {
        const row = rows[8 * group + trial - 1];
        const label = `offset ${offset}, trial ${trial}`;
        assert.deepEqual([row.length, ...row.slice(0, 3)], [55, offset, trial, Number(trial === 5)]);
        if (row[2]) mesh.relax();
        const pointLoad = row.slice(6, 9);
        mesh.setLoad(3, row.slice(3, 6));
        mesh.setLoad(node, pointLoad);
        const { corrections, forces } = mesh.solveStaticFaces(links, 100, tolerance);
        assert.equal(corrections, row[54], label);
        assert.deepEqual(forces.map(f => f.length), [3]);
        assert.equal(mesh.time, 0);
        const nodes = [...corners, node].map(i => mesh.node(i));
        for (const n of nodes) assert.deepEqual(n.velocity, [0, 0, 0]);
        const solid = mesh.tetraCorotated(0);
        const state = [...nodes.flatMap(n => n.position), ...solid.strain, ...solid.stress, ...solid.forces.flat()];
        assert.equal(state.length, 39);
        state.forEach((value, i) => {
            const expected = row[i + 9];
            assert.ok(Math.abs(value - expected) < (i < 21 ? 1e-11 : 1e-9),
                `${label}, column ${i + 9}: ${value} vs ${expected}`);
        });
        const target = attachment(face.map(i => nodes[i].position), area, offset);
        for (const axis of [0, 1, 2]) {
            assert.ok(Math.abs(nodes[node].position[axis] - target[axis]) <= tolerance, label);
            // Chrono's getter reports the opposite sign from the physical force on the point.
            const force = forces[0][axis];
            assert.ok(Math.abs(force + row[48 + axis]) <= tolerance, label);
            assert.ok(Math.abs(force - row[51 + axis]) <= tolerance, label);
            assert.ok(Math.abs(force + pointLoad[axis]) <= tolerance, label);
        }
    }
}

// ChStaticNonLinearAnalysis with ChLinkNodeNode tying a point mass to a tetrahedron.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMesh } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("fea-static-links.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 8);

const tolerance = 1e-11;
for (const reverse of [false, true]) {
    const mesh = await createMesh(module);
    const points = [[0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1]];
    const corners = points.map((p, i) => mesh.addNode(p, i < 3));
    mesh.addTetra(corners, { density: 16, young: 400, poisson: 0.25 });
    const duplicate = mesh.addNode(points[3], false, 2);
    const ids = [...corners, duplicate];
    const links = [reverse ? [duplicate, 3] : [3, duplicate]];
    mesh.setPositions([[1, [0.8, 0.6, 0]], [2, [-0.6, 0.8, 0]]]);

    for (const [index, row] of rows.entries()) {
        const trial = index + 1;
        const label = `trial ${trial}, link ${links[0]}`;
        assert.deepEqual([row.length, row[0], row[1]], [51, trial, Number(trial === 5)]);
        if (row[1]) mesh.relax();
        const tipLoad = row.slice(2, 5), pointLoad = row.slice(5, 8);
        mesh.setLoad(3, tipLoad);
        mesh.setLoad(duplicate, pointLoad);
        const { corrections, forces } = mesh.solveStaticLinks(links, 100, tolerance);
        assert.equal(corrections, row[50], label);
        assert.deepEqual(forces.map(f => f.length), [3]);
        assert.equal(mesh.time, 0);
        const nodes = ids.map(i => mesh.node(i));
        for (const node of nodes) assert.deepEqual(node.velocity, [0, 0, 0]);

        // The API reports force on the first endpoint. Chrono's fixture
        // always records the force on the tetrahedral tip, node 3.
        const reaction = forces[0].map(f => reverse ? -f : f);
        const solid = mesh.tetraCorotated(0);
        const state = [...nodes.flatMap(n => n.position), ...solid.strain, ...solid.stress,
            ...solid.forces.flat(), ...reaction];
        assert.equal(state.length, 42);
        state.forEach((value, i) => {
            const expected = row[i + 8];
            assert.ok(Math.abs(value - expected) < (i < 21 ? 1e-11 : 1e-9),
                `${label}, column ${i + 8}: ${value} vs ${expected}`);
        });
        // Check coincidence and equilibrium separately for each free node.
        for (const axis of [0, 1, 2]) {
            assert.ok(Math.abs(nodes[3].position[axis] - nodes[duplicate].position[axis]) <= tolerance, label);
            assert.ok(Math.abs(pointLoad[axis] - reaction[axis]) <= tolerance, label);
            assert.ok(Math.abs(solid.forces[3][axis] + tipLoad[axis] + reaction[axis]) <= tolerance, label);
        }
    }
}

// Successive ChStaticNonLinearAnalysis equilibria with a rotated fixed base.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMesh } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));

async function replay(fixture, wrms) {
    const csv = await readFile(new URL(fixture, import.meta.url), "utf8");
    const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
    // SparseQR solve counts reported by ChSystem::GetSolverSolveCount.
    const residualCounts = [1, 6, 6, 6, 9, 10, 9, 10];
    assert.equal(rows.length, residualCounts.length);

    const mesh = await createMesh(module);
    const points = [[0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1]];
    const ids = points.map((p, i) => mesh.addNode(p, i < 3));
    mesh.addTetra(ids, { density: 16, young: 400, poisson: 0.25 });
    mesh.setPositions([[1, [0.8, 0.6, 0]], [2, [-0.6, 0.8, 0]]]);
    const tolerance = 1e-11;
    const positions = () => ids.flatMap(i => mesh.node(i).position);
    let reference = points.flat();

    for (const [index, row] of rows.entries()) {
        const trial = index + 1;
        assert.deepEqual([row.length, row[0], row[1]], [wrms ? 42 : 41, trial, Number(trial === 5)]);
        if (row[1]) {
            reference = positions();
            mesh.relax();
        }
        const load = row.slice(2, 5);
        mesh.setLoad(3, load);
        // The nonlinear static solve always uses corotation, independently of
        // the dynamic stepping mode. Carry the accepted tip to the next trial.
        const corrections = wrms ? mesh.solveStaticCorrection() : mesh.solveStaticNonlinear(100, tolerance);
        assert.equal(corrections, wrms ? row[41] : residualCounts[index], `${fixture}, trial ${trial}`);
        assert.equal(mesh.corotated(), false);
        assert.equal(mesh.time, 0);
        assert.deepEqual(ids.flatMap(i => mesh.referencePosition(i)), reference);
        for (const id of ids) assert.deepEqual(mesh.node(id).velocity, [0, 0, 0]);

        const { strain, stress, forces } = mesh.tetraCorotated(0);
        const state = [...positions(), ...strain, ...stress, ...forces.flat()];
        assert.equal(state.length, 36);
        state.forEach((value, i) => {
            const expected = row[5 + i];
            assert.ok(Math.abs(value - expected) < (i < 18 ? 1e-11 : 1e-9),
                `${fixture}, trial ${trial}, column ${5 + i}: ${value} vs ${expected}`);
        });
        // Only the residual test guarantees the free tip is balanced to
        // this tolerance. A repeat solve would advance the WRMS trajectory.
        if (wrms) continue;
        for (const axis of [0, 1, 2]) {
            assert.ok(Math.abs(forces[3][axis] + load[axis]) <= tolerance);
        }
        const accepted = positions();
        assert.equal(mesh.solveStaticNonlinear(100, tolerance), 0);
        assert.deepEqual(positions(), accepted);
    }
}

await replay("fea-tetra-static.csv", false);
await replay("fea-tetra-correction.csv", true);

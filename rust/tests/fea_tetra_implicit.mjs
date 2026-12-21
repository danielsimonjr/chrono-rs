// ChElementTetraCorot_4 with a fixed, rotated base and one free tip.
// Chrono advances the tip with EulerImplicitLinearized and SparseQR.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMesh } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));

async function replay(fixture, damping) {
    const { alpha, beta } = damping ?? { alpha: 0, beta: 0 };
    const csv = await readFile(new URL(fixture, import.meta.url), "utf8");
    const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
    assert.equal(rows.length, 64);

    const dt = 1 / 512, load = [1, 2, -0.5];
    const mesh = await createMesh(module);
    const points = [[0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1]];
    const ids = points.map((p, i) => mesh.addNode(p, i < 3));
    mesh.addTetra(ids, { density: 16, young: 400, poisson: 0.25 });
    mesh.setCorotated(true);
    if (damping) mesh.setTetraDamping(0, damping);
    mesh.setPositions([[1, [0.8, 0.6, 0]], [2, [-0.6, 0.8, 0]]]);
    mesh.setLoad(3, load);
    const base = ids.slice(0, 3).map(i => mesh.node(i));

    for (const [index, row] of rows.entries()) {
        const step = index + 1;
        assert.deepEqual([row.length, row[0], row[1]], [38, step, step * dt]);
        const previous = mesh.node(3).position;
        if (step === 33) {
            mesh.relax();
            assert.deepEqual(mesh.referencePosition(3), previous);
            assert.deepEqual(mesh.node(3).velocity, [0, 0, 0]);
            assert.equal(mesh.corotated(), true);
        }
        const { forces } = mesh.tetraCorotated(0);
        const viscous = mesh.tetraDampingForces(0);
        assert.deepEqual(viscous.map(f => f.length), [3, 3, 3, 3]);
        // The stiffness part of Rayleigh damping has zero net force. Only
        // the free tip contributes to mass-proportional damping.
        const incoming = mesh.node(3);
        for (const axis of [0, 1, 2]) {
            const net = viscous.reduce((sum, f) => sum + f[axis], 0);
            assert.ok(Math.abs(net + alpha * incoming.mass * incoming.velocity[axis]) < 1e-12);
        }
        const internal = forces.flatMap((f, i) => f.map((value, j) => value + viscous[i][j]));
        mesh.step(dt, "chronoImplicit");
        const nodes = ids.map(i => mesh.node(i));
        assert.equal(mesh.time, row[1]);
        assert.deepEqual(nodes.slice(0, 3), base);
        const tip = nodes[3];
        assert.equal(tip.mass, 2 / 3);
        for (const axis of [0, 1, 2]) {
            assert.ok(Math.abs(tip.position[axis] - previous[axis] - dt * tip.velocity[axis]) < 1e-15);
            if (step === 1) {
                // Initial rotation about Z leaves the free block diagonal.
                // Its entries are volume times G, G and lambda + 2G.
                const stiffness = (axis === 2 ? 480 : 160) / 6;
                const drag = alpha * tip.mass + beta * stiffness;
                const expected = dt * load[axis] / (tip.mass + dt * drag + dt * dt * stiffness);
                assert.ok(Math.abs(tip.velocity[axis] - expected) < 1e-14);
            }
        }

        // Internal forces are sampled before the solve, state immediately after.
        const state = nodes.flatMap(node => [...node.position, ...node.velocity]);
        [...internal, ...state].forEach((value, i) => {
            const tolerance = i < 12 ? 1e-9 : 1e-11;
            assert.ok(Math.abs(value - row[i + 2]) < tolerance,
                `${fixture}, step ${step}, column ${i + 2}: ${value} vs ${row[i + 2]}`);
        });
    }
}

await replay("fea-tetra-implicit.csv");
await replay("fea-tetra-damped.csv", { alpha: 0.5, beta: 0.02 });

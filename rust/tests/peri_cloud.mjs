// Replay of peri-cloud.csv (src/tests/rust/peri-cloud.sh): the node masses of ChPeridynamics::Fill and of the
// layered FillBox, two materials in one ChPeridynamics, and ChPeridynamics::ForceToRest.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createPeridynamicsComposite, fillPeridynamics, fillPeridynamicsLayers } from "../web/chrono.mjs";

const wasm = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(process.argv[3] ?? new URL("peri-cloud.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
const TOLERANCE = 1e-12;  // absolute, in m and m/s, as in peri_cloud.rs
const dt = 1 / 128;
const gravity = [0, -9.81, 0];
assert.equal(rows.length, 72);

// Node j goes to index rank[j], the rank of its address in the C++ run.
function ranked(options, rank) {
    const nodes = [];
    options.nodes.forEach((n, j) => { nodes[rank[j]] = n; });
    return { ...options, nodes, parts: options.parts.map(p => ({ ...p, nodes: p.nodes.map(i => rank[i]) })) };
}

async function scene(id) {
    if (id === 0) {
        const frame = { spacing: 0.5, position: [1, 2, 3], rotation: [Math.cos(Math.PI / 12), 0, 0,
            Math.sin(Math.PI / 12)], horizonFactor: 1.6, collisionFactor: 0.3 };
        const a = await fillPeridynamics(wasm, { ...frame, type: "points", volume: 0.45, mass: 3, points: [[0, 0, 0],
            [0.5, 0, 0], [0, 0.5, 0], [0.5, 0.5, 0.1], [0.25, 0.2, 0.5], [0.7, 0.3, 0.4]] });
        const b = await fillPeridynamics(wasm, { ...frame, type: "points", volume: 0.2, mass: 1,
            points: [[1.5, 0, 0], [2, 0.1, 0], [1.8, 0.5, 0.2]] });
        const nodes = [...a.nodes, ...b.nodes].map((n, i) => ({ position: n.position, volume: n.volume,
            mass: n.mass, velocity: [0.3 * Math.sin(1.7 * i), -0.2 * Math.cos(1.3 * i), 0.05 * i - 0.25] }));
        return { nodes, horizon: a.horizon, gravity, parts: [
            { young: 1e3, damping: 0.01, maxStretch: 1e30, nodes: [0, 1, 2, 3, 4, 5] },
            { springs: { stiffness: 400, damping: 2 }, nodes: [6, 7, 8] }] };
    }
    const fill = await fillPeridynamicsLayers(wasm, { lengths: [3, 1, 1], thicknesses: [1.25, 2], spacing: 0.5,
        horizonFactor: 2.1, collisionFactor: 0.375, compiledQuirks: true, density: 640 });
    const parts = [{ young: 2e4, damping: 0.002, maxStretch: 1e30, nodes: [] },
        { linearElastic: { young: 5e4, poisson: 0.25 }, nodes: [] }];
    fill.nodes.forEach((n, i) => {
        parts[n.layer].nodes.push(i);
        if (n.shared !== null) parts[n.shared].nodes.push(i);
    });
    const nodes = fill.nodes.map(n => ({ position: n.position, velocity: [0.4 * n.position[0], 0, 0],
        volume: n.volume, mass: n.mass }));
    return { nodes, horizon: fill.horizon, parts, gravity };
}

let worst = 0;
for (const [id, rest, steps] of [[0, 16, 30], [1, 21, 40]]) {
    const n = rows[0][2];
    const extra = rows[0].slice(3 + 6 * n);
    const rank = Array.from({ length: n }, (_, j) => extra[3 * j + 2]);
    const options = await scene(id);
    options.nodes.forEach((node, j) => assert.deepEqual([node.mass, node.volume], extra.slice(3 * j, 3 * j + 2)));
    const sim = await createPeridynamicsComposite(wasm, ranked(options, rank));
    for (let step = 0; step <= steps; ++step) {
        const row = rows.shift();
        assert.deepEqual(row.slice(0, 3), [id, step, n]);
        if (step === rest) sim.forceToRest();
        if (step) sim.step(dt);
        const { nodes } = sim.state();
        rank.forEach((r, j) => {
            [...nodes[r].position, ...nodes[r].velocity].forEach((x, k) => {
                worst = Math.max(worst, Math.abs(x - row[3 + 6 * j + k]));
                assert.ok(Math.abs(x - row[3 + 6 * j + k]) <= TOLERANCE, `scene ${id} step ${step} node ${j}`);
            });
        });
    }
}
assert.equal(rows.length, 0);

// Rejections: a mass that is not finite and positive, and a density for the layers that is not.
for (const mass of [0, -1, NaN, Infinity]) {
    await assert.rejects(fillPeridynamics(wasm, { type: "points", points: [[0, 0, 0]], volume: 1, spacing: 1, mass }));
}
for (const density of [0, NaN]) {
    await assert.rejects(fillPeridynamicsLayers(wasm, { lengths: [1, 1, 1], thicknesses: [1], spacing: 0.5, density }));
}
// The raw export refuses without a network.
const raw = (await WebAssembly.instantiate(wasm, {})).exports;
assert.equal(raw.peri_force_to_rest(), -1);
console.log(`peri_cloud: ok, largest error ${worst.toExponential(2)}`);

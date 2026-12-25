// Replay of peri-horizons-radius.csv (src/tests/rust/peri-horizons-radius.sh): nodes of two horizons with collision
// radii above half their horizon, whose broadphase boxes have the half size max(radius, horizon / 2).
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createPeridynamicsComposite } from "../web/chrono.mjs";

const wasm = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(process.argv[3] ?? new URL("peri-horizons-radius.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
const TOLERANCE = 1e-12;  // absolute, in m and m/s, as in peri_horizons_radius.rs
assert.equal(rows.length, 42);

const small = [[0, 0, 0], [0, 0.5, 0], [0, 1, 0]].map(p => [p, 0.6, 0.4]);
const large = [[0.95, 0, 0], [0.7, 0.7, 0], [0.55, 1, 0.3], [-0.5, -0.89, 0], [-0.62, 0.5, 0.62], [0, -1.15, 0]]
    .map(p => [p, 1.2, 0.7]);
const linearElastic = { young: 2e3, poisson: 0.25 };

let worst = 0;
let widened = false;
for (const run of [0, 1]) {
    const first = rows[21 * run];
    const n = first[2];
    const tail = first.slice(3 + 6 * n);
    const rank = Array.from({ length: n }, (_, j) => tail[3 * j + 1]);
    const points = run === 0 ? [...small, ...large] : [...large, ...small];
    const make = radii => {
        const nodes = [];
        points.forEach(([position, horizon, radius], j) => {
            assert.equal(horizon, tail[3 * j]);
            assert.ok(Math.abs(radius - tail[3 * j + 2]) < 1e-15);
            nodes[rank[j]] = { position, horizon, volume: 0.1, mass: 1,
                velocity: [0.2 * Math.sin(1.3 * j), 0.1 * Math.cos(0.7 * j), -0.05 * j],
                ...(radii ? { collisionRadius: tail[3 * j + 2] } : {}) };
        });
        return createPeridynamicsComposite(wasm, { nodes, compiledHorizons: true, gravity: [0, -9.81, 0],
            parts: [{ linearElastic, nodes: [...nodes.keys()] }] });
    };
    const creation = [];
    rank.forEach((r, j) => { creation[r] = j; });
    const bondsOf = sim => sim.state().bonds.map(b => [creation[b.a], creation[b.b]].sort((x, y) => x - y))
        .sort((x, y) => x[0] - y[0] || x[1] - y[1]);
    const count = tail[3 * n];
    const expected = Array.from({ length: count }, (_, k) => tail.slice(3 * n + 1 + 2 * k, 3 * n + 3 + 2 * k));
    const sim = await make(true);
    assert.deepEqual(bondsOf(sim), expected, `run ${run}`);
    // Without the radii the boxes of half size horizon / 2 miss a pair of run 1.
    widened ||= bondsOf(await make(false)).length < expected.length;
    for (let step = 0; step <= 20; ++step) {
        const row = rows[21 * run + step];
        if (step) sim.step(1 / 128);
        const { nodes } = sim.state();
        rank.forEach((r, j) => {
            [...nodes[r].position, ...nodes[r].velocity].forEach((x, k) => {
                const e = Math.abs(x - row[3 + 6 * j + k]);
                worst = Math.max(worst, e);
                assert.ok(e <= TOLERANCE, `run ${run} step ${step} node ${j}`);
            });
        });
    }
}
assert.ok(widened);

// Rejections: radii without node horizons, on only some nodes, or not positive; the raw export keeps the previous
// network after a rejection.
const nodes = [0, 1].map(x => ({ position: [x, 0, 0], volume: 0.1, mass: 1, horizon: 1.5, collisionRadius: 0.2 }));
const parts = [{ linearElastic, nodes: [0, 1] }];
assert.equal((await createPeridynamicsComposite(wasm, { nodes, parts })).state().bonds.length, 1);
const without = nodes.map(({ horizon, ...rest }) => rest);
await assert.rejects(createPeridynamicsComposite(wasm, { nodes: without, parts, horizon: 1.5 }));
await assert.rejects(createPeridynamicsComposite(wasm, { nodes: [nodes[0], { ...nodes[1], collisionRadius: undefined }],
    parts }));
for (const r of [0, -1, NaN, Infinity]) {
    await assert.rejects(createPeridynamicsComposite(wasm, { nodes: [nodes[0], { ...nodes[1], collisionRadius: r }],
        parts }));
}
const raw = (await WebAssembly.instantiate(wasm, {})).exports;
const write = data => {
    const offset = raw.mesh_values(data.length) >>> 0;
    new Float64Array(raw.memory.buffer, offset, data.length).set(data);
};
// Two nodes, masses, horizons, radii, then one linear elastic part of both nodes.
const buffer = r => [0, 0, 0, 0, 0, 0, 0.1, 0, 1, 0, 0, 0, 0, 0, 0.1, 0, 1, 1, 1.5, 1.5, 0.2, r,
    1, 2e3, 0.25, 0, 0, 0, 2, 0, 1];
write(buffer(0.2));
assert.equal(raw.peri_new_composite_radii(2, 0, 0, 0), 1);
write(buffer(0));
assert.equal(raw.peri_new_composite_radii(2, 0, 0, 0), -1);
write(buffer(0.2).slice(0, 21));
assert.equal(raw.peri_new_composite_radii(2, 0, 0, 0), -1);
raw.mesh_values(0);
assert.equal(raw.peri_step(0.01), 0);
assert.equal(raw.peri_bond_parts(), 1);
console.log(`peri-horizons-radius: 42 rows, largest error ${worst.toExponential(2)}`);

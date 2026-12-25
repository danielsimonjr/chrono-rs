// Replay of peri-horizons.csv (src/tests/rust/peri-horizons.sh): nodes of two horizons in one
// ChMatterPeriLinearElastic, whose bonds follow the horizon of the lower-address node and the broadphase boxes.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createPeridynamicsComposite } from "../web/chrono.mjs";

const wasm = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(process.argv[3] ?? new URL("peri-horizons.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
const TOLERANCE = 1e-12;  // absolute, in m and m/s, as in peri_horizons.rs
assert.equal(rows.length, 42);

const small = [[0, 0, 0], [0, 0.5, 0], [0, 1, 0]];
const large = [[0.95, 0, 0], [0.7, 0.7, 0], [0.55, 1, 0.3], [-0.5, -0.89, 0], [-0.62, 0.5, 0.62]];
const linearElastic = { young: 2e3, poisson: 0.25 };

let worst = 0;
for (const run of [0, 1]) {
    const first = rows[21 * run];
    const n = first[2];
    const tail = first.slice(3 + 6 * n);
    const rank = Array.from({ length: n }, (_, j) => tail[2 * j + 1]);
    const points = run === 0
        ? [...small.map(p => [p, 0.6]), ...large.map(p => [p, 1.2])]
        : [...large.map(p => [p, 1.2]), ...small.map(p => [p, 0.6])];
    const nodes = [];
    points.forEach(([position, horizon], j) => {
        assert.equal(horizon, tail[2 * j]);
        nodes[rank[j]] = { position, horizon, volume: 0.1, mass: 1,
            velocity: [0.2 * Math.sin(1.3 * j), 0.1 * Math.cos(0.7 * j), -0.05 * j] };
    });
    const sim = await createPeridynamicsComposite(wasm, { nodes, compiledHorizons: true, gravity: [0, -9.81, 0],
        parts: [{ linearElastic, nodes: [...nodes.keys()] }] });
    const creation = [];
    rank.forEach((r, j) => { creation[r] = j; });
    const bonds = sim.state().bonds.map(b => [creation[b.a], creation[b.b]].sort((x, y) => x - y))
        .sort((x, y) => x[0] - y[0] || x[1] - y[1]);
    const count = tail[2 * n];
    const expected = Array.from({ length: count }, (_, k) => tail.slice(2 * n + 1 + 2 * k, 2 * n + 3 + 2 * k));
    assert.deepEqual(bonds, expected, `run ${run}`);
    for (let step = 0; step <= 20; ++step) {
        const row = rows[21 * run + step];
        assert.deepEqual(row.slice(0, 3), [run, step, n]);
        if (step) sim.step(1 / 128);
        const state = sim.state().nodes;
        rank.forEach((r, j) => {
            [...state[r].position, ...state[r].velocity].forEach((x, k) => {
                worst = Math.max(worst, Math.abs(x - row[3 + 6 * j + k]));
                assert.ok(Math.abs(x - row[3 + 6 * j + k]) <= TOLERANCE, `run ${run} step ${step} node ${j}`);
            });
        });
    }
}

// Rejections: a node without a horizon among nodes with one, a part horizon or a cloud horizon beside node
// horizons, an invalid horizon, and a node horizon in a system of one law.
const base = { nodes: [0, 1].map(i => ({ position: [0.5 * i, 0, 0], volume: 0.1, mass: 1, horizon: 0.6 })),
    parts: [{ linearElastic, nodes: [0, 1] }] };
const bad = [
    { ...base, nodes: [base.nodes[0], { ...base.nodes[1], horizon: undefined }] },
    { ...base, parts: [{ linearElastic, nodes: [0, 1], horizon: 0.6 }] },
    { ...base, horizon: 0.6 },
    { ...base, nodes: [base.nodes[0], { ...base.nodes[1], horizon: 0 }] },
    { ...base, parts: [{ liquid: {}, nodes: [0, 1] }] },
];
for (const options of bad) await assert.rejects(createPeridynamicsComposite(wasm, options));
assert.equal((await createPeridynamicsComposite(wasm, base)).state().bonds.length, 1);
const { createPeridynamics } = await import("../web/chrono.mjs");
await assert.rejects(createPeridynamics(wasm, { nodes: base.nodes.map(({ mass, ...n }) => n), young: 1, density: 1,
    horizon: 0.6 }));
// The raw export: [x, y, z, vx, vy, vz, volume, fixed] per node, the masses, the node horizons, then the parts of
// [kind, four parameters, part horizon, count, node indices]. A valid liquid part, a part horizon and a short
// buffer are rejected with the previous network kept.
const raw = (await WebAssembly.instantiate(wasm, {})).exports;
function rawComposite(kind, partHorizon, cut = 0) {
    const data = [0, 0, 0, 0, 0, 0, 0.1, 0, 0.5, 0, 0, 0, 0, 0, 0.1, 0, 1, 1, 0.6, 1.2];
    const params = kind === 3 ? [1000, 0, 1, 0] : [2e3, 0.25, 0, 0];
    data.push(kind, ...params, partHorizon, 2, 0, 1);
    const values = data.slice(0, data.length - cut);
    const offset = raw.mesh_values(values.length) >>> 0;
    new Float64Array(raw.memory.buffer, offset, values.length).set(values);
    return raw.peri_new_composite_horizons(2, 0, 0, 0);
}
assert.equal(rawComposite(1, 0), 1);
assert.equal(raw.peri_bond_parts(), 1);
assert.equal(rawComposite(3, 0), -1);
assert.equal(rawComposite(1, 0.6), -1);
assert.equal(rawComposite(1, 0, 1), -1);
assert.equal(raw.peri_bond_parts(), 1);
console.log(`peri_horizons: ok, largest error ${worst.toExponential(2)}`);

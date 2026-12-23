// Replay of peri-kinds.csv (src/tests/rust/peri-kinds.sh): ChMatterPeriBB, ChMatterPeriLinearElastic,
// ChMatterPeriSprings, ChMatterPeriSpringsBreakable and ChMatterPeriLiquid matters together in one network.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createPeridynamicsComposite, fillPeridynamics, fillPeridynamicsLayers } from "../web/chrono.mjs";

const wasm = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(process.argv[3] ?? new URL("peri-kinds.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
const TOLERANCE = 1e-11;  // absolute, in m and m/s, as in peri_kinds.rs
const dt = 1 / 128;
const gravity = [0, -9.81, 0];
assert.equal(rows.length, 198);

const brittle = (young, damping, maxStretch) => ({ young, damping, maxStretch });
const linear = (young, poisson) => ({ linearElastic: { young, poisson } });
const springs = (stiffness, damping, maxStretch) =>
    ({ springs: { stiffness, damping, maxStretch, compiledQuirks: maxStretch !== undefined } });
const liquid = { liquid: { density: 1000, viscosity: 0.01, pressureStiffness: 0.5, compiledQuirks: true } };

// The layered 3 x 1 x 1 m box with the compiled layer ends, stretched at 0.4 x along x.
async function layered(matters, thicknesses, g) {
    const fill = await fillPeridynamicsLayers(wasm, { lengths: [3, 1, 1], thicknesses, spacing: 0.5,
        horizonFactor: 2.1, collisionFactor: 0.375, compiledQuirks: true });
    const parts = matters.map(m => ({ ...m, nodes: [] }));
    fill.nodes.forEach((n, i) => {
        parts[n.layer].nodes.push(i);
        if (n.shared !== null) parts[n.shared].nodes.push(i);
    });
    const nodes = fill.nodes.map(n => ({ position: n.position, velocity: [0.4 * n.position[0], 0, 0],
        volume: n.volume, mass: 100 }));
    return { nodes, horizon: fill.horizon, parts, gravity: g };
}

async function scene(id) {
    if (id === 0) return layered([linear(2e4, 0.25), brittle(5e4, 0.002, 0.05)], [1.25, 2], gravity);
    if (id === 1) return layered([springs(2000, 30), springs(3000, 20, 0.5)], [1.25, 2], [0, 0, 0]);
    if (id === 4) {
        return layered([brittle(5e4, 0.002, 0.05), linear(2e4, 0.25), springs(2000, 30)], [1, 1, 1], gravity);
    }
    if (id === 2) {
        const nodes = [0, 1, 2].map(i => ({ position: [0.5 * i, 0, 0], velocity: [[-0.2, 0, 0.5][i], 0, 0],
            volume: 0.25, mass: 1 }));
        return { nodes, horizon: 0.6, parts: [{ ...springs(200, 3), nodes: [0, 1] },
            { ...springs(300, 2, 0.01), nodes: [1, 2] }] };
    }
    // Scene 3: a liquid box and, 3 m away, a bond-based box.
    const water = await fillPeridynamics(wasm, { type: "box", lengths: [1, 0.75, 0.75], spacing: 0.25,
        horizonFactor: 2.5 });
    const block = await fillPeridynamics(wasm, { type: "box", lengths: [1, 0.5, 0.5], spacing: 0.25,
        position: [3, 0, 0] });
    const nodes = [[water, 1000], [block, 700]].flatMap(([cloud, density]) => cloud.nodes.map(n =>
        ({ position: n.position, velocity: [0.2, -0.3, 0], volume: n.volume, mass: density * n.volume })));
    const split = water.nodes.length;
    return { nodes, horizon: block.horizon, gravity, parts: [
        { ...liquid, horizon: water.horizon, nodes: [...Array(split).keys()] },
        { ...brittle(3e3, 0.001, 1e30), horizon: block.horizon, nodes: nodes.slice(split).map((_, i) => split + i) }] };
}

// Node j goes to index rank[j], the rank of its address in the C++ run, so that each bond runs from the same node.
function ranked(options, rank) {
    const nodes = [];
    options.nodes.forEach((n, j) => { nodes[rank[j]] = n; });
    const parts = options.parts.map(p => ({ ...p, nodes: p.nodes.map(i => rank[i]) }));
    return { ...options, nodes, parts };
}

let worst = 0;
for (const id of [0, 1, 2, 3, 4]) {
    const head = rows[0];
    const count = head[2];
    const n = head[3 + count];
    const rank = head.slice(head.length - n);
    const options = await scene(id);
    const sim = await createPeridynamicsComposite(wasm, ranked(options, rank));
    let step = 0;
    while (rows.length && rows[0][0] === id) {
        const row = rows.shift();
        if (step) sim.step(dt);
        const { nodes, bonds } = sim.state();
        const alive = options.parts.map((p, k) =>
            p.liquid ? 0 : bonds.filter(b => b.part === k && !b.broken).length);
        assert.deepEqual(row.slice(0, 4 + count), [id, step, count, ...alive, nodes.length], `scene ${id} step ${step}`);
        assert.equal(row.length, 4 + count + 6 * n + (step ? 0 : n));
        rank.forEach((r, j) => {
            const at = 4 + count + 6 * j;
            [...nodes[r].position, ...nodes[r].velocity].forEach((x, k) => {
                worst = Math.max(worst, Math.abs(x - row[at + k]));
                assert.ok(Math.abs(x - row[at + k]) <= TOLERANCE, `scene ${id} step ${step} node ${j}`);
            });
        });
        ++step;
    }
    assert.equal(step, [51, 51, 4, 41, 51][id]);
}

// Rejections: a liquid that shares a node, an unknown kind beside another, invalid laws, mixed compiled flags.
const base = await scene(2);
const bad = [
    { ...base, parts: [{ ...liquid, nodes: [0, 1] }, { ...springs(1, 0), nodes: [1, 2] }] },
    { ...base, parts: [{ ...linear(1, 0.25), ...springs(1, 0), nodes: [0, 1, 2] }] },
    { ...base, parts: [{ ...linear(1, 0.5), nodes: [0, 1, 2] }] },
    { ...base, parts: [{ ...springs(-1, 0), nodes: [0, 1, 2] }] },
    { ...base, parts: [{ springs: { maxStretch: -0.1 }, nodes: [0, 1, 2] }] },
    { ...base, parts: [{ liquid: { density: 0 }, nodes: [0, 1, 2] }] },
    { ...base, parts: [{ springs: { compiledQuirks: true }, nodes: [0, 1, 2] }] },
    { ...base, parts: [{ ...springs(1, 0, 0.1), nodes: [0, 1] },
        { springs: { maxStretch: 0.1, compiledQuirks: false }, nodes: [1, 2] }] },
];
for (const options of bad) await assert.rejects(createPeridynamicsComposite(wasm, options));

// The raw export: compiled quirks need breakable springs and keep the network otherwise.
const raw = (await WebAssembly.instantiate(wasm, {})).exports;
assert.equal(raw.peri_compiled_quirks(1), -1);
function build(kind, values) {
    const data = new Float64Array([0, 0, 0, 0, 0, 0, 1, 0, 0.5, 0, 0, 0, 0, 0, 1, 0, 1, 1,
        kind, ...values, 0, 2, 0, 1]);
    const offset = raw.mesh_values(data.length) >>> 0;
    new Float64Array(raw.memory.buffer, offset, data.length).set(data);
    return raw.peri_new_composite(2, 0.6, 0, 0, 0);
}
assert.equal(build(2, [1, 0, -1, 0]), 1);
assert.equal(raw.peri_compiled_quirks(1), -1);
assert.equal(build(4, [1, 0, 0, 0]), -1);
assert.equal(build(1, [1, 0.5, 0, 0]), -1);
assert.equal(raw.peri_bond_parts(), 1);
assert.equal(build(2, [1, 0, 0.1, 0]), 1);
assert.equal(raw.peri_compiled_quirks(2), -1);
assert.equal(raw.peri_compiled_quirks(1), 0);
assert.equal(build(3, [1000, 0, 1, 1]), 0);
console.log(`peri_kinds: ok, largest error ${worst.toExponential(2)}`);

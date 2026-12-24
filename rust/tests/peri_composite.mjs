// Replay of peri-composite.csv (src/tests/rust/peri-composite.sh): two ChMatterPeriBB matters in one network.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createPeridynamicsComposite, fillPeridynamicsLayers } from "../web/chrono.mjs";

const wasm = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(process.argv[3] ?? new URL("peri-composite.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
const TOLERANCE = 1e-12;  // absolute, in m, m/s and N s, as in peri_composite.rs
const dt = 1 / 128;
assert.equal(rows.length, 204);

async function scene(id) {
    if (id === 3) {
        // Two rows of four interior nodes whose matters bond within horizons of 0.375 and 0.775 m.
        const nodes = [0, 1].flatMap(k => [0, 1, 2, 3].map(j => ({
            position: [0.25 * j, k, 0], velocity: [0.1 * j, 0, 0], volume: 1 / 256, mass: (1 + k) / 4,
        })));
        return { nodes, horizon: 0.375, parts: [
            { young: 128, damping: 0, maxStretch: 0.5, horizon: 1.5 * 0.25, nodes: [0, 1, 2, 3] },
            { young: 512, damping: 0.01, maxStretch: 0.5, horizon: 3.1 * 0.25, nodes: [4, 5, 6, 7] }] };
    }
    if (id !== 1) {
        // Scene 2: the second fragment as fast as the first, with the compiled contact across its intact bond.
        const second = id === 0 ? [-1.6, -1.4] : [-2, -1];
        const nodes = [0, 1].flatMap(k => [0, 1].map(j => ({
            position: [(2 * k - 1) * 5 / 64, 0.25 + j * 5 / 32, 0], velocity: [0.5 - k, [[-2, -1], second][k][j], 0],
            volume: 1 / 512, mass: k + 1, boundary: true,
        })));
        return { nodes, horizon: 3 / 16, parts: [
            { young: 128, damping: 0, maxStretch: 0.02, nodes: [0, 1] },
            { young: 512, damping: 0.01, maxStretch: 0.5, nodes: [2, 3] }],
        contact: { radius: 1 / 16, friction: 0, restitution: 0.75, bounceThreshold: dt,
            recovery: 0, fragmentEnvelopes: [1 / 32, 1 / 128, 1 / 256], compiledQuirks: id === 2 } };
    }
    const fill = await fillPeridynamicsLayers(wasm, { lengths: [3, 1, 1], thicknesses: [1.25, 2], spacing: 0.5,
        horizonFactor: 2.1, collisionFactor: 0.375, compiledQuirks: true });
    const parts = [{ young: 2e4, damping: 0, maxStretch: 0.01, nodes: [] },
        { young: 5e4, damping: 0.002, maxStretch: 0.05, nodes: [] }];
    fill.nodes.forEach((n, i) => {
        parts[n.layer].nodes.push(i);
        if (n.shared !== null) parts[n.shared].nodes.push(i);
    });
    const nodes = fill.nodes.map(n => ({ position: n.position, velocity: [0.4 * n.position[0], 0, 0],
        volume: n.volume, mass: 100 }));
    return { nodes, horizon: fill.horizon, parts, gravity: [0, -9.81, 0] };
}

let worst = 0;
const close = (v, e) => v.forEach((x, k) => {
    worst = Math.max(worst, Math.abs(x - e[k]));
    assert.ok(Math.abs(x - e[k]) <= TOLERANCE, `${v} vs ${e}`);
});
for (const id of [0, 1, 2, 3]) {
    const sim = await createPeridynamicsComposite(wasm, await scene(id));
    const events = [];
    for (let step = 0; step <= 50; ++step) {
        const [s, i, alive0, alive1, n, ...reference] = rows.shift();
        assert.deepEqual([s, i], [id, step]);
        if (step) sim.step(dt);
        const { nodes, bonds } = sim.state();
        const alive = k => bonds.filter(b => b.part === k && !b.broken).length;
        assert.deepEqual([alive(0), alive(1), nodes.length], [alive0, alive1, n], `scene ${id} step ${step}`);
        nodes.forEach((node, j) => {
            close(node.position, reference.slice(6 * j, 6 * j + 3));
            close(node.velocity, reference.slice(6 * j + 3, 6 * j + 6));
        });
        const hits = sim.impacts().sort((a, b) => a.a - b.a || a.b - b.b);
        const at = 6 * n;
        assert.equal(hits.length, reference[at]);
        if (hits.length) events.push(step);
        hits.forEach((h, k) => {
            const e = reference.slice(at + 1 + 9 * k, at + 10 + 9 * k);
            assert.deepEqual([h.a, h.b], e.slice(0, 2));
            close([-h.penetration, ...h.normal, ...h.impulse], e.slice(2));
        });
    }
    assert.deepEqual(events, [[5], [], [5, 32], []][id]);
}

// Rejections: a part index out of range, a duplicate index, 65 parts, a missing mass, a density.
const base = await scene(0);
const bad = [
    { ...base, parts: [{ ...base.parts[0], nodes: [0, 4] }] },
    { ...base, parts: [{ ...base.parts[0], nodes: [0, 0] }] },
    { ...base, parts: Array(65).fill(base.parts[0]) },
    { ...base, nodes: base.nodes.map(({ mass, ...n }) => n) },
    { ...base, parts: [{ ...base.parts[0], young: 0 }] },
    { ...base, parts: [{ ...base.parts[0], horizon: 0 }] },
    { ...base, parts: [{ ...base.parts[0], horizon: NaN }] },
];
for (const options of bad) await assert.rejects(createPeridynamicsComposite(wasm, options));
assert.ok(await createPeridynamicsComposite(wasm, { ...base, parts: Array(64).fill(base.parts[0]) }));

// Limits through the raw export, each checked before any allocation: 100,000 nodes, 1,000,000 node indices in all
// parts together and 1,000,000 bonds are accepted, one more of any is rejected with the previous network kept, and
// the largest networks stay below 96 MiB. Part k lists the nodes 0 to sizes[k] - 1 of a chain with the given
// spacing and a horizon of 1 m.
const raw = (await WebAssembly.instantiate(wasm, {})).exports;
function build(n, sizes, spacing) {
    const data = new Float64Array(9 * n + sizes.reduce((s, m) => s + 7 + m, 0));
    for (let i = 0; i < n; i++) data.set([i * spacing, 0, 0, 0, 0, 0, 1, 0], 8 * i);
    data.fill(1, 8 * n, 9 * n);
    let at = 9 * n;
    for (const m of sizes) {
        // A ChMatterPeriBB part: kind 0, Young's modulus 1 Pa, no damping, stretch limit 1, the cloud horizon.
        data.set([0, 1, 0, 1, 0, 0, m], at);
        for (let i = 0; i < m; i++) data[at + 7 + i] = i;
        at += 7 + m;
    }
    const offset = raw.mesh_values(data.length) >>> 0;  // may grow the memory, so read the buffer after it
    new Float64Array(raw.memory.buffer, offset, data.length).set(data);
    return raw.peri_new_composite(n, 1, 0, 0, 0);
}
const below = () => assert.ok(raw.memory.buffer.byteLength < 96 * 2 ** 20, `${raw.memory.buffer.byteLength}`);
assert.equal(build(100000, Array(10).fill(100000), 2), 0);
below();
assert.equal(build(100001, [1], 2), -1);
assert.equal(build(100000, [...Array(10).fill(100000), 1], 2), -1);
// A chain at 0.25 m bonds each node to its next four: 4 m - 10 pairs for m nodes, 1 for two.
const million = [...Array(10).fill(25000), 27, 2, 2];
assert.equal(build(25000, million, 0.25), 1000000);
below();
assert.equal(raw.peri_bond_parts(), 1000000);
assert.equal(build(25000, [...million, 2], 0.25), -1);
assert.equal(raw.peri_bond_parts(), 1000000);
console.log(`peri_composite: ok, largest error ${worst.toExponential(2)}`);

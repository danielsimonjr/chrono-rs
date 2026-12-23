// Replay of peri-implicit.csv (src/tests/rust/peri-implicit.sh): ChMatterPeriBBimplicit alone and with bond-based,
// linear elastic and breakable spring matters, with Euler implicit linearized and PSOR.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createPeridynamics, createPeridynamicsComposite, fillPeridynamics, fillPeridynamicsLayers }
    from "../web/chrono.mjs";

const wasm = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(process.argv[3] ?? new URL("peri-implicit.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
const TOLERANCE = 1e-12;  // absolute, in m and m/s, as in peri_implicit.rs
const dt = 0.002;
const gravity = [0, -9.81, 0];
const solver = { tolerance: 1e-14, maxIterations: 100000 };
assert.equal(rows.length, 87);

// Node j goes to index rank[j], the rank of its address in the C++ run.
const place = (list, rank) => {
    const out = [];
    list.forEach((x, j) => { out[rank[j]] = x; });
    return out;
};

async function scene(id, rank) {
    if (id === 0) {
        // The undamped FillBox of peri-bb-implicit.sh, as an implicit system of one law.
        const fill = await fillPeridynamics(wasm, { type: "box", lengths: [1.5, 1, 1], spacing: 0.5,
            collisionFactor: 0.2 });
        const nodes = fill.nodes.map((n, j) => ({ position: n.position, volume: n.volume, fixed: j === 0,
            velocity: j ? [0.3 * Math.sin(1.7 * j), -0.2 * Math.cos(1.3 * j), 0.05 * j - 0.25] : [0, 0, 0] }));
        return createPeridynamics(wasm, { nodes: place(nodes, rank), young: 3e3, density: 1000, damping: 0,
            maxStretch: 0.002, horizon: fill.horizon, gravity,
            implicit: { breakStretch: 1e30, tolerance: 1e-14, maxIterations: 100000 } });
    }
    const [matters, thicknesses, stretch] = id === 1
        ? [[{ implicit: { young: 5e4, damping: 0.002, maxStretch: 0.004, breakStretch: 1e30 } },
            { young: 2e4, damping: 0.002, maxStretch: 1e30 }], [1.25, 2], 0.4]
        : [[{ linearElastic: { young: 2e4, poisson: 0.25 } },
            { implicit: { young: 3e4, damping: 0.01, maxStretch: 0.003, breakStretch: 0.006 } },
            { springs: { stiffness: 2000, damping: 30, maxStretch: 0.5, compiledQuirks: true } }], [1, 1, 1], 1.2];
    const fill = await fillPeridynamicsLayers(wasm, { lengths: [3, 1, 1], thicknesses, spacing: 0.5,
        horizonFactor: 2.1, collisionFactor: 0.375, compiledQuirks: true });
    const parts = matters.map(m => ({ ...m, nodes: [] }));
    fill.nodes.forEach((n, j) => {
        parts[n.layer].nodes.push(rank[j]);
        if (n.shared !== null) parts[n.shared].nodes.push(rank[j]);
    });
    const nodes = fill.nodes.map(n => ({ position: n.position, velocity: [stretch * n.position[0], 0, 0],
        volume: n.volume, mass: 100 }));
    return createPeridynamicsComposite(wasm, { nodes: place(nodes, rank), horizon: fill.horizon, parts, gravity,
        implicit: solver });
}

let worst = 0;
for (const id of [0, 1, 2]) {
    const head = rows[0];
    const count = head[2];
    const n = head[3 + 2 * count];
    const rank = head.slice(head.length - n);
    const sim = await scene(id, rank);
    let step = 0;
    while (rows.length && rows[0][0] === id) {
        const row = rows.shift();
        if (step) sim.step(dt);
        const { nodes, bonds } = sim.state();
        const counts = Array.from({ length: count }, (_, k) => [false, true].map(fractured => bonds.filter(b =>
            (b.part ?? 0) === k && !b.broken && Boolean(b.fractured) === fractured).length)).flat();
        assert.deepEqual(row.slice(0, 4 + 2 * count), [id, step, count, ...counts, n], `scene ${id} step ${step}`);
        assert.equal(row.length, 4 + 2 * count + 6 * n + (step ? 0 : n));
        rank.forEach((r, j) => {
            const at = 4 + 2 * count + 6 * j;
            [...nodes[r].position, ...nodes[r].velocity].forEach((x, k) => {
                worst = Math.max(worst, Math.abs(x - row[at + k]));
                assert.ok(Math.abs(x - row[at + k]) <= TOLERANCE, `scene ${id} step ${step} node ${j}`);
            });
        });
        ++step;
    }
    assert.equal(step, [41, 41, 5][id]);
}

// Rejections: a break stretch below the fracture stretch, a negative damping, solver settings without an implicit
// part or out of range, and an unknown solver key.
const nodes = [0, 1, 2].map(i => ({ position: [0.5 * i, 0, 0], volume: 0.125, mass: 1 }));
const part = implicit => ({ implicit, nodes: [0, 1, 2] });
const bad = [
    { parts: [part({ young: 1, maxStretch: 0.1, breakStretch: 0.05 })] },
    { parts: [part({ young: 1, damping: -1 })] },
    { parts: [{ young: 1, nodes: [0, 1, 2] }], implicit: solver },
    { parts: [part({ young: 1 })], implicit: { tolerance: 0 } },
    { parts: [part({ young: 1 })], implicit: { maxIterations: 100001 } },
    { parts: [part({ young: 1 })], implicit: { breakStretch: 1 } },
];
for (const options of bad) await assert.rejects(createPeridynamicsComposite(wasm, { nodes, horizon: 0.6, ...options }));
const sim = await createPeridynamicsComposite(wasm, { nodes, horizon: 0.6, parts: [part({ young: 1 })],
    implicit: { tolerance: 1e-12, maxIterations: 100000 } });
assert.equal(sim.state().bonds.length, 2);

// The raw export keeps the settings after a rejection and refuses an explicit network.
const raw = (await WebAssembly.instantiate(wasm, {})).exports;
assert.equal(raw.peri_solver(1e-12, 10), -1);
function build(kind, values) {
    const data = new Float64Array([0, 0, 0, 0, 0, 0, 1, 0, 0.5, 0, 0, 0, 0, 0, 1, 0, 1, 1,
        kind, ...values, 0, 2, 0, 1]);
    const offset = raw.mesh_values(data.length) >>> 0;
    new Float64Array(raw.memory.buffer, offset, data.length).set(data);
    return raw.peri_new_composite(2, 0.6, 0, 0, 0);
}
assert.equal(build(0, [1, 0, 1, 0]), 1);
assert.equal(raw.peri_solver(1e-12, 10), -1);
assert.equal(build(4, [1, 0, 0.1, 0.05]), -1);
assert.equal(build(4, [1, 0, 0.1, 0.1]), 1);
assert.equal(raw.peri_solver(0, 10), -1);
assert.equal(raw.peri_solver(1e-12, 0), -1);
assert.equal(raw.peri_solver(1e-12, 100001), -1);
assert.equal(raw.peri_solver(1e-12, 100000), 0);

// Limits: the implicit bonds of all implicit parts together are at most 100,000, checked at construction. Part k
// lists the nodes 0 to sizes[k] - 1 of a chain at 0.25 m with a horizon of 1 m, which bonds each node to its next
// four (4 m - 10 bonds for m nodes, 1 for two). The largest network steps once below 96 MiB; one bond more is
// rejected with the previous network kept.
// `columns` 1 adds a horizon of 1 m per node (peri_new_composite_horizons), 2 also a collision radius of 0.3 m
// (peri_new_composite_radii).
function chain(n, sizes, columns = 0) {
    const data = new Float64Array((9 + columns) * n + sizes.reduce((s, m) => s + 7 + m, 0));
    for (let i = 0; i < n; i++) data.set([0.25 * i, 0, 0, 0, 0, 0, 1, 0], 8 * i);
    data.fill(1, 8 * n, 10 * n);
    data.fill(0.3, 10 * n, (9 + columns) * n);
    let at = (9 + columns) * n;
    for (const m of sizes) {
        data.set([4, 1, 0, 1, 1, 0, m], at);
        for (let i = 0; i < m; i++) data[at + 7 + i] = i;
        at += 7 + m;
    }
    const offset = raw.mesh_values(data.length) >>> 0;
    new Float64Array(raw.memory.buffer, offset, data.length).set(data);
    if (columns === 1) return raw.peri_new_composite_horizons(n, 0, 0, 0);
    if (columns === 2) return raw.peri_new_composite_radii(n, 0, 0, 0);
    return raw.peri_new_composite(n, 1, 0, 0, 0);
}
const largest = [25000, ...Array(10).fill(2)];
assert.equal(chain(25000, largest), 100000);
raw.mesh_values(0);
assert.equal(raw.peri_step(1e-3), 0);
assert.ok(raw.memory.buffer.byteLength < 96 * 2 ** 20, `${raw.memory.buffer.byteLength}`);
assert.equal(chain(25000, [...largest, 2]), -1);
assert.equal(raw.peri_bond_parts(), 100000);
// The constructors with node horizons and collision radii have the same limit, and a refusal keeps the network of
// the last accepted one. Each construction holds the previous network until it succeeds, so the memory grows with
// the fragmentation of the allocator up to a bound below 96 MiB.
const sizes = [];
for (let round = 0; round < 9; round++) {
    for (const columns of [0, 1, 2]) {
        assert.equal(chain(25000, largest, columns), 100000);
        raw.mesh_values(0);
        assert.equal(raw.peri_step(1e-3), 0);
        assert.equal(chain(25000, [...largest, 2], columns), -1);
        assert.equal(raw.peri_bond_parts(), 100000);
        raw.mesh_values(0);
        assert.equal(raw.peri_step(1e-3), 0);
    }
    sizes.push(raw.memory.buffer.byteLength);
}
assert.ok(sizes.every(size => size < 96 * 2 ** 20) && sizes[8] === sizes[7], `${sizes}`);
// A single implicit matter has the same limit: the chain above with `pairs` separate bonded pairs.
function single(pairs) {
    const n = 25000 + 2 * pairs;
    const data = new Float64Array(8 * n);
    for (let i = 0; i < 25000; i++) data.set([0.25 * i, 0, 0, 0, 0, 0, 1, 0], 8 * i);
    for (let k = 0; k < 2 * pairs; k++) data.set([0.25 * (k % 2), 10 * (1 + (k >> 1)), 0, 0, 0, 0, 1, 0], 8 * (25000 + k));
    const offset = raw.mesh_values(data.length) >>> 0;
    new Float64Array(raw.memory.buffer, offset, data.length).set(data);
    return raw.peri_new_implicit(1, 1, 1, 0, 1, 0, 0, 0, 1, 1e-12, 10);
}
assert.equal(single(10), 100000);
raw.mesh_values(0);
assert.equal(raw.peri_step(1e-3), 0);
assert.ok(raw.memory.buffer.byteLength < 96 * 2 ** 20, `${raw.memory.buffer.byteLength}`);
assert.equal(single(11), -1);
assert.equal(raw.peri_bond_parts(), 100000);
// The worst network: 100,000 nodes, 100,000 implicit bonds and 900,000 explicit bonds, with loads, steps below
// 96 MiB in a fresh instance. Its sweep budget of 1e8 rows takes the default 1,000 sweeps; 1,001 are refused.
const fresh = (await WebAssembly.instantiate(wasm, {})).exports;
{
    const n = 100000;
    const worst = [[4, 25002], [0, 100000], [0, 100000], [0, 25000]];
    const data = new Float64Array(9 * n + worst.reduce((s, [, m]) => s + 7 + m, 0));
    for (let i = 0; i < n; i++) data.set([0.25 * i, 0, 0, 0, 0, 0, 1, 0], 8 * i);
    data.fill(1, 8 * n, 9 * n);
    let at = 9 * n;
    for (const [kind, m] of worst) {
        data.set(kind === 4 ? [4, 1, 0, 1, 1, 0, m] : [0, 1, 0, 1, 0, 0, m], at);
        for (let i = 0; i < m; i++) data[at + 7 + i] = i;
        at += 7 + m;
    }
    let offset = fresh.mesh_values(data.length) >>> 0;
    new Float64Array(fresh.memory.buffer, offset, data.length).set(data);
    assert.equal(fresh.peri_new_composite(n, 1, 0, -9.81, 0), 999968);
    assert.equal(fresh.peri_solver(1e-12, 1001), -1);
    assert.equal(fresh.peri_solver(1e-12, 1000), 0);
    offset = fresh.mesh_values(3 * n) >>> 0;
    new Float64Array(fresh.memory.buffer, offset, 3 * n).fill(0.5);
    assert.equal(fresh.peri_step(1e-3), 0);
    assert.ok(fresh.memory.buffer.byteLength < 96 * 2 ** 20, `${fresh.memory.buffer.byteLength}`);
}
console.log(`peri_implicit: ok, largest error ${worst.toExponential(2)}`);

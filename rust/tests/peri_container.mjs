// Replay of peri-container.csv (src/tests/rust/peri-container.sh): counts of ChPeridynamics, ChMatterPeri::RemoveNode
// and the horizon of a pair, through the JavaScript wrapper.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createPeridynamicsComposite } from "../web/chrono.mjs";

const wasm = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(process.argv[3] ?? new URL("peri-container.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
const TOLERANCE = 1e-13;  // absolute, in m and m/s, as in peri_container.rs
assert.equal(rows.length, 2175);
const select = (scene, step, kind) => rows.filter(r => r[0] === scene && r[1] === step && r[2] === kind)
    .map(r => r.slice(3));

const brittle = { young: 2e3, damping: 0.002 };
const implicit = { implicit: { young: 2e3, damping: 0.002 } };
const laws = [brittle, implicit,
    { liquid: { density: 1, viscosity: 0.01, pressureStiffness: 0.5, compiledQuirks: true } },
    { linearElastic: { young: 2e3, poisson: 0.3 } }, brittle, brittle, { springs: { stiffness: 100, damping: 1 } },
    implicit, { ...brittle, maxStretch: 0.002 }];
const contact = { radius: 0.1, friction: 0.6 };
const cloud = boundary => Array.from({ length: 18 }, (_, i) => {
    const position = [i % 3, Math.floor(i / 3) % 3, Math.floor(i / 9)];
    const fixed = i === 0 || i === 5;
    const [x, y, z] = position;
    return { position, velocity: fixed ? [0, 0, 0] : [3 * x * 0.1, -y * 0.1, 2 * z * 0.1], volume: 1, mass: 1, fixed,
        boundary: boundary && [2, 4, 15].includes(i) };
});
const all = [...Array(18).keys()];
const make = (scene, members = all) => createPeridynamicsComposite(wasm, { nodes: cloud(scene !== 2), horizon: 1.5,
    gravity: [0, 0, -9.81], parts: [{ ...laws[scene], nodes: members }], ...(scene === 2 ? {} : { contact }),
    ...(laws[scene].implicit ? { implicit: { tolerance: 1e-15, maxIterations: 20000 } } : {}) });

let worst = 0;
for (let scene = 0; scene < 9; ++scene) {
    const sim = await make(scene, scene === 4 ? all.filter(i => i !== 4 && i !== 7) : all);
    const listed = select(scene, 0, 2).map(r => r.slice(0, 2));
    if (scene !== 2) assert.deepEqual(sim.state().bonds.map(b => [b.a, b.b]), listed);
    // Every bonded pair is among the proximities of the search.
    const near = new Set(sim.proximities().map(String));
    assert.ok(listed.every(p => near.has(String(p))));
    for (let step = 0; step <= 8; ++step) {
        if (scene >= 5 && step === 5) sim.removeNode(7, { compiledQuirks: true });
        const broken = step ? sim.step(1 / 256) : 0;
        const counts = sim.counts();
        const [count] = select(scene, step, 0);
        assert.equal(counts.nodes, count[0]);
        assert.equal(counts.coordinates, count[1]);
        // GetNumConstraints is zero before the first Setup of a step.
        if (step) assert.equal(counts.constraints, count[2]);
        assert.equal(counts.proximities, count[3], `scene ${scene} step ${step}`);
        assert.equal(sim.proximities().length, counts.proximities);
        // The C++ map drops a bond one evaluation after it breaks (ChMatterPeriBB.cpp:97, 106).
        assert.equal(counts.bonds + broken, scene === 2 ? 0 : count[4]);
        const expected = select(scene, step, 1);
        sim.state().nodes.forEach((node, i) => [...node.position, ...node.velocity].forEach((x, k) => {
            const e = Math.abs(x - expected[i][k + 1]);
            worst = Math.max(worst, e);
            assert.ok(e <= TOLERANCE, `scene ${scene} step ${step} node ${i}: ${e}`);
        }));
    }
}

// The default removal drops the bonds of the node, which then falls freely.
const sim = await make(0);
const kept = sim.state().bonds.filter(b => b.a !== 7 && b.b !== 7);
sim.removeNode(7);
assert.deepEqual(sim.state().bonds, kept);
sim.step(1 / 256);
assert.ok(Math.abs(sim.state().nodes[7].velocity[2] + 9.81 / 256) < 1e-15);
const before = JSON.stringify(sim.state());
for (const call of [() => sim.removeNode(7), () => sim.removeNode(18), () => sim.removeNode(3, { part: 1 }),
    () => sim.removeNode(3, { part: 0, compiledQuirks: 1 })]) assert.throws(call);
assert.equal(JSON.stringify(sim.state()), before);
// Before the first step the compiled removal adds to uninitialized memory, and in a linear elastic part it crashes.
const early = await make(0);
assert.throws(() => early.removeNode(7, { compiledQuirks: true }));
const linear = await make(3);
linear.step(1 / 256);
assert.throws(() => linear.removeNode(7, { compiledQuirks: true }));

// The contact surface of each part, in single precision; none by default.
assert.deepEqual(sim.surfaces(), []);
const surfaced = await createPeridynamicsComposite(wasm, { nodes: cloud(true), horizon: 1.5,
    parts: [{ ...brittle, nodes: all }], contact: { ...contact, radii: Array(18).fill(0.1),
        surfaces: [{ friction: 0.5, restitution: 0.25, cohesion: 2, damping: 0.125, compliance: 0.75,
            complianceT: 1.5 }] } });
assert.deepEqual(surfaced.surfaces(), [{ friction: 0.5, restitution: 0.25, cohesion: 2, damping: 0.125,
    compliance: 0.75, complianceT: 1.5 }]);

// The mean of the two horizons decides a pair in any order; compiledHorizons takes that of the lower index.
const pair = (first, options) => createPeridynamicsComposite(wasm, { nodes: [[0, 0.6], [0.7, 1.2]].map(([d, horizon]) =>
    ({ position: [d, d, 0], horizon, volume: 0.1, mass: 1 })).sort((a, b) => first * (a.horizon - b.horizon)),
    parts: [{ ...brittle, nodes: [0, 1] }], ...options });
const bonded = async (first, options) => (await pair(first, options)).counts().bonds;
assert.deepEqual([await bonded(1), await bonded(-1)], [0, 0]);  // 0.99 m apart, mean 0.9 m
const compiledHorizons = true;
assert.deepEqual([await bonded(1, { compiledHorizons }), await bonded(-1, { compiledHorizons })], [0, 1]);
await assert.rejects(pair(1, { compiledHorizons: 1 }));
await assert.rejects(createPeridynamicsComposite(wasm, { nodes: cloud(false), horizon: 1.5,
    parts: [{ ...brittle, nodes: all }], compiledHorizons }));

// Raw exports: nothing without a network, a page of at most 100,000 pairs, and the memory of a large search.
const raw = (await WebAssembly.instantiate(wasm, {})).exports;
assert.equal(raw.peri_counts(), -1);
assert.equal(raw.peri_proximities(0, 1), -1);
assert.equal(raw.peri_surface_state(), -1);
assert.equal(raw.peri_remove_node(0, 0, 0), -1);
const grid = side => {  // nodes 1 m apart, bonded along the axes, with boxes of 1.1 m
    const n = side ** 3;
    const offset = (raw.mesh_values(8 * n) >>> 0) / 8;
    const values = new Float64Array(raw.memory.buffer);
    for (let i = 0; i < n; ++i) {
        values.set([i % side, Math.floor(i / side) % side, Math.floor(i / side ** 2), 0, 0, 0, 1, 0], offset + 8 * i);
    }
    assert.equal(raw.peri_new(2e3, 1, 1.1, 0, 1e30, 0, 0, 0), 3 * side * side * (side - 1));
    return ((3 * side - 2) ** 3 - n) / 2;  // pairs that differ by at most 1 on each axis
};
const pairs = grid(40);
assert.equal(pairs, 789516);
assert.equal(raw.peri_proximities(0, 100001), -1);
assert.equal(raw.peri_proximities(0, 100000), 200000);
assert.equal(raw.peri_proximities(700000, 100000), 2 * (pairs - 700000));
assert.equal(raw.peri_proximities(0xffffffff, 100000), 0);
assert.equal(raw.peri_counts(), 5);
assert.ok(grid(46) > 1e6);  // more pairs than one search takes
assert.equal(raw.peri_counts(), 5);  // the other counts stay readable
assert.deepEqual([...new Float64Array(raw.memory.buffer, raw.output_buffer() >>> 0, 5)],
    [46 ** 3, 3 * 46 ** 3, 0, 3 * 46 * 46 * 45, -1]);
assert.equal(raw.peri_proximities(0, 1), -1);
const bytes = raw.memory.buffer.byteLength;
assert.ok(bytes < 96 * 2 ** 20, `${bytes} bytes`);
console.log(`peridynamics container: largest error ${worst}, ${(bytes / 2 ** 20).toFixed(1)} MiB`);

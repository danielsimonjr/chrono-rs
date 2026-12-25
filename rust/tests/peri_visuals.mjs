// Replay of peri-visuals.csv (src/tests/rust/peri-visuals.sh): the glyph classes of Chrono::Peridynamics, the
// ChNodePeri flags and the force density of each bond.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createGlyphs, createPeridynamics, createPeridynamicsComposite } from "../web/chrono.mjs";

const wasm = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(process.argv[3] ?? new URL("peri-visuals.csv", import.meta.url), "utf8");
const table = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(table.length, 4328);
const TOLERANCE = 2e-13;  // absolute for positions (m) and velocities (m/s), as in peri_visuals.rs
const RELATIVE = 1e-13;  // relative to the scale of accelerations (1e3), densities (1e3) and force densities (1e7)
const dt = 1 / 256;
const index = new Map();
for (const row of table) {
    const key = row.slice(0, 3).join();
    index.set(key, [...(index.get(key) ?? []), row]);
}
let worst = 0, relative = 0;
const near = (x, y, what) => {
    assert.equal(x.length, y.length, what);
    x.forEach((v, i) => {
        worst = Math.max(worst, Math.abs(v - y[i]));
        assert.ok(Math.abs(v - y[i]) <= TOLERANCE, `${what}: ${v} for ${y[i]}`);
    });
};
const scaled = (x, y, scale, what) => x.forEach((v, i) => {
    relative = Math.max(relative, Math.abs(v - y[i]) / scale);
    assert.ok(Math.abs(v - y[i]) <= RELATIVE * scale, `${what}: ${v} for ${y[i]}`);
});

function cloud(rate, id) {
    return Array.from({ length: 18 }, (_, i) => {
        const p = id === 4 ? [0.1 * (i % 2), 0.5 * Math.floor(i / 2), 0]
            : [0.1 * (i % 3), 0.1 * (Math.floor(i / 3) % 3), 0.1 * Math.floor(i / 9)];
        const fixed = i === 0 || i === 5;
        return { position: p, velocity: fixed ? [0, 0, 0] : [3 * p[0] * rate, -p[1] * rate, 2 * p[2] * rate],
            volume: 1e-3, fixed, boundary: id !== 3 && (i === 2 || i === 15) };
    });
}
const laws = [
    { young: 2e4, damping: 0.002, maxStretch: 0.05 },
    { implicit: { young: 2e4, damping: 0.002, maxStretch: 0.03, breakStretch: 0.09, compiledQuirks: true } },
    { linearElastic: { young: 2e4, poisson: 0.3 } },
    { liquid: { density: 1000, viscosity: 0.01, pressureStiffness: 0.5, compiledQuirks: true } },
    { springs: { stiffness: 600, damping: 4, maxStretch: 0.06, compiledQuirks: true } },
];
const nodes = scene => cloud(scene === 2 || scene === 3 ? 1 : 3, scene);
const all = Array.from({ length: 18 }, (_, i) => i);

// Boundary flags need a contact; the radius of the generator is too small for the bonded nodes to touch.
const contact = { radius: 0.01 };
const scene = id => createPeridynamicsComposite(wasm, { nodes: nodes(id).map(n => ({ ...n, mass: 1 })), horizon: 0.15,
    gravity: [0, 0, -9.81], parts: [{ ...laws[id], nodes: all }], contact,
    ...(id === 1 ? { implicit: { tolerance: 1e-15, maxIterations: 20000 } } : {}) });

const names = ["Velocity", "Acceleration", "Dilation", "Density", "speed", "push", ""];
const extra = [[], [], [{ field: "dilation" }], [{ field: "density" }], []];
const steps = [];
for (let id = 0; id < 5; id++) {
    const sim = await scene(id);
    const options = { compiledQuirks: true, attach: id === 1
        ? [{ field: "velocity", name: "speed", min: -2, max: 3 }, { field: "acceleration", name: "push", min: -4, max: 5 }]
        : [{ field: "velocity" }, { field: "acceleration" }, ...extra[id]],
        ...(id === 1 || id === 3 ? { color: [0.2, 0.4, 0.6] } : {}) };
    let step = 0, scalars = Array(18).fill(0), densities = sim.state().bonds.map(() => 0);
    for (; index.has(`${id},${step},0`); step++) {
        const rows = kind => index.get(`${id},${step},${kind}`) ?? [];
        const what = `scene ${id} step ${step}`;
        if (step) {
            // The C++ holds the dilation, density and force density of the start of the step.
            if (extra[id].length) scalars = sim.nodeGlyphs(options).properties[2].data;
            densities = sim.forceDensities({ compiledQuirks: true });
            sim.step(dt);
        }
        const shown = sim.nodeGlyphs(options);
        const [head] = rows(0);
        assert.deepEqual([shown.mode, shown.items.length], ["point", head[3]]);
        assert.deepEqual(shown.nodes, all);
        const attributes = sim.nodeAttributes();
        rows(1).forEach((row, i) => {
            near(shown.items[i].position, row.slice(4, 7), what);
            assert.deepEqual(shown.items[i].color, row.slice(7, 10));
            near(shown.properties[0].data[i], row.slice(10, 13), what);
            scaled(shown.properties[1].data[i], row.slice(13, 16), 1e3, what);
            scaled([scalars[i]], [row[16]], 1e3, what);
            const a = attributes[i];
            assert.deepEqual([a.colliding, a.boundary, a.fluid, a.requiringBonds].map(Number), row.slice(17, 21), what);
            assert.equal(a.requiringCollision, a.boundary || a.fluid);
        });
        const { bonds } = sim.state();
        const arrows = (drawn, expected) => {
            assert.deepEqual([drawn.mode, drawn.items.length], ["vector", expected.length], what);
            expected.forEach((row, i) => {
                const bond = bonds[drawn.bonds[i]];
                assert.deepEqual([bond.a, bond.b], row.slice(3, 5));
                near(drawn.items[i].position, row.slice(5, 8), what);
                near(drawn.items[i].vector, row.slice(8, 11), what);
                assert.deepEqual(drawn.items[i].color, row.slice(11, 14));
            });
        };
        if (id === 3) assert.deepEqual(sim.bondGlyphs({ drawUnbroken: true }).items, []);
        else {
            arrows(sim.bondGlyphs(), rows(2));
            arrows(sim.bondGlyphs({ drawBroken: true, drawUnbroken: true, drawFractured: true }), rows(3));
        }
        if (id === 1) {
            assert.deepEqual(sim.nodeGlyphs({ drawNoncolliding: false }).nodes, rows(5).map(r => r[3]));
            assert.deepEqual(sim.nodeGlyphs({ drawColliding: false }).nodes, rows(6).map(r => r[3]));
        }
        for (const row of rows(7)) {
            const k = bonds.findIndex(b => b.a === row[3] && b.b === row[4]);
            const state = bonds[k].broken ? 2 : bonds[k].fractured ? 1 : 0;
            assert.equal(state, row[6], what);
            scaled([densities[k]], [row[5]], 1e7, what);
        }
        if (!step) {
            assert.deepEqual(shown.properties.map(p => [p.name, p.min, p.max]),
                rows(4).map(r => [names[r[4]], r[5], r[6]]));
        }
    }
    steps.push(step);
}
assert.deepEqual(steps, [13, 5, 9, 9, 4]);

// The documented defaults: true accelerations, the range given to the density, the broken bonds kept on request.
{
    const sim = await scene(0);
    for (let i = 0; i < 12; i++) sim.step(dt);
    const before = sim.state().nodes.map(n => n.velocity);
    sim.step(dt);
    const after = sim.state().nodes.map(n => n.velocity);
    const { properties: [push], items } = sim.nodeGlyphs({ attach: [{ field: "acceleration" }] });
    assert.deepEqual(items[0].color, [1, 1, 1]);
    assert.deepEqual([push.name, push.min, push.max], ["Acceleration", 0, 1]);
    push.data.forEach((a, i) => scaled(a, after[i].map((v, k) => (v - before[i][k]) / dt), 1e3, "acceleration"));
    assert.ok(push.data.some(a => Math.abs(a[2]) > 1));
    assert.deepEqual(sim.nodeAttributes().map(a => a.acceleration), push.data);
    assert.equal(sim.bondGlyphs({ keepBroken: true }).items.length, sim.damage().broken);
    // Glyphs of both kinds feed the buffers of createGlyphs.
    const glyphs = await createGlyphs(wasm);
    const { mode, items: arrows } = sim.bondGlyphs({ keepBroken: true });
    assert.ok(glyphs.irrlicht({ mode, items: arrows }).positions.length > 0);
    assert.ok(glyphs.irrlicht({ mode: "point", items }).positions.length > 0);

    // Sizes: SetVolumeSize is read back and changes nothing else.
    const state = sim.state();
    assert.equal(sim.nodeAttributes()[3].volumeSize, 0.01);
    sim.setVolumeSize(3, 0.1);
    const a = sim.nodeAttributes()[3];
    assert.deepEqual([a.volumeSize, a.volume, a.mass, a.horizon, a.collisionRadius], [0.1, 1e-3, 1, 0.15, 0.01]);
    assert.deepEqual(sim.state(), state);

    // Rejections keep the state.
    for (const bad of [{ part: 1 }, { attach: [{ field: "speed" }] }, { attach: [{ field: "dilation" }] },
        { attach: [{ field: "density" }] }, { attach: [{ field: "velocity" }, { field: "velocity" }] },
        { attach: [{ field: "velocity", min: NaN }] }, { color: [2, 0, 0] }, { drawColliding: 1 }]) {
        assert.throws(() => sim.nodeGlyphs(bad));
    }
    for (const bad of [{ part: 1 }, { part: -1 }, { drawBroken: 1 }]) assert.throws(() => sim.bondGlyphs(bad));
    assert.throws(() => sim.forceDensities({ compiledQuirks: 1 }));
    for (const [i, v] of [[18, 1], [-1, 1], [0, 0], [0, -1], [0, NaN]]) assert.throws(() => sim.setVolumeSize(i, v));
    assert.deepEqual(sim.state(), state);
}
{
    const { attach, ...law } = { attach: [{ field: "density" }], ...laws[3] };
    const sim = await createPeridynamics(wasm, { nodes: nodes(3), density: 1000, horizon: 0.15, liquid: law.liquid });
    const { items, properties: [density] } = sim.nodeGlyphs({ attach });
    assert.deepEqual([density.name, density.min, density.max, items[0].color], ["Density", 0, 1000, [1, 0, 0]]);
    assert.deepEqual(density.data, sim.liquidState().map(s => s.density));
    assert.throws(() => sim.nodeGlyphs({ attach, compiledQuirks: true }));
}

// The raw exports without a network, with bad flags and with a page above the limit.
const raw = (await WebAssembly.instantiate(wasm, {})).exports;
assert.deepEqual([raw.peri_node_glyphs(0, 3, 0, 0, 0), raw.peri_bond_glyphs(0, 1, 0, 1), raw.peri_force_densities(0),
    raw.peri_node_attributes(), raw.peri_set_volume_size(0, 1)], [-1, -1, -1, -1, -1]);

// The largest network: 100,000 nodes and just below 1,000,000 bonds stay below 96 MiB.
{
    const side = [100, 100, 10], count = 100000;
    const load = values => {
        const offset = raw.mesh_values(values.length) >>> 0;
        new Float64Array(raw.memory.buffer, offset, values.length).set(values);
    };
    const data = new Float64Array(8 * count);
    for (let i = 0; i < count; i++) {
        data.set([i % side[0], Math.floor(i / side[0]) % side[1], Math.floor(i / (side[0] * side[1])), 0, 0, 0, 1, 0], 8 * i);
    }
    load(data);
    const bonds = raw.peri_new(1, 1, 1.5, 0, 1e30, 0, 0, 0);
    assert.ok(bonds > 800000 && bonds < 1000000, `${bonds} bonds`);
    load(new Float64Array([0, 0, 1, 1, 0, 1]));
    assert.equal(raw.peri_node_glyphs(0, 3, 0, 0, 0), 6 + 13 * count);
    assert.equal(raw.peri_bond_glyphs(0, 3, 0, 100000), 1000000);
    assert.equal(raw.peri_bond_glyphs(0, 3, 0, 100001), -1);
    assert.equal(raw.peri_bond_glyphs(0, 16, 0, 1), -1);
    assert.equal(raw.peri_bond_glyphs(0, 3, 0xffffffff, 100000), 0);
    assert.equal(raw.peri_node_attributes(), 12 * count);
    assert.equal(raw.peri_force_densities(0), bonds);
    assert.equal(raw.peri_force_densities(2), -1);
    assert.equal(raw.peri_node_glyphs(0, 16, 0, 0, 0), -1);
    const used = raw.memory.buffer.byteLength / 2 ** 20;
    assert.ok(used < 96, `${used} MiB`);
}
console.log(`peri_visuals: ok, largest error ${worst.toExponential(2)}, relative ${relative.toExponential(2)}`);

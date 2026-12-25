// A peridynamic system resumed from checkpoint() continues bit for bit, broken bonds included, and still matches the
// compiled classes of peri-container.csv (src/tests/rust/peri-container.sh).
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createPeridynamics, createPeridynamicsComposite, resumePeridynamics } from "../web/chrono.mjs";

const wasm = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(process.argv[3] ?? new URL("peri-container.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
const TOLERANCE = 1e-11;  // absolute, in m and m/s, as in peri_checkpoint.rs

const all = [...Array(18).keys()];
const cloud = (boundary, mass) => all.map(i => {
    const [x, y, z] = [i % 3, Math.floor(i / 3) % 3, Math.floor(i / 9)];
    const fixed = i === 0 || i === 5;
    return { position: [x, y, z], velocity: fixed ? [0, 0, 0] : [3 * x * 0.1, -y * 0.1, 2 * z * 0.1], volume: 1, fixed,
        boundary: boundary && [2, 4, 15].includes(i), ...(mass ? { mass } : {}) };
});
const contact = { radius: 0.1 }, gravity = [0, 0, -9.81], horizon = 1.5;

// ChMatterPeriBB with a node removed as compiled: a new instance continues from every step.
let worst = 0;
{
    let sim = await createPeridynamicsComposite(wasm, { nodes: cloud(true, 1), horizon, gravity, contact,
        parts: [{ young: 2e3, damping: 0.002, nodes: all }] });
    for (let step = 1; step <= 8; ++step) {
        if (step === 5) sim.removeNode(7, { compiledQuirks: true });
        sim = await resumePeridynamics(wasm, sim.checkpoint());
        sim.step(1 / 256);
        const expected = rows.filter(r => r[0] === 5 && r[1] === step && r[2] === 1);
        assert.equal(expected.length, 18);
        sim.state().nodes.forEach((node, i) => [...node.position, ...node.velocity].forEach((x, k) => {
            const e = Math.abs(x - expected[i][k + 4]);
            worst = Math.max(worst, e);
            assert.ok(e <= TOLERANCE, `step ${step} node ${i}: ${e}`);
        }));
    }
}

// Every kind of system: 2 N steps are N steps, a checkpoint and N steps, to the last bit of the state.
const brittle = { young: 2e3, damping: 0.002, maxStretch: 0.004 };
const block = (first, law) => ({ ...law, nodes: all.slice(first, first + 6) });
const systems = {
    brittle: { nodes: cloud(true), density: 1, ...brittle },
    reference: { nodes: cloud(true), density: 1, ...brittle, normalization: "reference" },
    implicit: { nodes: cloud(true), density: 1, ...brittle, implicit: { breakStretch: 0.012, maxIterations: 5000 } },
    linear: { nodes: cloud(true), density: 1, young: 2e3, linearElastic: { poisson: 0.3, maxStretch: 0.004 } },
    springs: { nodes: cloud(true), density: 1, springs: { stiffness: 100, damping: 1, maxStretch: 0.004 } },
    mixed: { nodes: cloud(true, 1), parts: [block(0, brittle), block(6, { springs: { stiffness: 100, damping: 1,
        maxStretch: 0.004 } }), block(12, { implicit: { ...brittle, breakStretch: 0.012 } })] },
    liquid: { nodes: cloud(false), density: 1, liquid: { viscosity: 0.01, pressureStiffness: 0.5 }, contact: undefined },
};
const image = sim => JSON.stringify([sim.state(), sim.damage(), sim.nodeAttributes(), sim.counts(), sim.impacts(),
    sim.obstacles(), sim.energy(), sim.surfaces()]);
for (const [name, options] of Object.entries(systems)) {
    const sim = await createPeridynamics(wasm, { horizon, gravity, contact, ...options });
    for (let i = 0; i < 12; ++i) sim.step(1 / 256);
    const before = sim.damage().broken;
    const bytes = sim.checkpoint();
    const copy = await resumePeridynamics(wasm, bytes);
    assert.deepEqual(copy.checkpoint(), bytes);
    assert.equal(image(copy), image(sim));
    for (let i = 0; i < 28; ++i) assert.equal(copy.step(1 / 256), sim.step(1 / 256));
    assert.equal(image(copy), image(sim), name);
    assert.deepEqual(copy.checkpoint(), sim.checkpoint());
    if (name === "liquid") assert.deepEqual(copy.liquidState(), sim.liquidState());
    else assert.ok(before > 0 && sim.damage().broken > before, `${name}: ${before}`);
    if (name === "linear") assert.deepEqual(copy.linearState(), sim.linearState());
}

// clone() is an independent system.
{
    const sim = await createPeridynamics(wasm, { horizon, gravity, contact, ...systems.brittle });
    sim.setVolumeSize(3, 0.25);
    sim.step(1 / 256);
    const copy = await sim.clone(), kept = image(sim);
    assert.equal(image(copy), kept);
    copy.step(1 / 256);
    assert.equal(image(sim), kept);
    sim.step(1 / 256);
    assert.equal(image(copy), image(sim));
}

// Damaged bytes are rejected, and the raw loader keeps the network. Every instance stays below 96 MiB.
const raw = (await WebAssembly.instantiate(wasm, {})).exports;
assert.equal(raw.peri_checkpoint(0), -1);  // no network
assert.equal(raw.checkpoint_save(5), 0);  // peri_checkpoint reads the pages
assert.equal(raw.peri_info(), -1);
const save = instance => {
    const pages = [];
    let size = 0, count;
    do {
        count = instance.peri_checkpoint(size);
        pages.push(new Uint8Array(instance.memory.buffer, instance.checkpoint_buffer() >>> 0, count).slice());
        size += count;
    } while (count === 4 * 2 ** 20);
    return new Uint8Array(Buffer.concat(pages));
};
const n = 100000, side = 100;  // 100 x 100 x 10 nodes 1 m apart
const offset = (raw.mesh_values(8 * n) >>> 0) / 8;
const values = new Float64Array(raw.memory.buffer);
for (let i = 0; i < n; ++i) {
    values.set([i % side, Math.floor(i / side) % side, Math.floor(i / side ** 2), 0, 0, 0, 1, 0], offset + 8 * i);
}
const bonds = raw.peri_new(2e3, 1, 1.5, 0, 1e30, 0, 0, 0);  // the 18 neighbors within 1.5 m, less the surface
assert.ok(bonds > 8e5 && bonds <= 1e6, `${bonds} bonds`);
const bytes = save(raw), size = bytes.length;
assert.ok(size > 18 * bonds);
const load = (instance, data) => {
    const at = instance.input_buffer(data.length) >>> 0;  // can grow the memory
    new Uint8Array(instance.memory.buffer, at, data.length).set(data);
    return instance.checkpoint_load(5);
};
const megabytes = [raw.memory.buffer.byteLength / 2 ** 20];
// Two networks of this size do not fit in one instance: rejected, and the first one stays.
assert.equal(load(raw, bytes), -1);
assert.ok(Buffer.from(save(raw)).equals(bytes));
megabytes.push(raw.memory.buffer.byteLength / 2 ** 20);
// A new instance takes it and steps; a damaged file then leaves a network as it is.
const fresh = (await WebAssembly.instantiate(wasm, {})).exports;
assert.equal(load(fresh, bytes), bonds);
fresh.mesh_values(0);
assert.equal(fresh.peri_step(1e-6), 0);
megabytes.push(fresh.memory.buffer.byteLength / 2 ** 20);
const broken = bytes.slice();
broken[1000] ^= 1;
const small = (await createPeridynamics(wasm, { horizon, gravity, contact, ...systems.brittle })).checkpoint();
const third = (await WebAssembly.instantiate(wasm, {})).exports;
assert.equal(load(third, small), 73);
assert.equal(load(third, broken), -1);
assert.ok(Buffer.from(save(third)).equals(small));
assert.equal(load(third, small), 73);
megabytes.push(third.memory.buffer.byteLength / 2 ** 20);
await assert.rejects(resumePeridynamics(wasm, broken));
await assert.rejects(resumePeridynamics(wasm, bytes.slice(0, 100)));
await assert.rejects(resumePeridynamics(wasm, "bytes"));
console.log(`peridynamics checkpoint: largest error ${worst}, ${bonds} bonds in ${size} bytes, ` +
    `${megabytes.map(x => x.toFixed(1)).join(" / ")} MiB`);
assert.ok(megabytes.every(x => x < 96), `${megabytes} MiB`);

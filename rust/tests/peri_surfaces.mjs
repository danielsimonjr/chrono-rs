// Replay of peri-surfaces.csv (src/tests/rust/peri-surfaces.sh): one contact surface per ChMatterPeriBB matter.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createPeridynamicsComposite } from "../web/chrono.mjs";

const wasm = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(process.argv[3] ?? new URL("peri-surfaces.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
const TOLERANCE = 1e-12;  // absolute, in m, m/s and N s, as in peri_surfaces.rs
const dt = 1 / 128;
const spacing = 0.125;
// Fill factors (horizon, collision radius) of the kinds A, B and C.
const factors = [[1.5, 0.5], [0.8, 0.6], [2, 0.3]];
assert.equal(rows.length, 3 * 51);

const surface = (friction, restitution, compliance = 0, complianceT = 0, damping = 0) =>
    ({ friction, restitution, compliance, complianceT, damping });

function scene(id, surfaces) {
    // [matter (-1 for none), kind, x, mass, velocity] per node, one pair every 2 m.
    const seeds = [];
    const pair = (a, b, x, va, vb) => {
        seeds.push([a, Math.max(a, 0), x - 0.12, 1, va]);
        seeds.push([b, b, x + 0.12, 2, vb]);
    };
    if (id === 0) {
        pair(0, 1, 0, [0.6, 0.5, 0], [-0.6, -0.2, 0]);
        pair(0, 1, 2, [0.6, 0.05, 0], [-0.6, 0, 0.03]);
        pair(1, 1, 4, [0.6, 0.4, 0], [-0.6, -0.3, 0]);
        pair(-1, 0, 6, [0.6, 0, 0], [-0.6, 0, 0]);
        seeds[4][1] = 0;  // filled into B with the factors of A, then added to A
    } else if (id === 1) {
        pair(0, 1, 0, [0.6, 0.5, 0], [-0.6, -0.2, 0]);
        pair(0, 0, 2, [0.6, 0.3, 0], [-0.6, 0, 0.1]);
    } else {
        pair(0, 1, 0, [0.6, 0.5, 0], [-0.6, -0.2, 0]);
        pair(0, 2, 2, [0.6, 0.4, 0], [-0.6, -0.1, 0]);
        pair(1, 2, 4, [0.6, 0.2, 0], [-0.6, -0.3, 0]);
    }
    const parts = surfaces.map((_, k) => ({ young: 150, damping: 0.001, maxStretch: 1e30,
        horizon: factors[k][0] * spacing, nodes: [] }));
    seeds.forEach(([matter], i) => { if (matter >= 0) parts[matter].nodes.push(i); });
    if (id === 0) parts[0].nodes.push(4);
    return {
        nodes: seeds.map(([, , x, mass, velocity]) => ({ position: [x, 0, 0], velocity, volume: 1 / 512, mass,
            boundary: true })),
        horizon: 0.1875, parts,
        contact: { radius: 1 / 16, friction: 0, restitution: 0, bounceThreshold: dt, recovery: 1,
            maxRecoverySpeed: 0, fragmentEnvelopes: [0, dt, dt / 2], surfaces,
            radii: seeds.map(([, kind]) => factors[kind][1] * spacing) },
    };
}

const surfaces = id => id === 1
    ? [surface(0.4, 0, 2e-5, 1e-5, 0.05), surface(0.25, 0.5, 3e-5, 4e-5, 0.02)]
    : [surface(0.3, 0.6), surface(0.7, 0.45), ...(id === 2 ? [surface(0.5, 0.8)] : [])];

let worst = 0;
const close = (v, e) => v.forEach((x, k) => {
    worst = Math.max(worst, Math.abs(x - e[k]));
    assert.ok(Math.abs(x - e[k]) <= TOLERANCE, `${v} vs ${e}`);
});
for (const id of [0, 1, 2]) {
    const sim = await createPeridynamicsComposite(wasm, scene(id, surfaces(id)));
    // GetContactMaterial of each matter, in single precision.
    assert.deepEqual(sim.surfaces(), surfaces(id).map(s => Object.fromEntries(
        Object.entries({ cohesion: 0, ...s }).map(([k, v]) => [k, Math.fround(v)]))));
    let hits = 0;
    for (let step = 0; step <= 50; ++step) {
        const [s, i, n, ...reference] = rows.shift();
        assert.deepEqual([s, i], [id, step]);
        if (step) sim.step(dt);
        const { nodes, bonds } = sim.state();
        assert.deepEqual([nodes.length, bonds.length], [n, 0]);
        nodes.forEach((node, j) => {
            close(node.position, reference.slice(6 * j, 6 * j + 3));
            close(node.velocity, reference.slice(6 * j + 3, 6 * j + 6));
        });
        const impacts = sim.impacts().sort((a, b) => a.a - b.a || a.b - b.b);
        const at = 6 * n;
        assert.equal(impacts.length, reference[at], `scene ${id} step ${step}`);
        hits += impacts.length;
        impacts.forEach((h, k) => {
            const e = reference.slice(at + 1 + 9 * k, at + 10 + 9 * k);
            assert.deepEqual([h.a, h.b], e.slice(0, 2));
            close([-h.penetration, ...h.normal, ...h.impulse], e.slice(2));
        });
    }
    assert.ok(hits > 0);
}

// Rejections: a wrong surface count, a restitution above one, a missing radius, a zero radius, radii without
// surfaces, and a radius that Bullet's single precision reads as infinite.
const base = scene(0, surfaces(0));
const withContact = contact => ({ ...base, contact: { ...base.contact, ...contact } });
for (const options of [
    withContact({ surfaces: surfaces(2) }),
    withContact({ surfaces: [surface(0.3, 1.5), surface(0.7, 0.45)] }),
    withContact({ radii: base.contact.radii.slice(1) }),
    withContact({ radii: base.contact.radii.map((r, i) => i === 3 ? 0 : r) }),
    withContact({ surfaces: undefined }),
    withContact({ radii: base.contact.radii.map((r, i) => i === 3 ? 1e39 : r) }),
]) await assert.rejects(createPeridynamicsComposite(wasm, options));

// The raw export: a wrong part count or buffer length is rejected with the system unchanged.
const raw = (await WebAssembly.instantiate(wasm, {})).exports;
const write = values => {
    const offset = raw.mesh_values(values.length) >>> 0;
    new Float64Array(raw.memory.buffer, offset, values.length).set(values);
};
write([0, 0, 0, 0, 0, 0, 1, 0, 1, 0, 0, 0, 0, 0, 1, 0]);
assert.ok(raw.peri_new(1, 1, 0.5, 0, 1, 0, 0, 0) >= 0);
assert.equal(raw.peri_surfaces(1), -1);  // no contact yet
write([1, 1]);
assert.equal(raw.peri_contact(0.1, 0, 0, 0, 1, 0), 0);
write([0.3, 0.6, 0, 0, 0, 0, 0.1, 0.2]);
assert.equal(raw.peri_surfaces(2), -1);
write([0.3, 0.6, 0, 0, 0, 0, 0.1]);
assert.equal(raw.peri_surfaces(1), -1);
write([0.3, 0.6, 0, 0, 0, 0, 0.1, 0.2]);
assert.equal(raw.peri_surfaces(1), 0);
console.log(`peri_surfaces.mjs: ${3 * 51} rows, largest error ${worst.toExponential(2)}`);

// Replays src/tests/rust/multicore-callbacks.sh through createMulticoreSystem
// and createMulticoreSmcSystem (the native replay is multicore_callbacks.rs):
// setComposition, setAddContactCallback and addContact.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMulticoreSmcSystem, createMulticoreSystem } from "../web/chrono.mjs";
import { compare, rows as parse } from "./common/multicore_replay.mjs";

const wasm = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = parse(await readFile(new URL("multicore-callbacks.csv", import.meta.url), "utf8"));
assert.equal(rows.length, 126);
// Largest absolute difference (m, m/s, rad/s) and of a callback argument.
const TOL = 1e-12;
const dt = .002;
const f = Math.fround;
// The laws of the strategy of the generator.
const laws = { friction: "max", cohesion: "max", restitution: "max", damping: "max", compliance: "mean", adhesionMultiplier: "max",
    stiffnessCoefficient: "min", dampingCoefficient: "max" };

// The materials of the generator, whose products are in single precision.
const friction = k => k ? f(.25 * k) : f(.4);
const nsc = k => ({ friction: friction(k), rolling: f(f(.01) * k), spinning: f(f(.02) * k), cohesion: f(f(.001) * (k + 1)),
    compliance: f(f(1e-5) * (k + 1)), complianceT: f(f(2e-5) * (k + 1)), complianceRolling: f(f(3e-5) * (k + 1)),
    complianceSpinning: f(f(4e-5) * (k + 1)) });
const smc = k => ({ friction: friction(k), rolling: f(f(.01) * k), spinning: f(f(.02) * k), young: 1e6 * (k + 1), poisson: f(.3),
    restitution: f(f(.1) * (k + 1)), adhesion: f(f(.01) * (k + 1)), adhesionDmt: f(f(.1) * (k + 1)), adhesionPerko: f(f(.2) * (k + 1)),
    kn: 1e5 * (k + 1), kt: 1.5e5 * (k + 1), gn: 10 * (k + 1), gt: 5 * (k + 1) });

function create(smooth, extra = {}) {
    const at = [[0, 0, 0], [-.5, .25, .1496], [.25, .75, .1496], [.75, -.5, .424]];
    const speed = [[0, 0, 0], [.5, .25, 0], [-.25, .5, 0], [.75, 0, 0]];
    const bodies = at.map((position, k) => ({
        mass: .4, inertia: [.004, .005, .006], position, velocity: speed[k], fixed: k === 0,
        shapes: [{ ...(k ? { type: "sphere", size: [k === 3 ? .05 : .15] } : { type: "box", size: [2, 2, .1], position: [0, 0, -.1] }),
            material: (smooth ? smc : nsc)(k) }],
    }));
    const options = { bodies, compiledQuirks: true, bilateralIterations: 0, ...extra };
    return smooth ? createMulticoreSmcSystem(wasm, { bilateralIterations: 100, ...options, ...extra })
        : createMulticoreSystem(wasm, { envelope: .005, iterations: { sliding: 30 }, ...options });
}
const state = out => out.bodies.flatMap(b => [...b.position, ...b.rotation, ...b.velocity, ...b.angularVelocity]);
// The contact of body 3 with the ground at the plane z = 0.3.
const plane = ([x, y, z]) => ({ bodies: [3, 0], normal: [0, 0, -1], pointA: [x, y, z - .125], pointB: [x, y, .3],
    distance: z - .125 - .3, effectiveRadius: .125 });

let worst = 0;
for (let scene = 0; scene < 6; ++scene) {
    const smooth = scene >= 3;
    const sim = await create(smooth);
    const calls = [];
    if (scene % 3 === 0) sim.setComposition(laws);
    if (scene % 3 === 1) {
        assert.equal(sim.addContactCallback(), undefined);
        const callback = (c, m) => {
            calls.push(...c.bodies, ...c.normal, ...c.pointA, ...c.pointB, c.distance, c.effectiveRadius);
            const scale = f(1 + c.pointA[0]);
            const far = c.pointB[1] > .5;
            const name = smooth ? "mu" : "slidingFriction";
            m[name] = far ? 0 : f(m[name] * scale);
            if (far) m[smooth ? "adhesion" : "cohesion"] = .25;
            // Both ways: the material changed in place, or one returned.
            return calls.length === 13 ? undefined : { ...m };
        };
        sim.setAddContactCallback(callback);
        assert.equal(sim.addContactCallback(), callback);
    }
    let position = [.75, -.5, .424];
    for (const row of rows.filter(r => r[0] === scene)) {
        const [, step, tag, count] = row;
        const what = `scene ${scene} step ${step}`;
        if (tag === 1) {
            worst = Math.max(worst, compare(calls, row.slice(3), TOL, `${what} calls`));
            calls.length = 0;
            continue;
        }
        if (step === 0) continue;
        if (scene % 3 === 2) sim.addContact({ ...plane(position), materials: [3, 1].map(smooth ? smc : nsc) });
        const out = sim.step(dt);
        assert.equal(out.contacts, count, what);
        // The bodies of every contact; the native replay compares the
        // composites, which the states depend on.
        const width = smooth ? 15 : 10;
        assert.deepEqual(sim.contacts().map(c => c.bodies), Array.from({ length: count }, (_, i) => row.slice(4 + width * i, 6 + width * i)));
        worst = Math.max(worst, compare(state(out), row.slice(4 + width * count), TOL, what));
        position = out.bodies[3].position;
    }
}

for (const smooth of [false, true]) {
    // The candidates are the contacts of the next step with the composites
    // of the laws in use, before the callback; documented points.
    const sim = await create(smooth, { compiledQuirks: false });
    sim.setComposition({ friction: "sum" });
    const [first] = sim.candidateContacts();
    assert.deepEqual(first.bodies, [0, 1]);
    assert.equal(first.composite[smooth ? "mu" : "slidingFriction"], f(f(.4) + f(.25)));
    assert.ok(Math.abs(first.pointB[0] + .5) < 1e-12);
    let seen;
    sim.setAddContactCallback(c => { seen ??= c; });
    sim.step(dt);
    assert.deepEqual({ ...seen, composite: first.composite }, first);
    // A composite out of range, a missing value or a throw refuses the step.
    const before = sim.candidateContacts();
    const name = smooth ? "kn" : "compliance";
    for (const bad of [-1, NaN, Infinity, "1", undefined]) {
        sim.setAddContactCallback((c, m) => { m[name] = bad; });
        assert.throws(() => sim.step(dt), RangeError, `${bad}`);
    }
    sim.setAddContactCallback(() => { throw new Error("stop"); });
    assert.throws(() => sim.step(dt), /stop/);
    assert.deepEqual(sim.candidateContacts(), before);
    sim.setAddContactCallback();
    assert.equal(sim.addContactCallback(), undefined);
    assert.equal(sim.step(dt).contacts, 2);
    assert.throws(() => sim.setAddContactCallback(1), RangeError);
    for (const bad of [{ friction: "product" }, { grip: "min" }, null]) assert.throws(() => sim.setComposition(bad), RangeError);
    // AddContact with the materials of the shapes, for one step only.
    const contact = plane([.75, -.5, .424]);
    sim.addContact({ ...contact, shapes: [3, 0] });
    assert.equal(sim.step(dt).contacts, 3);
    assert.equal(sim.step(dt).contacts, 2);
    for (const bad of [{ bodies: [3, 3] }, { bodies: [3, 4] }, { bodies: [3] }, { shapes: [0, 3] }, { shapes: [.5, 0] }, { normal: [0, 0, 2] },
        { pointA: [NaN, 0, 0] }, { pointB: [0, 0, Infinity] }, { distance: NaN }, { effectiveRadius: 0 }, { materials: [{}] },
        { materials: [{ friction: -1 }, {}] }]) {
        assert.throws(() => sim.addContact({ ...contact, shapes: [3, 0], ...bad }), RangeError, JSON.stringify(bad));
    }
    assert.equal(sim.step(dt).contacts, 2);
    sim.addContact({ ...contact, shapes: [3, 0] });
    sim.clearAddedContacts();
    assert.equal(sim.step(dt).contacts, 2);
    // Empty in C++: no effect and no pair.
    sim.setNumThreads(8);
    assert.throws(() => sim.setNumThreads(.5), RangeError);
    assert.deepEqual(sim.proximities(), []);
}

// The exports check their records on their own.
const { exports: raw } = await WebAssembly.instantiate(wasm);
function set(values) {
    const offset = raw.mesh_values(values.length) >>> 0;
    new Float64Array(raw.memory.buffer, offset, values.length).set(values);
}
for (const smooth of [0, 1]) {
    set([0, 0, 0, 0, 2, 0, 3, 3]);
    assert.equal(raw.multicore_system_set_composition(smooth), 0);
    assert.equal(raw.multicore_system_clear_callback(smooth), 0);
    assert.equal(raw.multicore_system_clear_contacts(smooth), 0);
    assert.equal(raw.multicore_system_set_num_threads(smooth, 1), 0);
    (smooth ? raw.multicore_smc_system_create : raw.multicore_nsc_create)(false);
    assert.equal(raw.multicore_system_set_composition(smooth), 1);
    for (const bad of [[0, 0, 0, 0, 2, 0, 3], [0, 0, 0, 0, 2, 0, 3, 4], [0, 0, 0, 0, 2, 0, 3, .5]]) {
        set(bad);
        assert.equal(raw.multicore_system_set_composition(smooth), 0);
    }
    const width = smooth ? 13 : 11;
    set(Array(width).fill(1));
    for (const [count, ok] of [[1, 1], [0, 0], [2, 0], [0xffffffff, 0]]) assert.equal(raw.multicore_system_set_composites(smooth, count), ok);
    assert.equal(raw.multicore_system_clear_callback(smooth), 1);
    assert.equal(raw.multicore_system_clear_callback(smooth), 0);
    set(Array(14).fill(0));
    assert.equal(raw.multicore_system_add_contact(smooth), 0);
}

// 65536 waiting contacts are the most; a step refuses more than 8192.
const { exports: big } = await WebAssembly.instantiate(wasm);
big.multicore_nsc_create(false);
const write = values => {
    const offset = big.mesh_values(values.length) >>> 0;
    new Float64Array(big.memory.buffer, offset, values.length).set(values);
};
for (let k = 0; k < 2; ++k) {
    write([1, 1, 1, 1, 0, 0, 0, 0, 0, k, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, k ? 0 : 1, 1]);
    assert.equal(big.multicore_nsc_add_body(0), k);
}
const material = [.5, 0, 0, 0, 0, 0, 0, 0];
const record = [0, 1, 0, 0, 0, 0, 1, 0, 0, .5, 0, 0, .5, 0, 1, ...material, ...material];
const add = count => {
    for (let i = 0; i < count; ++i) {
        write(record);
        assert.equal(big.multicore_system_add_contact(0), 1);
    }
};
add(8192);
assert.equal(big.multicore_nsc_step(1e-3), 4 + 26);
add(8193);
assert.equal(big.multicore_nsc_step(1e-3), -1);
// The refused step keeps the contacts; without them the next one runs.
assert.equal(big.multicore_system_clear_contacts(0), 1);
assert.equal(big.multicore_nsc_step(1e-3), 4 + 26);
add(65536);
write(record);
assert.equal(big.multicore_system_add_contact(0), 0);
const bytes = big.memory.buffer.byteLength;
assert.ok(bytes < 96 * 2 ** 20, `${bytes} bytes`);
console.log(`multicore callbacks: ${rows.length} rows, largest error ${worst}; 65536 waiting contacts in ${(bytes / 2 ** 20).toFixed(1)} MiB`);

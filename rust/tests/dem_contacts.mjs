// Contact information of ChSystemDem through Wasm: SetRecordingContactInfo,
// GetContacts, the per-contact getters, getNeighbors and GetParticleLinAcc,
// with the closed-form values of rust/tests/dem_contacts.rs (tolerance
// 1e-11), and the bound of 65,536 records for one call.
// Run from the repository root after building the release Wasm module.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createDem, resumeDem } from "../web/chrono.mjs";

const bytes = await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm");
const module = await WebAssembly.compile(bytes);
const near = (x, y) => assert.ok(Math.abs(x - y) < 1e-11, x + " != " + y);
const nearAll = (a, b) => { assert.equal(a.length, b.length); a.forEach((x, i) => near(x, b[i])); };
const base = { radius: 1, mass: 2, stiffness: 200, damping: 0, gravity: [0, 0, 0],
    min: [-10, -10, -10], max: [10, 10, 10] };

// A pair under multi-step friction.
{
    const sim = await createDem(module, { ...base, friction: { coefficient: 1, stiffness: 200, damping: 0, mode: "multi" },
        particles: [{ position: [1.5, 0, 0] }, { position: [0, 0, 0], velocity: [0, 1, 0] },
            { position: [5, 5, 5] }] });
    assert.equal(sim.frictionMode, "multiStep");
    assert.equal(sim.recordingContactInfo, false);
    await sim.step(0.01);
    assert.equal(sim.contacts(), null);
    assert.equal(sim.contactValue("normalForce", 0, 1), null);
    sim.setRecordingContactInfo(true);
    assert.equal(sim.recordingContactInfo, true);
    await sim.step(0.01);
    const list = sim.contacts();
    assert.equal(list.length, 1);
    const r = list[0];
    assert.deepEqual([r.particle, r.partner, r.boundary], [0, 1, false]);
    const hertz = Math.sqrt(1 - (sim.particle(0).position[0] - sim.particle(1).position[0]) / 2);
    assert.ok(hertz > 0);
    // The normal force points from grain 1 to grain 0, the tangential
    // force opposes the slip of grain 0 relative to grain 1 (-Y).
    assert.ok(r.normalForce[0] > 0 && r.tangentialForce[1] > 0);
    nearAll(sim.contactValue("normalForce", 1, 0), r.normalForce.map(x => -x));
    nearAll(sim.contactValue("slidingFrictionForce", 0, 1), r.tangentialForce);
    nearAll(sim.contactValue("rollingFrictionTorque", 0, 1), [0, 0, 0]);
    nearAll(sim.contactValue("rollingVelocity", 0, 1), [0, 0, 0]);
    assert.equal(sim.contactValue("collisionTime", 0, 1), 0);
    nearAll(sim.contactValue("normalForce", 0, 2), [0, 0, 0]);
    assert.throws(() => sim.contactValue("speed", 0, 1), RangeError);
    assert.deepEqual(sim.neighbors(0), [{ particle: 1 }]);
    assert.deepEqual(sim.neighbors(2), []);
    assert.throws(() => sim.neighbors(3), RangeError);
    // The force on grain 0 over its mass, as the integrator used it.
    nearAll(sim.particleAcceleration(0), r.normalForce.map((x, i) => (x + r.tangentialForce[i]) / 2));
    const copy = await resumeDem(module, sim.checkpoint());
    assert.deepEqual(copy.contacts(), list);
    assert.deepEqual(copy.particleAcceleration(0), sim.particleAcceleration(0));
}

// The first step of the pair of dem_contacts.rs, exact values.
{
    const sim = await createDem(module, { ...base, friction: { coefficient: 1, stiffness: 200, damping: 0, mode: "multi" },
        particles: [{ position: [1.5, 0, 0] }, { position: [0, 0, 0], velocity: [0, 1, 0] }] });
    sim.setRecordingContactInfo(true);
    await sim.step(0.01);
    assert.equal(sim.contactCount(), 1);
    const [r] = sim.contacts();
    const hertz = Math.sqrt(0.5);
    nearAll(r.normalForce, [hertz * 100, 0, 0]);
    nearAll(r.tangentialDisplacement, [0, -0.01, 0]);
    nearAll(r.tangentialForce, [0, 0.01 * 200 * hertz, 0]);
}

// Gravity and a floor: accelerations of a free and a fixed grain.
{
    const sim = await createDem(module, { ...base, gravity: [0, 0, -9.81], planes: [{ position: [0, 0, 0], normal: [0, 0, 1] }],
        particles: [{ position: [0, 0, 0.75] }, { position: [4, 0, 0.75], fixed: true }] });
    nearAll(sim.particleAcceleration(0), [0, 0, 0]);
    await sim.step(0.01);
    nearAll(sim.particleAcceleration(0), [0, 0, 12.5 - 9.81]);
    nearAll(sim.particleAcceleration(1), [0, 0, 12.5 - 9.81]);
    assert.deepEqual(sim.neighbors(0), [{ boundary: 6 }]);
    // Boundary contacts come only with the material-based law.
    sim.setRecordingContactInfo(true);
    await sim.step(0.01);
    assert.equal(sim.contacts(), null);
}

// At most 65,536 records in one call: 8,192 grains on eight planes each,
// within the 12 partners of a grain.
const raw = async count => {
    const { exports: wasm } = await WebAssembly.instantiate(module);
    assert.ok(wasm.dem_init(1, 1, 1, 0, 0, 0, 0, -1, -1, -1, 3 * count + 1, 2, 2));
    assert.ok(wasm.dem_material(1e5, 0.3, 0.5, 1e5, 0.3, 0.5, 0.5) > 0);
    for (let k = 0; k < 8; k++) assert.equal(wasm.dem_add_plane(0, 0, 0.001 * k, 0, 0, 1, 0, 0, 0, 0), k);
    for (let i = 0; i < count; i++) assert.ok(wasm.dem_add(3 * i, 0, 0.5, 0, 0, 0));
    assert.equal(wasm.dem_recording(1), 1);
    assert.ok(wasm.dem_run(1e-6, 1) > 0, `step error ${wasm.dem_step_error()}`);
    return wasm;
};
{
    const wasm = await raw(8192);
    assert.equal(Number(wasm.dem_contacts()), 65536);
    assert.ok(wasm.memory.buffer.byteLength < 96 * 2 ** 20, `${wasm.memory.buffer.byteLength} bytes`);
    const over = await raw(8193);
    assert.equal(Number(over.dem_contacts()), -2);
    assert.ok(over.memory.buffer.byteLength < 96 * 2 ** 20);
}
console.log("dem_contacts.mjs passed");

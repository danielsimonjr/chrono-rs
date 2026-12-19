// Per-body speed limits and gyroscopic torque through the rigid Wasm API.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem, createShaftCoupledSystem } from "../web/chrono.mjs";

const bytes = await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm");
const module = await WebAssembly.compile(bytes);
const defaults = { enabled: false, linear: 0.5, angular: Math.fround(2 * Math.PI) };
function near(actual, expected) {
    assert.equal(actual.length, expected.length);
    actual.forEach((x, i) => assert.ok(Math.abs(x - expected[i]) < 1e-12, x + " != " + expected[i]));
}

{
    const world = await createSystem(module);
    const id = world.addBody();
    assert.deepEqual(world.speedLimits(id), defaults);
    assert.equal(world.usesGyroTorque(id), true);
    const initial = world.checkpoint();
    world.setSpeedLimits(id, { linear: 0.1, angular: 0.7 });
    world.speedLimits(id).linear = 99;
    assert.deepEqual(world.speedLimits(id), { enabled: true, linear: Math.fround(0.1), angular: Math.fround(0.7) });
    world.setSpeedLimits(id);
    assert.deepEqual(world.speedLimits(id), { ...defaults, enabled: true });
    world.setSpeedLimits(id, { enabled: false });
    world.setUseGyroTorque(id, false);
    world.setUseGyroTorque(id, true);
    assert.deepEqual(world.checkpoint(), initial);

    world.setVelocity(id, [3, -4, 0]);
    world.setAngularVelocity(id, [0, 6, 8]);
    const before = world.state(id);
    world.clampSpeed(id);
    assert.deepEqual(world.state(id), before);
    world.setSpeedLimits(id, { angular: 2 });
    assert.deepEqual(world.state(id), before);
    world.clampSpeed(id);
    near(world.state(id).velocity, [0.3, -0.4, 0]);
    near(world.state(id).angularVelocity, [0, 1.2, 1.6]);
    world.setSpeedLimits(id, { linear: 0, angular: 0 });
    world.clampSpeed(id);
    near(world.state(id).velocity, [0, 0, 0]);
    near(world.state(id).angularVelocity, [0, 0, 0]);
}

{
    // Clamp incoming rates before integration, and cap stored rates after
    // external impulses have already contributed to the displacement.
    const world = await createSystem(module);
    const id = world.addBody({ mass: 2 });
    world.setSpeedLimits(id, { linear: 1, angular: 2 });
    world.setVelocity(id, [5, 0, 0]);
    world.setAngularVelocity(id, [0, 0, 8]);
    world.applyForce(id, [8, 0, 0]);
    world.applyTorque(id, [0, 0, 4]);
    const pending = world.checkpoint();
    assert.throws(() => world.step(-1), RangeError);
    assert.deepEqual(world.checkpoint(), pending);
    world.step(0.25);
    const state = world.state(id);
    near(state.position, [0.5, 0, 0]);
    near(state.orientation, [Math.cos(0.375), 0, 0, Math.sin(0.375)]);
    near(state.velocity, [1, 0, 0]);
    near(state.angularVelocity, [0, 0, 2]);
}

for (const create of [createSystem, createShaftCoupledSystem]) {
    const sim = await create(module);
    sim.train?.addShaft({ inertia: 1 });
    const world = sim.world ?? sim;
    const a = world.addBody(), b = world.addBody();
    for (const id of [a, b]) {
        world.setInertia(id, [2, 3, 4]);
        world.setAngularVelocity(id, [1, 2, 3]);
        world.setVelocity(id, [0, 4, 0]);
    }
    world.setSpeedLimits(a, { enabled: false, angular: 0 });
    world.setSpeedLimits(b, { linear: 0.25 });
    world.setUseGyroTorque(b, false);
    const copy = await create(module);
    copy.restore(sim.checkpoint());
    const restored = copy.world ?? copy;
    assert.deepEqual(restored.speedLimits(a), { ...defaults, angular: 0 });
    assert.deepEqual(restored.speedLimits(b), { ...defaults, enabled: true, linear: 0.25 });
    assert.equal(restored.usesGyroTorque(a), true);
    assert.equal(restored.usesGyroTorque(b), false);
    for (let step = 0; step < 5; step++) {
        sim.step(0.01);
        copy.step(0.01);
        if (step === 0) {
            // -I^-1 (w x Iw) = [-3, 2, -0.5] for body a.
            near(world.state(a).angularVelocity, [0.97, 2.02, 2.995]);
            near(world.state(a).velocity, [0, 4, 0]);
            near(world.state(b).angularVelocity, [1, 2, 3]);
            near(world.state(b).velocity, [0, 0.25, 0]);
        }
        assert.deepEqual(copy.checkpoint(), sim.checkpoint());
    }
}

{
    const world = await createSystem(module);
    const id = world.addBody();
    world.setSpeedLimits(id, { linear: 2 ** -149, angular: 1 });
    world.setVelocity(id, [3, 0, 0]);
    assert.equal(world.speedLimits(id).linear, 2 ** -149);
    const saved = world.checkpoint();
    for (const options of [null, [], true, "1", { enabled: 0 }, { enabled: null }, { speed: 1 }]) {
        assert.throws(() => world.setSpeedLimits(id, options), RangeError);
    }
    for (const value of [-1, -Number.MIN_VALUE, Number.MIN_VALUE, Number.MAX_VALUE, NaN, Infinity, "1", false, null]) {
        assert.throws(() => world.setSpeedLimits(id, { linear: value }), RangeError);
        assert.throws(() => world.setSpeedLimits(id, { enabled: false, angular: value }), RangeError);
    }
    for (const value of [0, 1, null, undefined, "true"]) {
        assert.throws(() => world.setUseGyroTorque(id, value), RangeError);
    }
    for (const bad of [-1, 1, 0.5, "0", 2 ** 32]) {
        assert.throws(() => world.setSpeedLimits(bad), RangeError);
        assert.throws(() => world.speedLimits(bad), RangeError);
        assert.throws(() => world.clampSpeed(bad), RangeError);
        assert.throws(() => world.setUseGyroTorque(bad, false), RangeError);
        assert.throws(() => world.usesGyroTorque(bad), RangeError);
    }
    assert.deepEqual(world.checkpoint(), saved);
}

// Invalid flags and missing bodies are also rejected at the raw Wasm boundary.
{
    const { exports: wasm } = await WebAssembly.instantiate(module);
    const id = wasm.add_body(1, 0, 0, 0, false, 0);
    assert.equal(wasm.uses_gyro_torque(id + 1), -1);
    assert.equal(wasm.speed_limits(id + 1), 0);
    assert.equal(wasm.clamp_speed(id + 1), 0);
    for (const flag of [-1, 2, 256]) {
        assert.equal(wasm.set_speed_limits(id, flag, 1, 1), 0);
        assert.equal(wasm.set_use_gyro_torque(id, flag), 0);
    }
    assert.equal(wasm.uses_gyro_torque(id), 1);
    assert.equal(wasm.speed_limits(id), 3);
    const values = new Float64Array(wasm.memory.buffer, wasm.output_buffer() >>> 0, 3);
    assert.deepEqual([...values], [0, defaults.linear, defaults.angular]);
}

// Compare the ChSystemNSC rebound with the incoming speed capped at 2 m/s.
// For a 2 kg ball and restitution 0.5, the impulse must be 6 N s.
for (const axis of [0, 1, 2]) for (const reversed of [false, true]) {
    const world = await createSystem(module);
    world.reset([0, 0, 0]);
    world.setNsc({ friction: 0, restitution: 0.5, recovery: 0 });
    world.setJointSolver("bb-contact");
    const along = value => [0, 1, 2].map(i => i === axis ? value : 0);
    const floor = () => world.addBody({ fixed: true, position: along(-0.125),
        box: [0, 1, 2].map(i => i === axis ? 0.25 : 4) });
    if (!reversed) floor();
    const ball = world.addBody({ mass: 2, radius: 0.5, position: along(0.499) });
    if (reversed) floor();
    world.setVelocity(ball, along(-10));
    world.setSpeedLimits(ball, { linear: 2 });
    world.step(0.001);
    assert.ok(Math.abs(world.state(ball).velocity[axis] - 1) < 1e-9);
    assert.ok(Math.abs(world.contactLoad(ball).force[axis] * 0.001 - 6) < 1e-9);
}

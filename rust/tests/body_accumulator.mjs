// ChBodyFrame persists a world force and body-local torque in each load slot.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem, createShaftCoupledSystem } from "../web/chrono.mjs";

const bytes = await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm");
const module = await WebAssembly.compile(bytes);
const zero = [0, 0, 0], empty = { force: zero, torque: zero };
function near(actual, expected) {
    assert.equal(actual.length, expected.length);
    actual.forEach((x, i) => assert.ok(Math.abs(x - expected[i]) < 1e-12, x + " != " + expected[i]));
}

{
    const world = await createSystem(module);
    const body = world.addBody({ mass: 2, position: [10, -3, 5] });
    world.setOrientation(body, [Math.SQRT1_2, 0, 0, Math.SQRT1_2]);
    assert.equal(world.accumulatorCount(body), 0);
    const slot = world.addAccumulator(body);
    assert.equal(slot, 0);
    assert.deepEqual(world.accumulator(body, slot), empty);
    // Local +Y maps to world -X. Both force arms give a local -X moment.
    world.accumulateForce(body, slot, new Float32Array([0, 4, 0]), [0, 0, 2], true);
    world.accumulateForce(body, slot, [0, 0, 3], [11, -3, 5]);
    const forces = world.accumulator(body, slot);
    near(forces.force, [-4, 0, 3]);
    near(forces.torque, [-11, 0, 0]);
    world.accumulateTorque(body, slot, [1, 2, 3], true);
    world.accumulateTorque(body, slot, [4, 5, 6]);
    near(forces.torque, [-11, 0, 0]);
    const load = world.accumulator(body, slot);
    near(load.force, [-4, 0, 3]);
    near(load.torque, [-5, -2, 9]);
    // Conversion happens once. A later change of orientation carries the
    // stored moment with the body and leaves the force fixed in world axes.
    world.setOrientation(body, [1, 0, 0, 0]);
    world.applyForce(body, [1, 2, 3]);
    world.applyTorque(body, [4, 5, 6]);
    world.clearLoads(body);
    world.step(0.25);
    near(world.state(body).velocity, [-0.5, 0, 0.375]);
    near(world.state(body).angularVelocity, [-1.25, -0.5, 2.25]);
    assert.deepEqual(world.accumulator(body, slot), load);
}

for (const create of [createSystem, createShaftCoupledSystem]) {
    const sim = await create(module);
    sim.train?.addShaft({ inertia: 1 });
    const world = sim.world ?? sim;
    const a = world.addBody({ mass: 2 }), b = world.addBody({ fixed: true });
    const first = world.addAccumulator(a), second = world.addAccumulator(a);
    assert.equal(world.addAccumulator(b), first);
    world.accumulateForce(a, first, [4, 0, 0], [0, 1, 0]);
    world.accumulateForce(a, second, [0, 0, 2], zero);
    world.accumulateTorque(a, second, [0, 0, 1]);
    world.applyForce(a, [0, 0, -2]);
    world.applyTorque(a, [0, 0, 2]);
    sim.step(0.125);
    near(world.state(a).velocity, [0.25, 0, 0]);
    near(world.state(a).angularVelocity, [0, 0, -0.125]);
    sim.step(0.125);
    near(world.state(a).velocity, [0.5, 0, 0.125]);
    near(world.state(a).angularVelocity, [0, 0, -0.5]);
    world.emptyAccumulator(a, first);
    const saved = sim.checkpoint();
    const copy = await create(module);
    copy.restore(saved);
    const restored = copy.world ?? copy;
    assert.equal(restored.accumulatorCount(a), 2);
    assert.equal(restored.accumulatorCount(b), 1);
    assert.deepEqual(restored.accumulator(a, first), empty);
    assert.deepEqual(restored.accumulator(b, first), empty);
    assert.deepEqual(restored.accumulator(a, second), { force: [0, 0, 2], torque: [0, 0, 1] });
    for (let i = 0; i < 5; i++) {
        sim.step(0.125);
        copy.step(0.125);
        assert.deepEqual(copy.checkpoint(), sim.checkpoint());
    }
    near(restored.state(a).velocity, [0.5, 0, 0.75]);
    near(restored.state(a).angularVelocity, [0, 0, 0.125]);
    assert.equal(restored.addAccumulator(a), 2);
    restored.accumulateTorque(a, first, [1, 0, 0], true);
    assert.deepEqual(restored.accumulator(a, first).torque, [1, 0, 0]);
}

{
    const world = await createSystem(module);
    const id = world.addBody(), slot = world.addAccumulator(id);
    world.accumulateForce(id, slot, [Number.MAX_VALUE, 0, 0], zero);
    const pending = world.checkpoint();
    for (const bad of [-1, 1, 0.5, "0", 2 ** 32]) {
        assert.throws(() => world.addAccumulator(bad), RangeError);
        assert.throws(() => world.accumulatorCount(bad), RangeError);
        assert.throws(() => world.accumulator(id, bad), RangeError);
        assert.throws(() => world.emptyAccumulator(id, bad), RangeError);
        assert.throws(() => world.accumulateForce(id, bad, zero, zero), RangeError);
        assert.throws(() => world.accumulateTorque(id, bad, zero), RangeError);
    }
    for (const bad of [undefined, null, [], [1, 2], [1, 2, 3, 4], [Infinity, 0, 0], [1, NaN, 2], [1, "0", 3]]) {
        assert.throws(() => world.accumulateForce(id, slot, bad, zero), RangeError);
        assert.throws(() => world.accumulateForce(id, slot, zero, bad), RangeError);
        assert.throws(() => world.accumulateTorque(id, slot, bad), RangeError);
    }
    for (const bad of [0, 1, "true", null]) {
        assert.throws(() => world.accumulateForce(id, slot, zero, zero, bad), RangeError);
        assert.throws(() => world.accumulateTorque(id, slot, zero, bad), RangeError);
    }
    assert.throws(() => world.accumulateForce(id, slot, [Number.MAX_VALUE, 0, 0], zero), RangeError);
    assert.throws(() => world.accumulateForce(id, slot, [0, 2, 0], [Number.MAX_VALUE, 0, 0]), RangeError);
    assert.throws(() => world.step(2), RangeError);
    assert.deepEqual(world.checkpoint(), pending);
    world.emptyAccumulator(id, slot);
    world.step(2);
    near(world.state(id).velocity, zero);
}

// World-space marker frames for ChLinkLockRevolute.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem, createShaftCoupledSystem } from "../web/chrono.mjs";

const bytes = await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm");
const module = await WebAssembly.compile(bytes);
const h = Math.SQRT1_2, zero = [0, 0, 0], zToY = [h, -h, 0, 0];
function near(actual, expected, tolerance = 1e-8) {
    assert.equal(actual.length, expected.length);
    actual.forEach((x, i) => assert.ok(Math.abs(x - expected[i]) <= tolerance, x + " != " + expected[i]));
}

for (const create of [createSystem, createShaftCoupledSystem]) {
    const sim = await create(module);
    sim.train?.addShaft({ inertia: 1 });
    const world = sim.world ?? sim;
    const point = [2, 3, 4];
    const ground = world.addBody({ fixed: true }), b = world.addBody({ position: point });
    world.setOrientation(ground, [h, 0, 0, h]);
    world.setOrientation(b, [h, 0, h, 0]);
    // Quaternion [20,9,12,0] / 25 turns +Z into [0.768,-0.576,0.28].
    // A body with unit inertia retains only its spin about the marker axis.
    const axis = [0.768, -0.576, 0.28];
    const marker = new Float64Array([20, 9, 12, 0]);
    assert.equal(world.addLockRevolute(ground, b, point, marker), 0);
    world.setAngularVelocity(b, [1, 2, 3]);
    const copy = await create(module);
    copy.restore(sim.checkpoint());
    for (let i = 0; i < 10; ++i) {
        sim.step(0.01);
        copy.step(0.01);
        assert.deepEqual(sim.checkpoint(), copy.checkpoint());
        near(world.state(b).position, point);
        near(world.state(b).angularVelocity, axis.map(n => n * 0.456));
    }
}

// Rotate the second marker away from the pin after assembly. For a 90° turn
// about +Y its arm is now +Z. The rotating basis adds the marker separation
// to the lever arm. Reversing the bodies makes marker B stationary.
// The offset asks for more than the default recovery clamp of 0.6 m/s: lift the
// clamp to check the Jacobian against the whole C/dt.
for (const mode of ["direct", "lock", "reversed"]) {
    const world = await createSystem(module);
    world.setMaxPenetrationRecoverySpeed(1e9);
    const ground = world.addBody({ fixed: true }), b = world.addBody({ position: [1, 0, 0] });
    if (mode === "direct") world.addRevolute(ground, b, zero, [0, 1, 0]);
    else if (mode === "lock") world.addLockRevolute(ground, b, zero, zToY);
    else world.addLockRevolute(b, ground, zero, zToY);
    world.setOrientation(b, [h, 0, h, 0]);
    world.step(0.25);
    near(world.state(b).angularVelocity, [0, -2, 0]);
    near(world.state(b).velocity, mode === "lock" ? [-4, 0, -2] : [-2, 0, -4]);
}

{
    // A 60° tilt excites the E1 quaternion constraint. Its linearized
    // correction about X is -2 tan(30°) / dt, without the recovery clamp.
    const world = await createSystem(module);
    world.setMaxPenetrationRecoverySpeed(1e9);
    const ground = world.addBody({ fixed: true }), b = world.addBody();
    world.addLockRevolute(ground, b, zero, [1, 0, 0, 0]);
    world.setOrientation(b, [Math.sqrt(3) / 2, 0.5, 0, 0]);
    world.step(0.25);
    near(world.state(b).angularVelocity, [-8 / Math.sqrt(3), 0, 0]);
}

// The two equivalent pendulums from utest_MCORE_bodyauxref.cpp have pivots
// two metres apart. One is placed via its COM, the other via its reference.
for (const solver of ["psor", "bb"]) {
    const w = await createSystem(module, [0, 0, -9.81]);
    w.setNsc();
    w.setJointSolver(solver);
    const ground = w.addBody({ fixed: true });
    const a = w.addBody({ position: [1, 1, 0] }), b = w.addBody();
    for (const id of [a, b]) w.setInertia(id, [0.2, 1, 1]);
    w.setComToReference(b, { position: [1, 0, 0] });
    w.setReferenceToWorld(b, { position: [0, -1, 0] });
    assert.equal(w.addLockRevolute(ground, a, [0, 1, 0], zToY), 0);
    assert.equal(w.addLockRevolute(ground, b, [0, -1, 0], zToY), 1);
    const copy = await createSystem(module);
    for (let step = 1; step <= 5000; ++step) {
        w.step(0.001);
        if (step === 2500) copy.restore(w.checkpoint());
        if (step > 2500) copy.step(0.001);
        const plain = w.movingFrame(a), offset = w.movingFrame(b);
        offset.position[1] += 2;
        for (const field of ["position", "orientation", "velocity", "angularVelocity"]) {
            near(plain[field], offset[field], 1e-6);
        }
        near(plain.acceleration, offset.acceleration, 1e-5);
        near(plain.angularAcceleration, offset.angularAcceleration, 1e-5);
    }
    assert.deepEqual(copy.checkpoint(), w.checkpoint());
    near(w.referenceFrame(b).position, [0, -1, 0], 1e-6);
    // ChSystemNSC with ChLinkLockRevolute and the corresponding solver.
    near(w.state(b).angularVelocity, [0, 0.112596629, 0], 1e-6);
}

{
    const w = await createSystem(module);
    const a = w.addBody({ fixed: true }), b = w.addBody(), c = w.addBody({ fixed: true });
    const saved = w.checkpoint();
    for (const bad of [undefined, null, [], [1, 2, 3], [1, 2, 3, 4, 5], [1, 0, 0, NaN],
        [0, 0, 0, 0], [Number.MIN_VALUE, 0, 0, 0], [Number.MAX_VALUE, Number.MAX_VALUE, 0, 0]]) {
        assert.throws(() => w.addLockRevolute(a, b, zero, bad), RangeError);
    }
    for (const bad of [undefined, null, [1, 2], [1, 2, Infinity], [1, 2, "3"]]) {
        assert.throws(() => w.addLockRevolute(a, b, bad, zToY), RangeError);
    }
    for (const [i, j] of [[a, c], [b, b], [-1, b], [b, 3], [2 ** 32, b], [a, 0.5]]) {
        assert.throws(() => w.addLockRevolute(i, j, zero, zToY), RangeError);
    }
    assert.deepEqual(w.checkpoint(), saved);
    assert.equal(w.addLockRevolute(a, b, zero, zToY), 0);
}

// Translational and rotational acceleration, including relative point motion.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem, createShaftCoupledSystem } from "../web/chrono.mjs";

const bytes = await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm");
const module = await WebAssembly.compile(bytes);
const zero = [0, 0, 0];
function near(actual, expected) {
    assert.equal(actual.length, expected.length);
    actual.forEach((x, i) => assert.ok(Math.abs(x - expected[i]) < 1e-10, x + " != " + expected[i]));
}

{
    const world = await createSystem(module);
    const b = world.addBody({ position: [10, 20, 30] });
    world.setOrientation(b, [Math.SQRT1_2, 0, 0, Math.SQRT1_2]);
    world.setVelocity(b, [3, 4, 5]);
    world.setAngularVelocity(b, [0, 0, 2]);
    const state = world.state(b);
    assert.deepEqual(Object.keys(state), ["position", "velocity", "orientation", "angularVelocity"]);
    const initial = world.checkpoint();
    assert.deepEqual(world.acceleration(b), zero);
    assert.deepEqual(world.angularAcceleration(b), zero);
    world.setAcceleration(b, new Float64Array([6, 7, 8]));
    world.setAngularAcceleration(b, [1, 0, 3]);
    world.acceleration(b)[0] = 99;
    assert.deepEqual(world.acceleration(b), [6, 7, 8]);
    assert.deepEqual(world.angularAcceleration(b), [1, 0, 3]);
    assert.deepEqual(world.state(b), state);

    // The local point has a world offset of [-1, 2, 3]. The tangential
    // and centripetal acceleration terms are [-6, -6, 2] and [4, -8, 0].
    const p = [2, 1, 3], P = [9, 22, 33];
    near(world.pointVelocity(b, p), [-1, 2, 5]);
    near(world.velocityAt(b, P), [-1, 2, 5]);
    near(world.pointAcceleration(b, p), [4, -7, 10]);
    near(world.accelerationAt(b, P), [4, -7, 10]);

    // Relative velocity [-2, 3, 1] in world axes contributes [-12, -8, 0]
    // from Coriolis acceleration, alongside relative acceleration [-1, 4, -1].
    const v = [3, 2, 1], V = [-3, 5, 6], a = [4, 1, -1], A = [-9, -11, 9];
    near(world.velocityToWorld(b, p, v), V);
    near(world.velocityToLocal(b, P, V), v);
    near(world.accelerationToWorld(b, p, v, a), A);
    near(world.accelerationToLocal(b, P, V, A), a);

    // The IMU reports in the frame yawed +90 degrees about Z.
    near(world.imu(b).accelerometer, [7, -6, 8]);
    near(world.imu(b).gyroscope, [0, 0, 2]);
    near(world.imu(b, undefined, undefined, p).accelerometer, [-7, -4, 10]);
    near(world.imu(b, zero, undefined, p).accelerometer, [-14, 2, 2]);
    near(world.imu(b, undefined, zero, p).accelerometer, [-1, -10, 8]);
    near(world.imu(b, zero, zero, p).accelerometer, [-8, -4, 0]);
    const saved = world.checkpoint();
    world.setAcceleration(b, zero);
    world.setAngularAcceleration(b, zero);
    assert.deepEqual(world.checkpoint(), initial);
    world.restore(saved);
    near(world.accelerationToWorld(b, p, v, a), A);
}

for (const create of [createSystem, createShaftCoupledSystem]) {
    const sim = await create(module, [0, 0, -10]);
    sim.train?.addShaft({ inertia: 1 });
    const world = sim.world ?? sim;
    const b = world.addBody({ mass: 2 }), fixed = world.addBody({ fixed: true });
    world.setAcceleration(fixed, [3, 2, 1]);
    world.setAngularAcceleration(fixed, [1, 2, 3]);
    world.setSpeedLimits(b, { linear: 1, angular: 1 });
    world.setAngularVelocity(b, [1, 0, 0]);
    world.applyForce(b, [6, 0, 0]);
    world.applyTorque(b, [0, 1, 0]);
    sim.step(0.125);
    // Rate differences precede the outgoing clamp. Angular acceleration
    // is scattered in the updated body's principal axes.
    near(world.acceleration(b), [3, 0, -10]);
    near(world.angularAcceleration(b), world.directionToWorld(b, [0, 1, 0]));
    near([Math.hypot(...world.state(b).velocity), Math.hypot(...world.state(b).angularVelocity)], [1, 1]);
    assert.deepEqual(world.imu(b), world.imu(b, world.acceleration(b), world.angularAcceleration(b)));
    // An inactive body keeps its stored acceleration (ChAssembly::IntStateScatterAcceleration, core-inactive-body).
    near(world.acceleration(fixed), [3, 2, 1]);
    near(world.angularAcceleration(fixed), [1, 2, 3]);
    const saved = sim.checkpoint();
    assert.throws(() => sim.step(-1), RangeError);
    assert.deepEqual(sim.checkpoint(), saved);
    const copy = await create(module);
    copy.restore(saved);
    const restored = copy.world ?? copy;
    assert.deepEqual(restored.acceleration(b), world.acceleration(b));
    assert.deepEqual(restored.angularAcceleration(b), world.angularAcceleration(b));
    sim.step(0.125);
    copy.step(0.125);
    near(restored.acceleration(b), [0, 0, -10]);
    near(restored.angularAcceleration(b), zero);
    assert.deepEqual(copy.checkpoint(), sim.checkpoint());
}

{
    const world = await createSystem(module);
    const b = world.addBody();
    world.setAcceleration(b, [1, 2, 3]);
    world.setAngularVelocity(b, [0, 0, 2]);
    const before = world.checkpoint();
    for (const [method, n] of [
        ["acceleration", 0], ["angularAcceleration", 0], ["setAcceleration", 1], ["setAngularAcceleration", 1],
        ["pointVelocity", 1], ["pointAcceleration", 1], ["accelerationAt", 1],
        ["velocityToWorld", 2], ["velocityToLocal", 2], ["accelerationToWorld", 3], ["accelerationToLocal", 3],
    ]) {
        const args = Array(n).fill(zero);
        for (const id of [-1, 1, 0.5, "0", 2 ** 32]) {
            assert.throws(() => world[method](id, ...args), RangeError);
        }
        for (let i = 0; i < n; ++i) {
            for (const bad of [undefined, null, [], [0, 1], [0, 1, 2, 3], [NaN, 0, 0], [0, Infinity, 0], [1, "2", 3]]) {
                const inputs = args.slice();
                inputs[i] = bad;
                assert.throws(() => world[method](b, ...inputs), RangeError);
            }
        }
    }
    const huge = [Number.MAX_VALUE, 0, 0];
    assert.throws(() => world.pointVelocity(b, huge), RangeError);
    assert.throws(() => world.accelerationToWorld(b, zero, huge, zero), RangeError);
    assert.throws(() => world.imu(b, null), RangeError);
    assert.deepEqual(world.checkpoint(), before);
}

// Moving-frame composition and relative motion over the rigid Wasm API.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem, createShaftCoupledSystem } from "../web/chrono.mjs";

const bytes = await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm");
const module = await WebAssembly.compile(bytes);
const h = Math.SQRT1_2, zero = [0, 0, 0];
const identity = {
    position: zero, orientation: [1, 0, 0, 0], velocity: zero, angularVelocity: zero,
    acceleration: zero, angularAcceleration: zero,
};
const parent = {
    position: [10, 20, 30], orientation: [h, 0, 0, h],
    velocity: [3, 4, 5], angularVelocity: [0, 0, 2],
    acceleration: [6, 7, 8], angularAcceleration: [1, 0, 3],
};
const local = {
    position: [2, 1, 3], orientation: [h, h, 0, 0],
    velocity: [3, 2, 1], angularVelocity: [1, 2, 3],
    acceleration: [4, 1, -1], angularAcceleration: [2, -3, 1],
};
// The parent rotates about +Z. Transport of the child's angular velocity
// contributes [0, 0, 2] x [-2, 1, 3] = [-2, -4, 0] to its angular acceleration.
const child = {
    position: [9, 22, 33], orientation: [0.5, 0.5, 0.5, 0.5],
    velocity: [-3, 5, 6], angularVelocity: [-2, 1, 5],
    acceleration: [-9, -11, 9], angularAcceleration: [2, -2, 4],
};

function add(world, frame) {
    const body = world.addBody({ position: frame.position });
    world.setOrientation(body, frame.orientation);
    world.setVelocity(body, frame.velocity);
    world.setAngularVelocity(body, frame.angularVelocity);
    world.setAcceleration(body, frame.acceleration);
    world.setAngularAcceleration(body, frame.angularAcceleration);
    return body;
}

function near(frame, expected) {
    for (const [field, values] of Object.entries(expected)) {
        assert.equal(frame[field].length, values.length);
        values.forEach((v, j) => assert.ok(Math.abs(frame[field][j] - v) < 1e-10,
            field + "[" + j + "] " + frame[field][j] + " != " + v));
    }
}

for (const create of [createSystem, createShaftCoupledSystem]) {
    const sim = await create(module);
    sim.train?.addShaft({ inertia: 1 });
    const world = sim.world ?? sim;
    const a = add(world, parent), b = add(world, child);
    const saved = sim.checkpoint();
    near(world.movingFrame(a), parent);
    near(world.frameToWorld(a, local), child);
    near(world.frameToLocal(a, child), local);
    near(world.relativeFrame(a, b), local);
    near(world.relativeFrame(b, a), world.frameToLocal(b, parent));
    near(world.relativeFrame(b, b), identity);
    near(world.frameToWorld(a, {}), parent);
    near(world.frameToWorld(a, world.frameToLocal(a, {})), identity);
    near(world.frameToWorld(a, { ...local, orientation: new Float32Array([2, 2, 0, 0]) }), child);
    const position = new Float64Array(local.position);
    const attachment = {
        ...parent, position: child.position,
        velocity: world.pointVelocity(a, position), acceleration: world.pointAcceleration(a, position),
    };
    near(world.frameToWorld(a, { position }), attachment);
    const mounted = world.frameToWorld(a, { position, rotation: local.orientation });
    near(mounted, { ...attachment, orientation: child.orientation });
    assert.equal("rotation" in mounted, false);
    near(world.frameToLocal(a, { position: child.position, rotation: child.orientation }),
        world.frameToLocal(a, { position: child.position, orientation: child.orientation }));
    const snapshot = world.movingFrame(a);
    snapshot.velocity.fill(0);
    near(world.movingFrame(a), parent);
    assert.deepEqual(sim.checkpoint(), saved);
    const atStart = world.relativeFrame(a, b);
    sim.step(0.01);
    near(atStart, local);
    near(world.frameToWorld(a, world.relativeFrame(a, b)), world.movingFrame(b));
    sim.restore(saved);
    near(world.relativeFrame(a, b), local);
}

{
    const world = await createSystem(module);
    const a = add(world, parent);
    const saved = world.checkpoint();
    for (const bad of [-1, 1, "0", 0.5, 2 ** 32]) {
        assert.throws(() => world.movingFrame(bad), RangeError);
        assert.throws(() => world.frameToWorld(bad, {}), RangeError);
        assert.throws(() => world.frameToLocal(bad, {}), RangeError);
        assert.throws(() => world.relativeFrame(a, bad), RangeError);
        assert.throws(() => world.relativeFrame(bad, a), RangeError);
    }
    const invalid = [undefined, null, 0, [], "frame", { orientation: identity.orientation, rotation: identity.orientation },
        { rotation: [1, 2, 3] }, { rotation: null }, { rotationalVelocity: zero },
        { orientation: [0, 0, 0, 0] }, { orientation: [Number.MIN_VALUE, 0, 0, 0] },
        { orientation: [Number.MAX_VALUE, Number.MAX_VALUE, 0, 0] }];
    for (const [field, values] of Object.entries(identity)) {
        const malformed = [NaN, Infinity, "1"].map(x => values.map(() => x));
        for (const bad of [null, [], values.slice(1), [...values, 0], ...malformed]) {
            invalid.push({ [field]: bad });
        }
    }
    for (const bad of invalid) {
        assert.throws(() => world.frameToWorld(a, bad), RangeError);
        assert.throws(() => world.frameToLocal(a, bad), RangeError);
    }
    const huge = { position: [Number.MAX_VALUE, 0, 0] };
    assert.throws(() => world.frameToWorld(a, huge), RangeError);
    assert.throws(() => world.frameToLocal(a, huge), RangeError);
    assert.deepEqual(world.checkpoint(), saved);
}

// Direct callers must supply exactly one finite frame with a nonzero rotation.
{
    const { exports: wasm } = await WebAssembly.instantiate(module);
    const id = wasm.add_body(1, 0, 0, 0, false, 0);
    assert.equal(wasm.moving_frame(id, 3, id + 1), 0);
    assert.equal(wasm.moving_frame(id, 4, 0), 0);
    for (const size of [18, 20]) {
        const start = wasm.mesh_values(size) >>> 0;
        const data = new Float64Array(wasm.memory.buffer, start, size);
        data[3] = 1;
        assert.equal(wasm.moving_frame(id, 1, 0), 0);
    }
    const start = wasm.mesh_values(19) >>> 0;
    const data = new Float64Array(wasm.memory.buffer, start, 19);
    assert.equal(wasm.moving_frame(id, 2, 0), 0);
    data[3] = 1;
    data[18] = NaN;
    assert.equal(wasm.moving_frame(id, 2, 0), 0);
    assert.equal(wasm.moving_frame(id, 0, 0), 19);
}

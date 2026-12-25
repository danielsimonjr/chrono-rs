// ChBodyAuxRef keeps a fixed attachment transform relative to the mass center.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem, createShaftCoupledSystem } from "../web/chrono.mjs";

const bytes = await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm");
const module = await WebAssembly.compile(bytes);
const h = Math.SQRT1_2, q = [h, 0, 0, h], inverse = [h, 0, 0, -h];
const identity = { position: [0, 0, 0], orientation: [1, 0, 0, 0] };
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
    const b = world.addBody({ position: [10, 20, 30] });
    world.setVelocity(b, [1, 2, 3]);
    world.setAngularVelocity(b, [0, 0, 2]);
    world.setAcceleration(b, [4, 5, 6]);
    world.setAngularAcceleration(b, [0, 0, 3]);
    const original = world.movingFrame(b);
    const initial = sim.checkpoint();
    assert.deepEqual(world.referenceToCom(b), identity);
    assert.deepEqual(world.referenceFrame(b), original);

    // Attaching an offset reference leaves the mass center and its motion alone.
    world.setReferenceToCom(b, { position: new Float64Array([2, 0, 0]), rotation: [2, 0, 0, 2] });
    assert.deepEqual(world.movingFrame(b), original);
    const reference = {
        position: [12, 20, 30], orientation: q, velocity: [1, 6, 3], angularVelocity: [0, 0, 2],
        acceleration: [-4, 11, 6], angularAcceleration: [0, 0, 3],
    };
    near(world.referenceFrame(b), reference);
    world.referenceToCom(b).position.fill(0);
    near(world.referenceToCom(b), { position: [2, 0, 0], orientation: q });
    world.setReferenceToCom(b, {});
    assert.deepEqual(sim.checkpoint(), initial);

    // Relocate the mass center one metre along the reference's negative Y
    // axis. The complete motion of the reference must be unchanged.
    world.setReferenceToCom(b, { position: [2, 0, 0], orientation: q });
    world.setComToReference(b, { position: [0, -1, 0], orientation: inverse });
    near(world.referenceFrame(b), reference);
    near(world.referenceToCom(b), { position: [-1, 0, 0], orientation: q });
    const relocated = {
        ...original, position: [13, 20, 30], velocity: [1, 8, 3], acceleration: [-8, 14, 6],
    };
    near(world.movingFrame(b), relocated);

    // Placing the reference in world coordinates preserves COM rates.
    world.setReferenceToWorld(b, { position: [4, 5, 6] });
    near(world.movingFrame(b), { ...relocated, position: [4, 4, 6], orientation: inverse });
    near(world.referenceFrame(b), {
        ...reference, position: [4, 5, 6], orientation: identity.orientation,
        velocity: [-1, 8, 3], acceleration: [-11, 10, 6],
    });
    const copy = await create(module);
    copy.restore(sim.checkpoint());
    const restored = copy.world ?? copy;
    assert.deepEqual(restored.referenceToCom(b), world.referenceToCom(b));
    assert.deepEqual(restored.referenceFrame(b), world.referenceFrame(b));
    for (let i = 0; i < 5; i++) {
        sim.step(0.01);
        copy.step(0.01);
        near(restored.referenceFrame(b), world.frameToWorld(b, world.referenceToCom(b)));
        assert.deepEqual(copy.checkpoint(), sim.checkpoint());
    }
}

{
    // The chassis installation pose locates the vehicle reference origin.
    const world = await createSystem(module);
    world.setSpringDamper();
    const path = new URL("../../data/vehicle/generic/chassis/Chassis.json", import.meta.url);
    const pose = { position: [3, -2, 7], rotation: q, speed: 3 };
    const { body, reference } = world.addChassis(await readFile(path, "utf8"), pose);
    near(world.referenceToCom(body), { position: reference.position, orientation: reference.rotation });
    near(world.referenceFrame(body), { position: pose.position, orientation: q, velocity: [0, 3, 0] });
    world.setAngularVelocity(body, [1, 2, 3]);
    near(world.referenceFrame(body), world.frameToWorld(body, reference));
}

{
    // Collision follows the reference. The moment arm is measured from the COM.
    const world = await createSystem(module);
    world.setSpringDamper();
    world.addBody({ fixed: true, radius: 0.5 });
    const b = world.addBody({ mass: 2, radius: 0.5, position: [-2, 0, 0.875] });
    assert.deepEqual(world.contacts(), []);
    world.setReferenceToCom(b, { position: [2, 0, 0] });
    const hits = world.contacts();
    assert.equal(hits.length, 1);
    assert.equal(hits[0].depth, -0.125);
    world.step(0.0001);
    const load = world.contactLoad(b);
    assert.ok(load.force[2] > 0);
    near(load, { torque: [0, -2 * load.force[2], 0] });
}

{
    const world = await createSystem(module);
    world.setSpringDamper();
    const b = world.addBody();
    world.setAngularVelocity(b, [0, 0, 2]);
    world.setReferenceToCom(b, { position: [1, 0, 0] });
    const saved = world.checkpoint();
    const setters = ["setReferenceToCom", "setComToReference", "setReferenceToWorld"];
    for (const id of [-1, 1, 0.5, "0", 2 ** 32]) {
        assert.throws(() => world.referenceToCom(id), RangeError);
        assert.throws(() => world.referenceFrame(id), RangeError);
        for (const name of setters) assert.throws(() => world[name](id, {}), RangeError);
    }
    for (const bad of [undefined, null, [], "frame", { rotation: q, orientation: q },
        { position: [0, 0] }, { position: [0, 1, NaN] }, { rotation: [0, 0, 0, 0] },
        { orientation: [1, 0, 0, Infinity] }, { orientation: [Number.MIN_VALUE, 0, 0, 0] },
        { velocity: [1, 2, 3] }, { unexpected: true }]) {
        for (const name of setters) assert.throws(() => world[name](b, bad), RangeError);
    }
    const huge = { position: [Number.MAX_VALUE, 0, 0] };
    assert.throws(() => world.setReferenceToCom(b, huge), RangeError);
    assert.throws(() => world.setComToReference(b, huge), RangeError);
    assert.deepEqual(world.checkpoint(), saved);
}

{
    const { exports: wasm } = await WebAssembly.instantiate(module);
    const id = wasm.add_body(1, 0, 0, 0, false, 0);
    assert.equal(wasm.body_reference(id, 0), 7);
    assert.equal(wasm.body_reference(id, 1), 19);
    // Kind 2 is GetFrameCOMToRef; the first kind past the last one is refused.
    assert.equal(wasm.body_reference(id, 2), 7);
    assert.equal(wasm.body_reference(id, 3), 0);
    assert.equal(wasm.body_reference(id + 1, 0), 0);
    assert.equal(wasm.set_body_reference(id, 3, 1, 2, 3, 1, 0, 0, 0), 0);
    for (const kind of [0, 1, 2]) {
        assert.equal(wasm.set_body_reference(id, kind, 1, 2, 3, 0, 0, 0, 0), 0);
        assert.equal(wasm.set_body_reference(id, kind, NaN, 2, 3, 1, 0, 0, 0), 0);
    }
}

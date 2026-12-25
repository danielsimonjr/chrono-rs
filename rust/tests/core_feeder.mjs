// Replays rust/tests/core-feeder.csv (src/tests/rust/core-feeder.sh) through Wasm with the tolerance of
// core_feeder.rs: a sphere on a fixed floor that is the object of a ChFeeder, in a ChSystemNSC, then the getters and
// rejections of addFeeder, configureFeeder and feederState.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const tolerance = 1e-11;
const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("core-feeder.csv", import.meta.url), "utf8");
const table = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(table.length, 2400);
const dt = 1e-3, rest = 0.5 - 1 / 2048;
// The compiled material holds friction 0.4f, at which the sliding rows saturate.
const friction = Math.fround(0.4);
// Start height and vertical speed, linear and angular speed of the vibration of each scene.
const scenes = [[rest, 0, [0.3, 0.1, 0.05], [0, 0, 0.5]], [0.505, -0.5, [0.3, 0.1, 0.05], [0, 0, 0.5]],
    [rest, 0, [0.3, 0, -0.05], [0, 0, -0.25]], [rest, 0, [0, 0, 0], [0, 0, 0]],
    // The witness points stay 0.005 m apart; `true` adds the sphere first and makes it the feeder object.
    [0.505, -0.5, [0.3, 0.1, 0.05], [0.4, -0.3, 0.5]], [0.505, -0.5, [0.3, 0.1, 0.05], [0.4, -0.3, 0.5], true],
    // The normal part of the screw speed is exactly zero.
    [rest, 0, [0.3, 0.1, 0], [0, 0, 0.5]], [rest, 0, [0.3, 0.1, 0], [0, 0, 0.5], true]];
const frame = { position: [0.5, -0.2, 0.1], rotation: [Math.cos(0.15), 0, 0, Math.sin(0.15)] };

async function scene([z, vz, velocity, angularVelocity, sphereFirst = false]) {
    const world = await createSystem(module, [0, 0, -9.81]);
    world.setJointSolver("chrono-psor");
    world.setMeshContactMode("auto");
    world.setNsc({ friction: 0.4, bounceThreshold: 0.15 });
    let floor, sphere;
    const addFloor = () => {
        floor = world.addBody({ mass: 1, position: [0, 0, -0.5], fixed: true, box: [8, 8, 1] });
        world.setMaterial(floor, { friction });
        world.setCollisionEnvelope(floor, 0.01);
        world.setMeshBoxMargin(floor, 0);
    };
    if (!sphereFirst) addFloor();
    sphere = world.addBody({ mass: 1, position: [0, 0, z], radius: 0.5, inertia: [0.1, 0.1, 0.1] });
    world.setMaterial(sphere, { friction });
    world.setCollisionEnvelope(sphere, 0.01);
    world.setVelocity(sphere, [0, 0, vz]);
    if (sphereFirst) addFloor();
    const feeder = world.addFeeder(sphereFirst ? sphere : floor);
    world.configureFeeder(feeder, { vibration: { frame, velocity, angularVelocity }, compiledQuirks: true });
    return { world, sphere, feeder, floor };
}

for (const [id, settings] of scenes.entries()) {
    const { world, sphere } = await scene(settings);
    const rows = table.filter(r => r[0] === id);
    assert.equal(rows.length, 300);
    let worst = 0;
    for (const [step, row] of rows.entries()) {
        world.step(dt);
        assert.deepEqual(row.slice(0, 2), [id, step]);
        const { position, orientation, velocity, angularVelocity } = world.state(sphere);
        [...position, ...orientation, ...velocity, ...angularVelocity].forEach((value, k) => {
            worst = Math.max(worst, Math.abs(value - row[2 + k]));
        });
    }
    console.log(`scene ${id}: largest error ${worst}`);
    assert.ok(worst <= tolerance, `scene ${id}: ${worst}`);
}

// Getters, and rejections that leave the feeder unchanged.
{
    const { world, feeder, floor, sphere } = await scene(scenes[0]);
    const state = world.feederState(feeder);
    assert.deepEqual(state, { object: floor, vibration: { frame, velocity: [0.3, 0.1, 0.05], angularVelocity: [0, 0, 0.5] },
        compiledQuirks: true, numCoordsPosLevel: 0, numCoordsVelLevel: 0, numConstraintsBilateral: 0 });
    const before = JSON.stringify(state);
    assert.throws(() => world.addFeeder(7));
    assert.throws(() => world.addFeeder(-1));
    assert.throws(() => world.addFeeder(0.5));
    assert.throws(() => world.configureFeeder(feeder, { object: 9 }));
    assert.throws(() => world.configureFeeder(feeder, { speed: 1 }));
    assert.throws(() => world.configureFeeder(feeder, { vibration: { frame: { position: [0, 0, 0], rotation: [2, 0, 0, 0] },
        velocity: [0, 0, 0], angularVelocity: [0, 0, 0] } }));
    assert.throws(() => world.configureFeeder(feeder, { vibration: { frame, velocity: [NaN, 0, 0], angularVelocity: [0, 0, 0] } }));
    assert.throws(() => world.configureFeeder(feeder, { vibration: { frame, velocity: [0, 0], angularVelocity: [0, 0, 0] } }));
    assert.throws(() => world.configureFeeder(feeder, { compiledQuirks: 1 }));
    assert.throws(() => world.configureFeeder(3, { compiledQuirks: false }));
    assert.throws(() => world.feederState(3));
    // One bad setting refuses all of them.
    const still = { frame, velocity: [0, 0, 0], angularVelocity: [0, 0, 0] };
    assert.throws(() => world.configureFeeder(feeder, { object: sphere, vibration: { ...still, velocity: [NaN, 0, 0] } }));
    assert.throws(() => world.configureFeeder(feeder, { object: sphere, vibration: still, compiledQuirks: 1 }));
    assert.throws(() => world.configureFeeder(feeder, { object: 9, vibration: still, compiledQuirks: false }));
    assert.throws(() => world.configureFeeder(feeder, null));
    assert.equal(JSON.stringify(world.feederState(feeder)), before);
    world.configureFeeder(feeder, { object: sphere, compiledQuirks: false });
    assert.equal(world.feederState(feeder).object, sphere);
    assert.equal(world.feederState(feeder).compiledQuirks, false);
}
// The raw exports: each malformed record is refused with the feeder unchanged, a system takes MAX_FEEDERS (1024)
// feeders and no more, and repeated calls keep the memory.
{
    const raw = (await WebAssembly.instantiate(module, {})).exports;
    assert.ok(raw.reset(0, 0, -9.81));
    assert.equal(raw.add_body(1, 0, 0, 0, true, 0.5), 0);
    const put = values => new Float64Array(raw.memory.buffer, raw.mesh_values(values.length) >>> 0, values.length).set(values);
    const get = id => {
        const n = raw.feeder_state(id);
        return n < 0 ? n : Array.from(new Float64Array(raw.memory.buffer, raw.output_buffer() >>> 0, n));
    };
    for (const object of [NaN, -1, 0.5, 1, 2 ** 32, Infinity]) assert.equal(raw.feeder_add(object), -1);
    for (let i = 0; i < 1024; i++) assert.equal(raw.feeder_add(0), i);
    assert.equal(raw.feeder_add(0), -1);
    const good = [0, 1, 2, 3, 0, 1, 0, 0, 0.1, 0.2, 0.3, 4, 5, 6, 1];
    put(good);
    assert.equal(raw.feeder_set(1023), 0);
    const before = get(1023);
    assert.deepEqual(before, [...good, 0, 0, 0]);
    const memory = raw.memory.buffer.byteLength;
    const bad = [good.slice(1), [...good, 0], [], ...good.map((_, i) => good.with(i, NaN)), good.with(0, 1), good.with(0, 0.5),
        good.with(5, 2), good.with(14, 2)];
    for (let round = 0; round < 200; round++) for (const values of bad) {
        put(values);
        assert.equal(raw.feeder_set(1023), -1);
    }
    put(good);
    for (const id of [1024, 0xffffffff]) assert.deepEqual([raw.feeder_set(id), get(id)], [-1, -1]);
    assert.deepEqual(get(1023), before);
    assert.equal(raw.memory.buffer.byteLength, memory);
}
console.log("core_feeder: ok");

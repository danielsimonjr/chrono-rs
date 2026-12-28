// A free shaft added through ChSystem drives the left front spindle of an HMMWV.
// Pass an exchange directory after the Wasm file for the native comparison in CI.
// cargo run --locked --example vehicle_train -- save target/train
// node rust/tests/vehicle_train.mjs dist-runtime/chrono_rs.wasm target/train
// cargo run --locked --example vehicle_train -- verify target/train
import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { join } from "node:path";
import { crc32 } from "node:zlib";
import { createShaftCoupledSystem, createShaftSystem, createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const dir = process.argv[3], dt = 1 / 1024;
const mixed = await createShaftCoupledSystem(module, [0, 0, -9.81]);
const other = await createShaftCoupledSystem(module);
const untouched = other.checkpoint();
const { world, train } = mixed;
world.setJointSolver("bb");
const car = mixed.addHmmwvReduced({ position: [0, 0, 2] });
const wheel = car.front.shafts[0];
const vehicle = world.shaftIds();
assert.ok(vehicle.includes(wheel));
const free = world.addShaft({ inertia: 0.7, torque: 21 });
assert.equal(free, vehicle.length);
world.setShaftName(free, "input");
const gear = world.addShaftGear(wheel, free, -2);
const spare = train.addShaft();
assert.equal(spare, free + 1);
world.removeShaft(spare);
assert.throws(() => train.state(spare), RangeError);
assert.throws(() => train.addGear(wheel, spare, 1), RangeError);
assert.throws(() => train.setTorque(spare, 1), RangeError);
assert.throws(() => world.removeShaft(wheel), RangeError);
assert.deepEqual(world.shaftIds(), [...vehicle, free]);

function state(scene) {
    const { train, world } = scene;
    const data = [];
    for (const shaft of [wheel, free]) {
        const { angle, speed } = world.systemShaft(shaft);
        assert.deepEqual(train.state(shaft), { angle, speed });
        data.push(angle, speed);
    }
    assert.equal(world.shaftReaction(gear), train.reaction(gear));
    return [...data, train.reaction(gear)];
}
function near(actual, expected) {
    assert.equal(actual.length, expected.length);
    actual.forEach((x, i) => assert.ok(Math.abs(x - expected[i]) < 1e-10 * Math.max(1, Math.abs(expected[i])),
        `field ${i}: ${x} vs ${expected[i]}`));
}
mixed.step(dt);
const first = state(mixed);
assert.equal(mixed.time, dt);
assert.ok(first[1] < 0 && first[3] > 0 && first[4] > 0);
near([first[3]], [-2 * first[1]]);
assert.deepEqual(other.checkpoint(), untouched);

// Checkpoint kinds 0 and 4 are interchangeable. The world also restores
// the mounted tires, removed index, name, shaft geometry and reaction.
const saved = mixed.checkpoint();
const rigid = await createSystem(module);
rigid.restore(saved);
assert.equal(rigid.searchShaft("input"), free);
assert.deepEqual(rigid.shaftIds(), world.shaftIds());
assert.deepEqual(rigid.checkpoint(), saved);
other.restore(rigid.checkpoint());
assert.deepEqual(state(other), first);
assert.throws(() => other.train.state(spare), RangeError);
assert.throws(() => other.restore(saved.slice(0, -1)), RangeError);
assert.deepEqual(other.checkpoint(), saved);

// Replace a shaft reference by a nonexistent ID and repair both checksums.
// This rejects the reference itself instead of just rejecting a damaged file.
const malformed = Buffer.from(saved);
const nested = malformed.indexOf("SHFA", 12) - 8;
assert.ok(nested > 12);
assert.equal(malformed.toString("ascii", nested, nested + 4), "CHRS");
const end = nested + malformed.readUInt32LE(nested - 4);
const firstLink = nested + 16 + 33 * malformed.readUInt32LE(nested + 12) + 4;
malformed.writeUInt32LE(spare + 1, firstLink + 1);
malformed.writeUInt32LE(crc32(malformed.subarray(nested, end - 4)), end - 4);
malformed.writeUInt32LE(crc32(malformed.subarray(0, -4)), malformed.length - 4);
assert.throws(() => other.restore(malformed), RangeError);
assert.deepEqual(other.checkpoint(), saved);

if (dir) {
    const load = name => readFile(join(dir, name));
    const expected = (await load("native-step.txt")).toString().trim().split(" ").map(Number);
    assert.deepEqual([wheel, free, gear], expected.slice(0, 3));
    near(first, expected.slice(3));
    const legacy = await createShaftCoupledSystem(module);
    legacy.restore(await load("legacy-coupled.bin"));
    legacy.step(dt);
    near(state(legacy), first);
    const old = await load("legacy-ambiguous.bin");
    assert.throws(() => other.restore(old), RangeError);
    assert.deepEqual(other.checkpoint(), saved);
    const bare = await createShaftSystem(module);
    bare.restore(await load("legacy-standalone.bin"));
    assert.equal(bare.state(free).speed, 0);
    const migrated = await createSystem(module);
    migrated.restore(bare.checkpoint());
    assert.equal(migrated.systemShaft(free).torque, 21);
    await writeFile(join(dir, "mixed.bin"), saved);
}
for (let n = 0; n < 12; n++) {
    const torque = n < 5 ? 21 : -6;
    train.setTorque(free, torque);
    other.world.setSystemShaft(free, { torque });
    mixed.step(dt);
    other.step(dt);
    assert.deepEqual(state(mixed), state(other));
    assert.equal(mixed.time, (n + 2) * dt);
    if (n === 0 && dir) await writeFile(join(dir, "wasm-step.txt"), [wheel, gear, ...state(mixed)].join(" "));
}
assert.deepEqual(other.checkpoint(), mixed.checkpoint());
assert.equal(other.train.addShaft(), spare + 1);
assert.equal(other.world.removeAllShafts(), free + 2);
assert.equal(other.train.addShaft(), 0);
// A standalone ABI train retains its original lifetime on a raw reset,
// while replacing a system discards even an uncoupled system-only shaft.
const raw = (await WebAssembly.instantiate(module, {})).exports;
assert.equal(raw.system_shaft_add(1, 0, 0, 0, 0), 0);
assert.equal(raw.reset(0, 0, 0), 1);
assert.equal(raw.shaft_count(), 0);
assert.equal(raw.shaft_add(1, 0, 2, 0, 0), 1);
for (let n = 0; n < 2; n++) {
    assert.equal(raw.reset(0, 0, 0), 1);
    assert.equal(raw.shaft_read(0, 1), 2);
}
const save = kind => {
    const size = raw.checkpoint_save(kind);
    assert.ok(size > 0);
    return new Uint8Array(raw.memory.buffer, raw.checkpoint_buffer(), size).slice();
};
const bytes = save(0);
assert.deepEqual(save(3), bytes);
assert.deepEqual(save(4), bytes);
console.log("vehicle train: joined HMMWV, isolated instances, atomic migration and 12 matching steps");

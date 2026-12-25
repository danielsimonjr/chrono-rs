// Replay core-system-shafts.csv through Wasm: the shafts of the system (addShaft, addShaftGear,
// addShaftBodyRotation, removeShaft, removeAllShafts, searchShaft, shaftIds, shaftCounts) stepped with a free body
// in one solve, as core_system_shafts.rs does. Tolerance 1e-12 absolute, as there.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const TOLERANCE = 1e-12;
const DT = 1 / 128;
const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("core-system-shafts.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 48);

function scene(world) {
    world.setJointSolver("chrono-psor");
    const body = world.addBody({ mass: 3, position: [1, -0.5, 2] });
    world.setInertia(body, [2, 3, 4]);
    world.setOrientation(body, [Math.cos(0.15), Math.sin(0.15), 0, 0]);
    world.setVelocity(body, [0.5, 0.25, -0.5]);
    world.setAngularVelocity(body, [0.25, -0.125, 0.5]);
    const ids = [
        ["input", { inertia: 2, angle: 0.5, speed: 0.25 }],
        ["output", { inertia: 0.5, angle: -1, speed: -0.5 }],
        ["spare", { inertia: 1.5, speed: 2 }],
        ["ground", { fixed: true }],
    ].map(([name, values]) => {
        const i = world.addShaft(values);
        world.setShaftName(i, name);
        return i;
    });
    world.addShaftGear(ids[0], ids[1], -2);
    world.addShaftBodyRotation(ids[0], body, [0, 0, 1]);
    return { body, ids };
}

const world = await createSystem(module, [0, 0, -1]);
const { body, ids } = scene(world);
let worst = 0;
for (const r of rows) {
    const n = r[0];
    if (n === 17) world.removeShaft(ids[2]);
    if (n === 33) assert.equal(world.removeAllShafts(), 3);
    if (world.searchShaft("input") !== null) world.setSystemShaft(ids[0], { torque: n <= 24 ? 3 : -1 });
    world.step(DT);
    const c = world.shaftCounts();
    const actual = [c.shafts, c.sleeping, c.fixed, c.total, world.shaftIds().length];
    for (const name of ["input", "output"]) {
        const i = world.searchShaft(name);
        const s = i === null ? { angle: 0, speed: 0 } : world.systemShaft(i);
        actual.push(s.angle, s.speed);
    }
    actual.push(world.searchShaft("spare") === null ? 0 : 1);
    const f = world.movingFrame(body);
    const w = world.directionToLocal(body, f.angularVelocity);
    actual.push(...f.position, ...f.velocity, ...f.orientation, ...w);
    assert.equal(actual.length + 2, r.length);
    actual.forEach((a, k) => {
        const e = r[2 + k];
        worst = Math.max(worst, Math.abs(a - e));
        assert.ok(Math.abs(a - e) <= TOLERANCE, `step ${n} value ${k}: ${a} vs ${e}`);
    });
}

// Refused calls leave the shafts as they were.
const other = await createSystem(module, [0, 0, -1]);
const s = scene(other);
const snapshot = () => JSON.stringify([other.shaftIds(), other.shaftCounts(), other.systemShaft(s.ids[0])]);
const before = snapshot();
assert.throws(() => other.addShaft({ inertia: 0 }), RangeError);
assert.throws(() => other.addShaft({ inertia: 1, extra: 2 }), RangeError);
assert.throws(() => other.addShaftGear(s.ids[0], 99, 1), RangeError);
assert.throws(() => other.addShaftBodyRotation(s.ids[2], 7, [0, 0, 1]), RangeError);
assert.throws(() => other.removeShaft(s.ids[0]), RangeError);
assert.throws(() => other.removeBody(s.body), RangeError);
assert.throws(() => other.setSystemShaft(s.ids[0], { inertia: -1 }), RangeError);
assert.throws(() => other.systemShaft(99), RangeError);
assert.equal(other.searchShaft("missing"), null);
assert.equal(snapshot(), before);
assert.equal(other.removeAllShafts(), 4);
assert.deepEqual(other.shaftIds(), []);
// The system holds at most 4096 shaft items; one more is refused, and a step of the full train stays within the Wasm
// memory bound.
{
    const instantiate = WebAssembly.instantiate;
    let raw;
    WebAssembly.instantiate = async (...source) => (raw = await instantiate(...source));
    const big = await createSystem(module);
    WebAssembly.instantiate = instantiate;
    const items = Array.from({ length: 2048 }, () => big.addShaft({ inertia: 1 }));
    items.slice(1).forEach((b, i) => big.addShaftGear(items[i], b, 0.9));
    big.addShaft();
    assert.throws(() => big.addShaft(), RangeError);
    assert.equal(big.shaftCounts().total, 2049);
    big.step(DT);
    assert.equal(raw.exports.system_shaft_coupling(2, 0, 0, 0, 0, 1, 0, 0, 0), -1);
    assert.ok(raw.exports.memory.buffer.byteLength > 2.5 * 2 ** 20);
    assert.ok(raw.exports.memory.buffer.byteLength < 96 * 2 ** 20);
}
// A checkpoint holds the shafts, the gear, the constraint and its reaction, and restarts bit for bit.
{
    const first = await createSystem(module, [0, 0, -1]);
    const { ids } = scene(first);
    for (let n = 0; n < 20; n++) {
        if (n === 9) first.removeShaft(ids[2]);
        first.step(DT);
    }
    const second = await createSystem(module, [0, 0, 0]);
    second.restore(first.checkpoint());
    const read = w => ["input", "output"].map(name => w.systemShaft(w.searchShaft(name)));
    for (let n = 0; n < 20; n++) {
        assert.deepEqual([second.shaftIds(), read(second), second.movingFrame(0)],
            [first.shaftIds(), read(first), first.movingFrame(0)]);
        first.step(DT);
        second.step(DT);
    }
    assert.throws(() => second.restore(first.checkpoint().slice(0, -5)));
}
console.log(`core-system-shafts: ${rows.length} rows, Wasm matches (largest error ${worst.toExponential(2)})`);

// ChAssembly::ForceToRest stops the bodies and the shafts at the same pose.
const resting = await createSystem(module, [0, 0, -1]);
const r = scene(resting);
resting.step(DT);
const pose = resting.movingFrame(r.body).position;
resting.forceToRestAll();
assert.deepEqual(resting.movingFrame(r.body).velocity, [0, 0, 0]);
assert.deepEqual(resting.movingFrame(r.body).position, pose);
assert.ok(r.ids.every(i => resting.systemShaft(i).speed === 0));

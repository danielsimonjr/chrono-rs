// ChShaft speed limiting, signed acceleration, explicit sleep checks and edits.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShaftSystem, createShaftCoupledSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(process.argv[2] ??
    "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("shaft-motion.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(row => row.split(",").map(Number));
const dt = 1 / 64;
const train = await createShaftSystem(module);
const id = train.addShaft({ inertia: 2, angle: 0.25, speed: 0.375 });
const free = train.addShaft();
assert.equal(train.shaftMotion(free).inertia, 1);
assert.equal(train.shaftMotion(id).acceleration, null);
const edit = options => train.setShaftMotion(id, options);
edit({ acceleration: -3, limitSpeed: true, maxSpeed: 0.45, sleepTime: 3 / 64, sleepMinSpeed: 0.125 });
assert.equal(train.shaftMotion(id).maxSpeed, Math.fround(0.45));
assert.equal(rows.length, 64);
for (let n = 1; n <= rows.length; ++n) {
    if (n === 9) edit({ inertia: 0.5 });
    if (n === 16) {
        edit({ speed: -5 });
        train.clampSpeed(id);
    }
    if (n === 18) edit({ limitSpeed: false });
    if (n === 21 || n === 60) train.forceToRest(id);
    if ([29, 36, 57].includes(n)) edit({ sleeping: false });
    if (n === 30) edit({ sleepingAllowed: false });
    if (n === 33) edit({ sleeping: true });
    if (n === 38 || n === 41) edit({ fixed: n === 38 });
    if (n === 43) edit({ angle: -0.75, inertia: 1, limitSpeed: true, maxSpeed: 0.25 });
    if (n === 48) edit({ sleepingAllowed: true, speed: 0.125 });
    if (n === 49) edit({ speed: 0.0625 });
    train.setTorque(id, n <= 8 ? 8 : n <= 20 ? -6 : n <= 25 ? 0 : n <= 47 ? 2 : n <= 55 ? 0 : -4);
    const old = train.shaftMotion(id);
    train.step(dt);
    const result = (n >= 19 && n <= 32) || (n >= 48 && n <= 55) ? +train.trySleeping(id, n * dt) : -1;
    const s = train.shaftMotion(id);
    assert.deepEqual([n, n * dt, s.torque, s.inertia, s.angle, s.speed, s.acceleration, +s.fixed,
        +s.sleepingAllowed, +s.sleeping, +s.active, result, old.speed, old.acceleration, old.angle],
        rows[n - 1], `step ${n}`);
    const bytes = train.checkpoint();
    train.restore(bytes);
    assert.deepEqual(train.shaftMotion(id), s);
    assert.deepEqual(train.checkpoint(), bytes);
}
const before = train.checkpoint();
for (const options of [{ acceleration: NaN }, { fixed: 1 }, { sleeping: 1 }, { maxSpeed: -1 },
    { inertia: 0 }, { sleepMinSpeed: -1 }, { sleepTime: 1e40 }, { torque: 3 }, { active: false }]) {
    assert.throws(() => edit(options), RangeError);
}
assert.throws(() => train.trySleeping(id, -1), RangeError);
assert.throws(() => train.forceToRest(2), RangeError);
assert.throws(() => train.clampSpeed(-1), RangeError);
assert.deepEqual(train.checkpoint(), before);
// A finite solved velocity can still imply infinite acceleration.
const coupled = await createShaftCoupledSystem(module);
const hot = coupled.train.addShaft({ inertia: 0.125, torque: 1e308 });
coupled.train.setShaftMotion(hot);
coupled.coupleRotation(coupled.train.addShaft(), coupled.world.addBody(), [1, 0, 0]);
const initial = coupled.checkpoint();
assert.throws(() => coupled.step(1e-300), RangeError);
assert.deepEqual(coupled.checkpoint(), initial);
console.log("ChShaft motion matched all 64 Chrono steps exactly.");

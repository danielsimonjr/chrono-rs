// ChMultiplePathSteeringController through Wasm against the C++ class
// (synchrono-multipath.csv, src/tests/rust/synchrono-multipath.sh): three
// lanes, one added later, lane changes and a reset along a weaving motion.
// Usage: node rust/tests/synchrono_multipath.mjs path/to/chrono_rs.wasm
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import { createSynMultiPath, createSynMultiPathDriver } from "../web/chrono.mjs";

const wasm = readFileSync(process.argv[2]);
const rows = readFileSync(new URL("synchrono-multipath.csv", import.meta.url), "utf8").trim().split("\n")
    .map(l => l.split(",").map(Number));
// As in synchrono_multipath.rs: 1e-11 relative to the value.
const TOL = 1e-11;

const lane = offset => Array.from({ length: 13 }, (_, k) => [-10 + 10 * k, offset + 0.8 * Math.sin(0.35 * k), 0.02 * k]);
const c = await createSynMultiPath(wasm, [lane(0), lane(3.5)], { lookahead: 5, gains: [0.5, 0.05, 0.1] });
let worst = 0;
for (const f of rows) {
    const i = f[0];
    if (i === 20) c.changePath(1);
    if (i === 35) assert.equal(c.addPath(lane(-3.5)), 2);
    if (i === 40) c.changePath(2);
    if (i === 55) c.changePath(0);
    assert.equal(c.lane(), f[1]);
    const pose = { position: f.slice(4, 7), rotation: f.slice(7, 11) };
    if (f[2] === 1) c.reset(pose);
    const s = c.advance(pose, f[3]);
    [...s.sentinel, ...s.target, s.raw, s.error, s.integral, s.derivative].forEach((a, k) => {
        const b = f[11 + k];
        const e = Math.abs(a - b) / Math.max(Math.abs(b), 1);
        assert.ok(e <= TOL, `step ${i} column ${11 + k}: ${a} against ${b}`);
        worst = Math.max(worst, e);
    });
    assert.equal(s.steering, Math.min(1, Math.max(-1, s.raw)));
}
assert.equal(rows.length, 64);

// Rejections leave the controller unchanged.
const pose = { position: [0, 0, 0], rotation: [1, 0, 0, 0] };
assert.throws(() => c.changePath(3));
assert.throws(() => c.setGains(NaN, 0, 0));
assert.throws(() => c.setLookAheadDistance(Infinity));
assert.throws(() => c.advance(pose, 0));
assert.throws(() => c.advance({ position: [0, 0, 0], rotation: [0, 0, 0, 0] }, 0.1));
assert.equal(c.lane(), 0);
// Rear steering negates the output.
const [front, back] = await Promise.all([false, true].map(rear =>
    createSynMultiPath(wasm, [lane(0)], { lookahead: 5, gains: [0.5, 0.05, 0.1], rear })));
const off = { position: [0, 1, 0], rotation: [1, 0, 0, 0] };
front.reset(off);
back.reset(off);
const [a, b] = [front.advance(off, 0.1), back.advance(off, 0.1)];
assert.ok(a.raw !== 0);
assert.equal(b.raw, -a.raw);
await assert.rejects(createSynMultiPath(wasm, [lane(0)], { lane: 1 }));
await assert.rejects(createSynMultiPath(wasm, []));
// GetPath: the control points of every path, the added one included.
assert.deepEqual(c.paths(), [lane(0), lane(3.5), lane(-3.5)]);

// ChMultiPathFollowerACCDriver, with the cases of synchrono_multipath.rs: target
// 10 m/s, time gap 1 s, the vehicle ahead far away, speed gain Kp = 1.
const moving = (x, speed) => ({ position: [x, 0.3, 0], rotation: [1, 0, 0, 0], velocity: [speed, 0, 0] });
const options = { lookahead: 5, gains: [0.5, 0.05, 0.1], speedGains: [1, 0, 0], name: "lane", targetSpeed: 10, followingTime: 1, minDistance: 0, distance: 1000, reference: moving(0, 0) };
const d = await createSynMultiPathDriver(wasm, [lane(0), lane(3.5)], options);
assert.deepEqual(d.settings(), { targetSpeed: 10, followingTime: 1, minDistance: 0, distance: 1000, throttleThreshold: 0.2, speed: 0, lane: 0, pathCount: 2 });
const steering = await createSynMultiPath(wasm, [lane(0), lane(3.5)], { lookahead: 5, gains: [0.5, 0.05, 0.1] });
steering.reset(moving(0, 0));
const pedals = (x, speed) => {
    const u = d.advance(moving(x, speed), 0.1);
    return [u.throttle, u.brake];
};
const first = d.advance(moving(1, 5), 0.1);
assert.deepEqual([first.throttle, first.brake], [1, 0]);
assert.equal(first.steering, steering.advance(moving(1, 5), 0.1).steering);
assert.deepEqual(pedals(2, 10.5), [0.5, 0]);
assert.deepEqual(pedals(3, 11), [0, 0]);
assert.deepEqual(pedals(4, 10.5), [0, 0.5]);
d.setThreshholdThrottle(0.9);
assert.deepEqual(pedals(5, 9.5), [0.5, 0]);
assert.deepEqual(pedals(6, 10.25), [0, 0.25]);
d.setCurrentDistance(0);
assert.deepEqual(pedals(7, 5), [0, 1]);
d.setCurrentDistance(6);
d.setDesiredFollowingTime(2);
d.setDesiredFollowingMinDistance(1);
assert.deepEqual(pedals(8, 3), [0.125, 0]);
d.setDesiredSpeed(2);
// Refused settings and steps change nothing.
const before = d.settings();
assert.throws(() => d.setDesiredFollowingTime(-1));
assert.throws(() => d.setDesiredSpeed(NaN));
assert.throws(() => d.advance({ ...moving(9, 3), rotation: [0, 0, 0, 0] }, 0.1));
assert.throws(() => d.reset({ ...moving(9, 3), velocity: [NaN, 0, 0] }));
assert.throws(() => d.setSpeedGains(NaN, 0, 0));
assert.deepEqual(d.settings(), before);
assert.deepEqual(before, { targetSpeed: 2, followingTime: 2, minDistance: 1, distance: 6, throttleThreshold: 0.9, speed: 3, lane: 0, pathCount: 2 });
// Reset clears the controllers; changePath, addPath, GetPath and ExportPathPovray.
d.reset(moving(0, 0));
assert.equal(d.settings().speed, 0);
assert.equal(d.addPath(lane(7)), 2);
d.changePath(2);
assert.throws(() => d.changePath(3));
assert.equal(d.settings().lane, 2);
assert.deepEqual(d.paths(), [lane(0), lane(3.5), lane(7)]);
const texts = d.exportPathPovray();
assert.equal(texts.length, 3);
assert.ok(texts.every(t => t.startsWith("#declare lane = object {")));
assert.deepEqual(d.exportPathPovray({ compiledQuirks: true }), [texts[2]]);
d.setSteeringGains(0, 0, 0);
assert.equal(d.advance(moving(1, 5), 0.1).steering, 0);
// compiled_quirks of the speed controller, at rest with gain 1: desired speed 4 m/s, time gap 2 s (gap 2 m),
// minimum 0.5 m, distance 1.9 m. Documented: 2 (1.9 - 0.5) / 1.5 / 2 = 0.9333 m/s of throttle. Compiled:
// (3.8 - 0.5) / 1.5 / 2 = 1.1, clamped to 1 (ChAdaptiveSpeedController.cpp:89).
{
    const q = await createSynMultiPathDriver(wasm, [lane(0)], { ...options, targetSpeed: 4, followingTime: 2,
        minDistance: 0.5, distance: 1.9, speedGains: [1, 0, 0], gains: [0, 0, 0] });
    const step = quirks => {
        q.setCompiledQuirks(quirks);
        q.reset(moving(0, 0));
        return q.advance(moving(0, 0), 0.1);
    };
    assert.ok(Math.abs(step(false).throttle - 2 * 1.4 / 1.5 / 2) < 1e-12);
    assert.equal(step(true).throttle, 1);
    assert.throws(() => q.setCompiledQuirks(1));
}
// The vehicle time reaches the data log of the speed controller (SynMultiPathDriver.cpp:65).
d.speedLog.startDataCollection();
d.advance(moving(1, 5), 0.1, 5);
d.reset(moving(0, 0));
d.advance(moving(1, 5), 0.1, 5.1);
assert.throws(() => d.advance(moving(1, 5), 0.1, NaN));
assert.deepEqual(d.speedLog.outputText().trim().split("\n").map(l => l.split("\t")[0]), ["+5.000000e+00", "+5.100000e+00"]);
await assert.rejects(createSynMultiPathDriver(wasm, [lane(0)], { ...options, followingTime: 0 }));
await assert.rejects(createSynMultiPathDriver(wasm, [lane(0)], { ...options, name: "two words" }));
// The paths of one instance (waiting, of the steering controller and of the
// ACC driver) hold at most 2^18 knots together: 131 paths of 2000 knots fit
// (262000), the 132nd is refused, and the memory stays bounded.
{
    const { instance } = await WebAssembly.instantiate(wasm);
    const w = instance.exports;
    const add = (n, y) => {
        const at = w.mesh_values(3 * n) >>> 0;
        const v = new Float64Array(w.memory.buffer, at, 3 * n);
        for (let j = 0; j < n; j++) v.set([j, y, 0], 3 * j);
        return w.syn_multipath_path(false);
    };
    let count = 0;
    while (count < 200 && add(2000, count) >= 0) count++;
    assert.equal(count, 131);
    assert.equal(add(144, 0), 131);
    assert.equal(add(2, 0), -1);
    assert.ok(w.memory.buffer.byteLength < 96 * 2 ** 20, `${w.memory.buffer.byteLength} bytes`);
}
console.log(`synchrono-multipath (Wasm): ${rows.length} rows, largest relative error ${worst.toExponential(2)}`);

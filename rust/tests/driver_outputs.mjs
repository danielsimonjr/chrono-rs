// Replay driver-outputs.csv, driver-path.inc and terrain-functors.csv (src/tests/rust/driver-outputs.sh) through Wasm.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createAccDriver, createAdaptiveSpeedController, createClosedLoopDriver, createPathController, createRigidTerrain, createVehicleCore,
    driverPathLine, withTerrainFunctors } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const file = name => readFile(new URL(name, import.meta.url), "utf8");
const all = (await file("driver-outputs.csv")).trim().split("\n").map(l => l.split(",").map(Number));
const rows = kind => all.filter(r => r[0] === kind);
const path = await file("driver-path.txt");
const frame = r => ({ position: r.slice(0, 3), rotation: r.slice(3, 7), velocity: r.slice(7, 10) });
// The bounds of the native replay.
const LOG = 1e-6, INPUT = 1e-11, POINT = 1e-12;

// The PID controller has no log of its own in JavaScript; the other four and the adaptive speed controller do.
const controllers = {
    2: await createPathController(module, path, { type: "xt" }),
    3: await createPathController(module, path, { type: "sr", gains: [0, 0] }),
    4: await createPathController(module, path, { type: "stanley" }),
    5: await createPathController(module, path, { type: "pp", wheelBase: 2.5 }),
    6: await createAdaptiveSpeedController(module),
};
for (const [key, c] of Object.entries(controllers)) {
    const id = Number(key);
    assert.equal(c.outputText(), null);
    for (const [, , i, enabled, time, ...f] of rows(0).filter(r => r[1] === id)) {
        if (i === 0) c.reset(frame(f));
        if ([3, 5, 20].includes(i)) c.startDataCollection();
        if (i === 11) c.stopDataCollection();
        assert.equal(c.isDataCollectionEnabled(), enabled === 1);
        assert.equal(c.isDataAvailable(), i >= 3);
        if (id < 6) c.advance(frame(f), time, 0.05);
        else c.advance(frame(f), { targetSpeed: 12, followingTime: 2, minDistance: 3, distance: 30 }, 0.05, time);
    }
    const lines = c.outputText().split("\n").slice(0, -1);
    const want = rows(1).filter(r => r[1] === id);
    assert.equal(lines.length, want.length);
    lines.forEach((line, n) => line.split("\t").slice(0, -1).map(Number).forEach((v, k) => {
        // The compiled pure-pursuit controller never sets its target.
        if (id === 5 && k >= 1 && k <= 3) return;
        const b = want[n][3 + k];
        assert.ok(Math.abs(v - b) <= LOG * Math.max(1, Math.abs(b)), `controller ${id}, line ${n}: ${v} ${b}`);
    }));
}

const line = await driverPathLine(module, "test_path", path);
assert.equal(line.points.length, rows(2)[0][2]);
assert.deepEqual(line.color.map(Math.fround), rows(2)[1].slice(3));
for (const [, , i, ...p] of rows(3)) line.points[i].forEach((x, k) => assert.ok(Math.abs(x - p[k]) < POINT));
// WriteCurvePovray writes X in the place of Y for the first point alone.
assert.equal(line.povray, (await file("driver-path.inc")).replace("<-20, 0.1, -20>", "<-20, 0.1, 0>"));
await assert.rejects(driverPathLine(module, "a b", path), RangeError);

const acc = await createAccDriver(module, path, { targetSpeed: 12, followingTime: 2, minDistance: 7, distance: 40 });
acc.configure({ steeringGains: [0.5, 0.1, 0.02], lookahead: 6, speedGains: [0.3, 0.05, 0.01], throttleThreshold: 0.1 });
assert.throws(() => acc.configure({ steeringGains: [NaN, 0, 0], lookahead: 6, speedGains: [0, 0, 0] }), RangeError);
assert.equal(acc.speedLog.outputText(), null);
acc.speedLog.startDataCollection();
let worst = 0;
for (const [, i, time, ...r] of rows(4)) {
    if (i === 0) acc.reset(frame(r));
    acc.set({ distance: 40 - 8 * i });
    const { inputs } = acc.advance(frame(r), time, 0.05);
    [inputs.steering, inputs.throttle, inputs.brake].forEach((v, k) => { worst = Math.max(worst, Math.abs(v - r[10 + k])); });
}
assert.ok(worst < INPUT, `ACC inputs ${worst}`);
assert.equal(acc.speedLog.outputText().split("\n").length - 1, 6);

const loop = await createClosedLoopDriver(module, path, { targetSpeed: 12, steeringGains: [0, 0, 0], speedGains: [0.4, 0, 0] });
loop.setThrottleThreshold(0.4);
assert.throws(() => loop.setThrottleThreshold(NaN), RangeError);
const at = frame(rows(4)[0].slice(3));
loop.reset(at);
for (const [, , target, throttle, braking] of rows(5)) {
    loop.setTargetSpeed(target);
    const { inputs } = loop.advance(at, 0, 0.05);
    assert.ok(Math.abs(inputs.throttle - throttle) < INPUT && Math.abs(inputs.brake - braking) < INPUT);
}

const constants = (await createVehicleCore(module)).constants();
["side", "wheelLocation", "partTag", "collisionFlag", "collisionFamily", "outputInformation"].forEach((name, k) =>
    assert.deepEqual(Object.values(constants[name]), rows(6)[k].slice(2), name));
assert.equal(constants.collisionFamily.TIRE, 1);
assert.equal(constants.collisionFlag.SHOES_LEFT, 128);

const terrain = await createRigidTerrain(module);
terrain.addBox({ position: [0, 0, 0.3], rotation: [Math.cos(0.05), 0, Math.sin(0.05), 0] }, 20, 20, Math.fround(0.7));
const functors = {
    height: ([x, y]) => 0.1 * x + 0.2 * y,
    point: ([x, y, z]) => [x + 1, y - 1, 0.5 * z],
    normal: () => [0.6, 0, 0.8],
    friction: ([x]) => 0.25 + 0.125 * Math.abs(x),
};
for (const r of (await file("terrain-functors.csv")).trim().split("\n").map(l => l.split(",").map(Number))) {
    const chosen = Object.fromEntries(Object.entries(functors).filter((_, k) => r[0] >> k & 1));
    const s = withTerrainFunctors(terrain, chosen).query(r.slice(1, 4));
    [s.height, ...s.point, ...s.normal, s.friction].forEach((v, k) => assert.ok(Math.abs(v - r[4 + k]) < 1e-7));
}
assert.throws(() => withTerrainFunctors(terrain, { slope: () => 0 }), RangeError);
assert.throws(() => withTerrainFunctors(terrain, { height: () => NaN }).query([0, 0, 0]), RangeError);
console.log(`driver_outputs.mjs: ok, ACC inputs ${worst}`);

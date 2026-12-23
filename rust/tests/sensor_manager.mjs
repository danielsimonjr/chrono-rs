// Replay ChSensorManager, the filter list of ChSensor and the random stream keys through Wasm: the same table
// (sensor-manager.csv) and the same exact comparison as sensor_manager.rs.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSensorManager } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("sensor-manager.csv", import.meta.url), "utf8");
const table = csv.trim().split("\n").map(line => line.split(","));
const rows = kind => table.filter(r => r[0] === kind);
const UNASSIGNED = 4294967295;
const codes = { "-1": -1, "-2": -2, "-3": -3, "-4": -4, "-5": -5, "-6": -6, "-7": -7 };
const sm = await createSensorManager(module);

// 1: MakeRngStreamId, exact as BigInt.
for (const [, m, o, f, u, id] of rows("1")) {
    const call = () => sm.makeRngStreamId(Number(m), Number(o), Number(f), Number(u));
    if (id in codes) assert.throws(call, new RegExp(`MakeRngStreamId: ${id}$`));
    else assert.equal(call(), BigInt(id));
}
assert.equal(rows("1").length, 15);

// 2: filter lists.
const code = f => f.filter === "ChFilterGPSUpdate" ? 0 : f.filter?.access === "GPS" ? 1
    : f.filter === "ChFilterGrayscale" ? 2 : f.filter === "ChFilterSave" ? 3 : f.filter === "ChFilterAccelerometerUpdate" ? 4 : 5;
const list = d => [d.managerId, d.ordinal, d.filters.length, ...d.filters.flatMap(f => [code(f), f.stream])];
const lists = rows("2");
const expect = step => lists.find(r => r[1] === step).slice(2).map(Number);
function build(quirks) {
    const m = sm.manager();
    m.setCompiledQuirks(quirks);
    const gps = sm.dynamic({ kind: "gps", rate: 10, reference: [-89.4, 43.07, 260], access: false });
    assert.deepEqual(list(gps.describe()), expect("0"));
    assert.equal(gps.pushFilter({ access: "GPS" }, { name: "gps access" }), true);
    assert.deepEqual(list(gps.describe()), expect("1"));
    const acc = sm.dynamic({ kind: "accelerometer", rate: 20, access: false });
    acc.pushFilter({ access: "Accel" }, { name: "acc access" });
    acc.pushFilter({ access: "Accel" }, { name: "acc access" });
    assert.deepEqual(list(acc.describe()), expect("2"));
    assert.equal(m.addSensor(gps), 0);
    assert.deepEqual(list(m.describe(0)), expect("3"));
    assert.equal(m.addSensor(acc), 1);
    assert.deepEqual(list(m.describe(1)), expect("4"));
    // The C++ ignores a second AddSensor of the same sensor; here it is refused.
    assert.throws(() => m.addSensor(gps), /already added/);
    assert.equal(m.addSensor(sm.dynamic({ kind: "accelerometer", rate: 20, access: false })), 2);
    assert.deepEqual(list(m.describe(2)), expect("6"));
    assert.equal(m.numSensors(), expect("7")[0]);
    const bad = sm.dynamic({ kind: "accelerometer", rate: 20, access: false });
    assert.equal(bad.pushFilterFront({ access: "Accel" }, { name: "acc access" }), true);
    assert.deepEqual(list(bad.describe()), expect("8"));
    assert.throws(() => m.addSensor(bad), /Filter \[acc access\] cannot be supplied a null input buffer\.$/);
    const after = expect("9");
    if (quirks) {
        assert.equal(m.numSensors(), after[1]);
        assert.equal(m.describe(3).locked ? 1 : 0, after[2]);
        assert.deepEqual(list(m.describe(3)), expect("10"));
    } else {
        // Refused and still pending, unchanged.
        assert.equal(m.numSensors(), 3);
        assert.deepEqual(list(bad.describe()), expect("8"));
    }
    return { m, loose: sm.dynamic({ kind: "accelerometer", rate: 20, access: false }) };
}
build(false).m.dispose();
const { m: main, loose } = build(true);

// 3: seeds.
const seeds = rows("3");
for (const [, fixed, base, ordinal, filter, usage, value] of seeds.slice(0, 30)) {
    if (fixed === "1") sm.setRandomSeed(Number(base)); else sm.clearRandomSeed();
    assert.equal(sm.hasRandomSeed(), fixed === "1");
    const call = () => Number(ordinal) === UNASSIGNED ? loose.seed(Number(usage), Number(filter))
        : main.seed(Number(ordinal), Number(usage), Number(filter));
    if (value === "-1") assert.equal(call(), null);
    else if (value in codes) assert.throws(call, new RegExp(`GetDeterministicSeed: ${value}$`));
    else assert.equal(call(), BigInt(value));
}
sm.clearRandomSeed();
assert.equal(sm.hasRandomSeed(), seeds[30][1] === "1");
main.dispose();

// 4: manager ids, the lowest free slot.
const ids = r => r.slice(2).map(Number);
const slots = rows("4");
const a0 = sm.manager(), a1 = sm.manager(), a2 = sm.manager();
assert.deepEqual([a0, a1, a2].map(x => x.rngManagerId()), ids(slots[0]));
a1.dispose();
const a3 = sm.manager();
assert.deepEqual([a0, a2, a3].map(x => x.rngManagerId()), ids(slots[1]));
a0.dispose();
a2.dispose();
const a4 = sm.manager();
assert.deepEqual([a3, a4].map(x => x.rngManagerId()), ids(slots[2]));
a3.dispose();
a4.dispose();

// 5: setters.
const s = sm.manager();
for (const [, call, argument, value] of rows("5")) {
    const [c, v, x] = [call, argument, value].map(Number);
    if (c === 0) { s.setMaxEngines(v); assert.equal(s.getMaxEngines(), x); }
    if (c === 1) { s.setRayRecursions(v); assert.equal(s.getRayRecursions(), x); }
    if (c === 2) assert.equal(s.getMaxEngines(), x);
    if (c === 3) assert.equal(s.getRayRecursions(), x);
    if (c === 4) { s.setVerbose(v === 1); assert.equal(s.getVerbose() ? 1 : 0, x); }
    if (c === 5) assert.equal(s.getDeviceList().length, x);
}
s.dispose();

// 6 and 7: engines and launches.
const groups = rows("6"), schedule = rows("7");
let cases = 0;
for (let c = 0; c < 4; c++) {
    const group = groups.filter(r => r[1] === String(c));
    const m = sm.manager();
    const count = Number(group[0][3]);
    assert.equal(m.setMaxEngines(Number(group[0][2])), true);
    assert.equal(m.setDeviceList(group[0].slice(4, 4 + count).map(Number)), true);
    for (const r of group) {
        const rate = Number(r[4 + count]);
        const index = m.addSensor(sm.rendered({ kind: "camera", rate, collectionWindow: c === 3 ? 0.05 : 0 }));
        const { engine } = m.rendered(index);
        const [e, n, device] = r.slice(5 + count).map(Number);
        assert.equal(engine, e);
        assert.equal(m.numEngines(), n);
        assert.equal(m.engine(engine).device, device);
        cases++;
    }
    if (c === 3) {
        const order = Array.from({ length: m.numEngines() }, (_, e) => m.engine(e).sensors).flat();
        for (let step = 0; step <= 40; step++) {
            const at = schedule.filter(r => r[1] === String(step));
            const time = Number(at[0][2]);
            const launches = m.update(time);
            at.forEach((r, i) => {
                const sensor = m.rendered(order[i]);
                assert.equal(sensor.launches, Number(r[4]));
                const launched = launches.find(l => l.sensor === order[i]);
                assert.equal(!launched && sensor.exposureStart !== null ? 1 : 0, Number(r[5]));
                if (launched) assert.deepEqual([launched.end, launched.timeStamp], [time, Math.fround(time)]);
            });
        }
    }
    assert.equal(m.engine(99), null);
    m.dispose();
}
assert.equal(cases, 17);

// 8: dynamic sensors through Update.
{
    const m = sm.manager();
    const index = m.addSensor(sm.dynamic({ kind: "accelerometer", rate: 30, collectionWindow: 0.01 }));
    const body = { position: [0, 0, 0], rotation: [1, 0, 0, 0], velocity: [0, 0, 0], angularVelocity: [0, 0, 0],
        acceleration: [0, 0, 0], angularAcceleration: [0, 0, 0] };
    const launches = rows("8");
    assert.equal(launches.length, 20);
    for (const r of launches) {
        assert.deepEqual(m.update(Number(r[2]), [0, 0, -9.81], [body]), []);
        assert.equal(m.describe(index).launches, Number(r[3]));
    }
    assert.notEqual(m.buffer(index, 0.1), null);
    // Rejections leave the manager as it was.
    assert.equal(m.setMaxEngines(0), false);
    assert.equal(m.setMaxEngines(1000), false);
    assert.equal(m.getMaxEngines(), 1);
    assert.equal(m.setRayRecursions(-1), false);
    assert.equal(m.getRayRecursions(), 9);
    assert.throws(() => m.setDeviceList([]));
    assert.equal(m.setDeviceList(Array(1024).fill(2)), true);
    assert.throws(() => m.setDeviceList(Array(1025).fill(2)));
    assert.equal(m.getDeviceList().length, 1024);
    const gray = sm.dynamic({ kind: "gps", rate: 10 });
    gray.pushFilter("ChFilterGrayscale");
    assert.throws(() => m.addSensor(gray), /has incompatible input buffer type\.$/);
    const lidar = sm.rendered({ kind: "lidar", rate: 10 });
    lidar.pushFilter("ChFilterImageResize");
    assert.throws(() => m.addSensor(lidar), /was applied to incompatible sensor type\.$/);
    assert.equal(m.numSensors(), 1);
    assert.throws(() => sm.rendered({ kind: "gps", rate: 10 }));
    assert.throws(() => sm.dynamic({ kind: "gps", rate: 0 }));
    const locked = sm.dynamic({ kind: "gyroscope", rate: 10 });
    locked.lockFilterList();
    assert.equal(locked.pushFilter({ access: "Gyro" }), false);
    assert.equal(locked.setName("x".repeat(4097)), false);
    assert.equal(locked.setName("gyro"), true);
    assert.equal(locked.describe().name, "gyro");
    assert.equal(locked.describe().filters.length, 2);
    // ChSensor setters; refused values keep the state.
    assert.equal(locked.setUpdateRate(20), true);
    assert.equal(locked.setUpdateRate(0), false);
    assert.equal(locked.setLag(-1), true);
    assert.equal(locked.setCollectionWindow(1), true);
    assert.equal(locked.setOffsetPose({ position: [1, 2, 3], rotation: [0, 1, 0, 0] }), true);
    assert.equal(locked.setOffsetPose({ rotation: [2, 0, 0, 0] }), false);
    locked.incrementNumLaunches();
    const state = locked.describe();
    assert.deepEqual([state.rate, state.lag, state.collectionWindow, state.launches, state.parent], [20, 0, Math.fround(0.05), 1, 0]);
    assert.deepEqual(state.offset, { position: [1, 2, 3], rotation: [0, 1, 0, 0] });
    assert.equal(sm.accessName("RGBA8"), "ChFilterRGBA8Access");
    assert.throws(() => sm.accessName("Half4"));
    assert.equal(sm.buffers.filter(b => b !== "Half4").map(sm.accessName).length, 17);
    // At most 256 filters on one sensor, the update filter of the constructor
    // included: the 257th is refused and uses no stream index.
    const full = sm.dynamic({ kind: "gyroscope", rate: 10, access: false });
    for (let i = 0; i < 255; i++) assert.equal(full.pushFilter({ access: "Gyro" }), true);
    assert.equal(full.pushFilter({ access: "Gyro" }), false);
    const kept = full.describe().filters;
    assert.equal(kept.length, 256);
    assert.equal(kept[255].stream, 254);
    m.dispose();
}
// At most 64 managers at once.
const many = Array.from({ length: 64 }, () => sm.manager());
assert.throws(() => sm.manager());
many.forEach(x => x.dispose());
// SetDebug is a flag of the manager without a getter in ChSensorManager.
{
    const flags = sm.manager();
    flags.setDebug(true);
    assert.equal(flags.numSensors(), 0);
    flags.dispose();
}
// The largest pending pool (4096 sensors) and filter budget (32 MiB of names), and one above each, within 96 MiB.
const pool = [];
for (;;) {
    try { pool.push(sm.dynamic({ kind: "gyroscope", rate: 10, access: false })); } catch (e) { assert.ok(e instanceof RangeError); break; }
}
assert.ok(pool.length > 3000 && pool.length < 4096, `${pool.length}`);
assert.throws(() => sm.dynamic({ kind: "gyroscope", rate: 10 }), RangeError);
const long = "n".repeat(4096);
let pushed = 0;
budget: for (const sensor of pool) {
    for (;;) {
        let ok;
        try { ok = sensor.pushFilter({ access: "Gyro" }, { name: long }); } catch (e) { assert.ok(e instanceof RangeError); break budget; }
        if (!ok) break;
        pushed++;
    }
}
assert.ok(pushed > 7000, `${pushed}`);
assert.throws(() => pool[pool.length - 1].pushFilter("ChFilterSave", { name: long }), RangeError);
assert.ok(sm.memoryBytes() < 96 * 2 ** 20, `${sm.memoryBytes()} bytes`);
console.log(`sensor_manager.mjs: ${table.length} rows, ${pool.length} pending sensors, ${pushed} named filters`);

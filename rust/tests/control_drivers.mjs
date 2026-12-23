import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createAccDriver, createAiDriver, createClosedLoopDriver, createHumanDriver } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const text = name => readFile(new URL(name, import.meta.url), "utf8");
const rows = (await text("control-drivers.csv")).trim().split("\n").map(line => line.split(",").map(Number));
const ACC_STEERING_JSON = await text("../../data/vehicle/hmmwv/SteeringController.json");
const SPEED_JSON = await text("../../data/vehicle/hmmwv/SpeedController.json");
const AI_JSON = await text("../../data/vehicle/sedan/driver/Sedan_AIDriver.json");
const HUMAN_JSON = await text("../../data/vehicle/hmmwv/driver/HumanController.json");
const TOLERANCE = 1e-11;

const path = "6 9\n" + [
    [-30, 0, 0], [15, 0, 0.1], [45, 4.825, 0.1], [70, 4.825, 0.1], [95, 0.2, 0.1], [210, 0.2, 0.1],
].map(([x, y, z]) => [x, y, z, x - 25 / 3, y, z, x + 25 / 3, y, z].join(" ")).join("\n");
const circle = "12 3\n" + Array.from({ length: 12 }, (_, k) => {
    const a = k * Math.PI * 2 / 12;
    return [30 * Math.cos(a), 30 * Math.sin(a), 0].join(" ");
}).join("\n");

const frameOf = row => ({ position: row.slice(6, 9), rotation: row.slice(9, 13), velocity: row.slice(13, 16) });
const worst = new Array(11).fill(0);
const count = new Array(11).fill(0);
let kindNow = 0;
const near = (label, actual, expected) => {
    const error = Math.abs(actual - expected);
    worst[kindNow] = Math.max(worst[kindNow], error);
    assert.ok(error < TOLERANCE, `${label}: ${actual} vs ${expected}`);
};

async function make(row) {
    const [kind, run] = row;
    switch (kind) {
        case 7: {
            const [target, gap, min, distance] = row.slice(21, 25);
            const base = { targetSpeed: target, followingTime: gap, minDistance: min, distance };
            // The speed file holds only gains; its own parsing is replayed by control_steering.mjs.
            return createAccDriver(module, path, run === 11
                ? { ...base, steeringJson: ACC_STEERING_JSON, speedGains: Object.values(JSON.parse(SPEED_JSON).Gains) }
                : { ...base, lookahead: 5, steeringGains: [0.5, 0.025, 0.0625], speedGains: [0.5, 0.25, 0.125] });
        }
        case 8: {
            const [targetSpeed, wheelBase, maxWheelAngle, hold] = row.slice(21, 25);
            const common = { targetSpeed, hold, ramp: row[34], speedGains: [0.4, 0.125, 0.03125] };
            const controllers = [
                null,
                { type: "xt", gains: [0.5, 0.8, 1.2, 0.6], maxWheelAngle: 0.45 },
                { type: "sr", gains: [0.05, 2], previewTime: 0.6, maxWheelAngle: 0.5, axleSpace: 3 },
                { type: "stanley", gains: [0.8, 0.05, 0.2], maxWheelAngle: 0.5 },
                { type: "pp", gain: 0.2, startSpeed: 3, maxWheelAngle, wheelBase },
            ];
            const lookahead = [5, 6, 0, 4, 4][run];
            return createClosedLoopDriver(module, path, run === 0
                ? { ...common, lookahead, steeringGains: [0.5, 0.025, 0.0625] }
                : { ...common, lookahead, controller: controllers[run] });
        }
        case 9: {
            const driver = await createAiDriver(module, { json: AI_JSON });
            if (run === 0) driver.configure([0.5, 0.25, 0.125], 0.35);
            return driver;
        }
        case 10: {
            const options = { closed: run === 1, roadWidth: 5, maxWheelAngle: 0.6, axleSpace: 3 };
            const driver = await createHumanDriver(module, run === 1 ? circle : path,
                run === 11 ? { ...options, json: HUMAN_JSON } : options);
            if (run === 0) {
                driver.setPreviewTime(0.6);
                driver.setLateralGains(0.15, 1.5);
                driver.setLongitudinalGains(0.12, 0.2, 0.3);
                driver.setSpeedRange(6, 20);
            }
            return driver;
        }
        default: throw new Error(`unknown kind ${kind}`);
    }
}

function pedals(label, { inputs, forwardSpeed, tracking }, row, hold) {
    near(`${label} steering`, inputs.steering, row[25]);
    near(`${label} throttle`, inputs.throttle, row[26]);
    near(`${label} braking`, inputs.brake, row[27]);
    near(`${label} forward speed`, forwardSpeed, row[19]);
    assert.equal(tracking === null, hold, `${label}: tracking presence`);
    if (tracking) [...tracking.sentinel, ...tracking.target].forEach((v, i) => near(`${label} point ${i}`, v, row[28 + i]));
}

let driver = null;
for (const row of rows) {
    assert.equal(row.length, 40);
    const [kind, run, step] = row;
    const label = `kind ${kind} run ${run} step ${step}`;
    kindNow = kind;
    count[kind] += 1;
    const frame = frameOf(row);
    if (step === 0) driver = await make(row);
    const [time, dt, reset] = [row[4], row[5], row[3] === 1];
    switch (kind) {
        case 7:
            driver.set({ distance: row[24] });
            if (reset) driver.reset(frame);
            pedals(label, driver.advance(frame, time, dt), row, false);
            break;
        case 8:
            if (reset) driver.reset(frame);
            pedals(label, driver.advance(frame, time, dt), row, time < row[24]);
            break;
        case 9: {
            if (reset) driver.reset();
            driver.synchronize(row[24], row[21], row[22], row[23]);
            const out = driver.advance(frame, dt);
            near(`${label} steering`, out.inputs.steering, row[25]);
            near(`${label} throttle`, out.inputs.throttle, row[26]);
            near(`${label} braking`, out.inputs.brake, row[27]);
            near(`${label} target speed`, out.targetSpeed, row[34]);
            break;
        }
        case 10: {
            const out = driver.advance(frame, row[19], row.slice(16, 19), dt);
            near(`${label} steering`, out.inputs.steering, row[25]);
            near(`${label} throttle`, out.inputs.throttle, row[26]);
            near(`${label} braking`, out.inputs.brake, row[27]);
            [...out.sentinel, ...out.target].forEach((v, i) => near(`${label} point ${i}`, v, row[28 + i]));
            const s = driver.statistics();
            near(`${label} distance`, s.distance, row[34]);
            near(`${label} average speed`, s.averageSpeed, row[35]);
            near(`${label} maximum speed`, s.maxSpeed, row[36]);
            near(`${label} minimum speed`, s.minSpeed, row[37]);
            near(`${label} maximum lateral acceleration`, s.maxLateralAcceleration, row[38]);
            near(`${label} minimum lateral acceleration`, s.minLateralAcceleration, row[39]);
            break;
        }
    }
}
console.log(`${rows.length} rows; largest error: ACC ${worst[7].toExponential(1)} (${count[7]}), ` +
    `closed loop ${worst[8].toExponential(1)} (${count[8]}), AI ${worst[9].toExponential(1)} (${count[9]}), ` +
    `human ${worst[10].toExponential(1)} (${count[10]})`);

// Rejected construction and input.
await assert.rejects(createAiDriver(module, { json: "{}" }), RangeError);
await assert.rejects(createAiDriver(module, [0, Number.NaN, 0]), RangeError);
const plain = await createAiDriver(module, [0.5, 0, 0]);
assert.throws(() => plain.configure([0, 0, 0], Number.NaN), RangeError);
assert.throws(() => plain.configure([0, 0], 0.2), RangeError);
assert.throws(() => plain.synchronize(1, 0, 0, 0), RangeError);
// The rejected configure() calls kept the gains of the constructor: plain drives as a new driver with them.
{
    const fresh = await createAiDriver(module, [0.5, 0, 0]);
    const moving = { position: [0, 0, 0], rotation: [1, 0, 0, 0], velocity: [3, 0, 0] };
    for (const d of [plain, fresh]) d.synchronize(0.5, 1.5, 0, 0, 0.1);
    assert.deepEqual(plain.advance(moving, 0.1), fresh.advance(moving, 0.1));
}
await assert.rejects(createAccDriver(module, path, { steeringJson: "{}", targetSpeed: 5, followingTime: 2, minDistance: 0, distance: 5 }), RangeError);
// A call to set() with one value keeps the others.
const cruise = await createAccDriver(module, path, { targetSpeed: 5, followingTime: 2, minDistance: 0, distance: 5 });
cruise.set({ targetSpeed: 6 });
cruise.set({ distance: 9 });
assert.throws(() => cruise.set({ followingTime: 0 }), RangeError);
// A rejected set() changes nothing, also the target speed ahead of the rejected time gap.
assert.throws(() => cruise.set({ targetSpeed: 50, followingTime: 0 }), RangeError);
const probe = { position: [0, 0, 0], rotation: [1, 0, 0, 0], velocity: [0, 0, 0] };
cruise.reset(probe);
const held = (await createAccDriver(module, path, { targetSpeed: 6, followingTime: 2, minDistance: 0, distance: 9 }));
held.reset(probe);
assert.deepEqual(cruise.advance(probe, 0, 0.1), held.advance(probe, 0, 0.1));
await assert.rejects(createAccDriver(module, path, { targetSpeed: 5, followingTime: 0, minDistance: 0, distance: 5 }), RangeError);
await assert.rejects(createHumanDriver(module, path, { maxWheelAngle: 0 }), RangeError);
await assert.rejects(createHumanDriver(module, path, { maxWheelAngle: 0.5, json: "{\"Preview Time\": \"x\"}" }), RangeError);
const human = await createHumanDriver(module, path, { maxWheelAngle: 0.5 });
const still = { position: [0, 0, 0], rotation: [1, 0, 0, 0], velocity: [0, 0, 0] };
assert.throws(() => human.advance(still, 1, [0, 0, 0], 0), RangeError);
assert.throws(() => human.advance(still, Number.NaN, [0, 0, 0], 0.1), RangeError);
assert.throws(() => human.advance(still, 1, [0, Infinity, 0], 0.1), RangeError);

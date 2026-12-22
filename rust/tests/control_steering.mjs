import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createAdaptiveSpeedController, createPathController } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const text = name => readFile(new URL(name, import.meta.url), "utf8");
const csv = await text("control-steering.csv");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
const XT_JSON = await text("../../data/vehicle/generic/driver/SteeringControllerXT.json");
const SR_JSON = await text("../../data/vehicle/hmmwv/SteeringControllerSR.json");
const SPEED_JSON = await text("../../data/vehicle/hmmwv/SpeedController.json");
const STANLEY_JSON = await text("control-stanley.json");
const PP_JSON = await text("control-pp.json");
const TOLERANCE = 1e-11;

const path = "6 9\n" + [
    [-30, 0, 0], [15, 0, 0.1], [45, 4.825, 0.1], [70, 4.825, 0.1], [95, 0.2, 0.1], [210, 0.2, 0.1],
].map(([x, y, z]) => [x, y, z, x - 25 / 3, y, z, x + 25 / 3, y, z].join(" ")).join("\n");
const circle = "12 3\n" + Array.from({ length: 12 }, (_, k) => {
    const a = k * Math.PI * 2 / 12;
    return [30 * Math.cos(a), 30 * Math.sin(a), 0].join(" ");
}).join("\n");

// The options of createPathController for one run of the CSV, as the C++ generator builds it.
function options(kind, run) {
    switch (kind) {
        case 1:
            if (run === 11) return { path, type: "xt", json: XT_JSON, maxWheelAngle: 0.4 };
            if (run >= 2) return { path: circle, type: "xt", closed: true, lookahead: 6, gains: [0.5, 0.8, 1.2, 0.6] };
            return run === 0 ? { path, type: "xt", lookahead: 5 }
                : { path, type: "xt", lookahead: 8, rear: true, gains: [0.6, 1.5, 0.5, 0.8], maxWheelAngle: 0.45 };
        case 2:
            return run === 11 ? { path, type: "sr", json: SR_JSON, maxWheelAngle: 0.5, axleSpace: 3 }
                : { path, type: "sr", gains: [0.05, 2], previewTime: 0.6, maxWheelAngle: 0.5, axleSpace: 3 };
        case 3:
            return { path: circle, type: "sr", closed: true, gains: [0.02, 1], previewTime: 0.5, maxWheelAngle: 0.6, axleSpace: 2.8 };
        case 4:
            return run === 11 ? { path, type: "stanley", json: STANLEY_JSON, maxWheelAngle: 0.5 }
                : { path, type: "stanley", lookahead: 4, rear: run === 1, gains: [0.8, run === 3 ? 0 : 0.05, 0.2],
                    deadZone: run === 1 ? 0.3 : 0, maxWheelAngle: 0.5 };
        case 5:
            return run === 11 ? { path, type: "pp", json: PP_JSON, maxWheelAngle: 0.5, wheelBase: 2.8 }
                : { path, type: "pp", lookahead: 4, gain: run === 0 ? 0.3 : 0.1, startSpeed: run === 0 ? 3 : 0,
                    maxWheelAngle: 0.5, wheelBase: 2.8 };
        default:
            throw new Error(`unknown kind ${kind}`);
    }
}

const frameOf = row => ({ position: row.slice(6, 9), rotation: row.slice(9, 13), velocity: row.slice(13, 16) });
const worst = new Array(7).fill(0);
const count = new Array(7).fill(0);
const near = (kind, label, actual, expected) => {
    const error = Math.abs(actual - expected);
    worst[kind] = Math.max(worst[kind], error);
    assert.ok(error < TOLERANCE, `${label}: ${actual} vs ${expected}`);
};

let controller = null;
let speed = null;
let compiledGap = 0;
for (const row of rows) {
    assert.equal(row.length, 24);
    const [kind, run, step] = row;
    const label = `kind ${kind} run ${run} step ${step}`;
    const frame = frameOf(row);
    count[kind] += 1;
    if (kind === 6) {
        if (step === 0) {
            const { path: _, ...rest } = {};
            speed = await createAdaptiveSpeedController(module,
                run === 11 ? { json: SPEED_JSON } : { gains: [0.5, 0.25, 0.125] });
            speed.reset({ position: [0, 0, 0], rotation: [1, 0, 0, 0], velocity: [1, 0, 0] });
        }
        const { output, speed: current } = speed.advance(frame,
            { targetSpeed: row[16], followingTime: row[17], minDistance: row[18], distance: row[19] }, row[5]);
        near(kind, `${label} output`, output, row[22]);
        near(kind, `${label} speed`, current, row[20]);
        continue;
    }
    if (step === 0) {
        const { path: p, ...rest } = options(kind, run);
        controller = await createPathController(module, p, rest);
    }
    if (row[3]) controller.reset(frame);
    const { sentinel, target, raw } = controller.advance(frame, row[4], row[5]);
    [...sentinel, ...target].forEach((value, i) => near(kind, `${label} point ${i}`, value, row[16 + i]));
    near(kind, `${label} output`, raw, row[22]);
    if (kind === 5) compiledGap = Math.max(compiledGap, Math.abs(row[22] - row[23]));
}
assert.ok(compiledGap > 1, "compiled and documented pure pursuit agree");
console.log(`${rows.length} rows; largest error per kind: XT ${worst[1].toExponential(1)} (${count[1]}), ` +
    `SR open ${worst[2].toExponential(1)} (${count[2]}), SR closed ${worst[3].toExponential(1)} (${count[3]}), ` +
    `Stanley ${worst[4].toExponential(1)} (${count[4]}), pure pursuit ${worst[5].toExponential(1)} (${count[5]}), ` +
    `speed ${worst[6].toExponential(1)} (${count[6]})`);

// Rejected construction and input.
await assert.rejects(createPathController(module, path, { type: "xt", gains: [1, 1, 1] }), RangeError);
await assert.rejects(createPathController(module, path, { type: "sr", json: XT_JSON }), RangeError);
await assert.rejects(createPathController(module, path, { type: "stanley", json: "{}" }), RangeError);
await assert.rejects(createPathController(module, path, { type: "pp", wheelBase: 0 }), RangeError);
await assert.rejects(createAdaptiveSpeedController(module, { gains: [0, Number.NaN, 0] }), RangeError);
await assert.rejects(createAdaptiveSpeedController(module, { json: XT_JSON }), RangeError);
await assert.rejects(createAdaptiveSpeedController(module, { gains: [1, 0, 0], json: SPEED_JSON, extra: 1 }), RangeError);
const guard = await createAdaptiveSpeedController(module, { gains: [1, 0, 0] });
const still = { position: [0, 0, 0], rotation: [1, 0, 0, 0], velocity: [0, 0, 0] };
guard.reset(still);
const limits = { targetSpeed: 5, followingTime: 2, minDistance: 0, distance: 8 };
assert.throws(() => guard.advance(still, { ...limits, followingTime: 0 }, 0.1), RangeError);
assert.throws(() => guard.advance(still, limits, 0), RangeError);
assert.throws(() => guard.advance({ ...still, velocity: [Number.NaN, 0, 0] }, limits, 0.1), RangeError);
assert.equal(guard.advance(still, { ...limits, distance: 0 }, 0.1).output, -1);

// Replay vehicle-speed-controller.csv (ChSpeedControllerPID) through Wasm.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSpeedController } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("vehicle-speed-controller.csv", import.meta.url), "utf8");
const lines = csv.trim().split("\n").map(line => line.split(","));
// Same bound as the native replay (relative above 1).
const TOL = 1e-11;

const controllers = [
    await createSpeedController(module, { json: '{ "Gains": { "Kp": 0.4, "Ki": 0.125, "Kd": 0.03125 } }' }),
    await createSpeedController(module),
];
controllers[1].setGains(0.8, -0.05, 0.02);
assert.equal(controllers[1].outputText(), null);

let steps = 0, worst = 0;
for (const fields of lines.filter(f => f[0] !== "9")) {
    const x = fields.map(Number);
    const pid = controllers[x[0]];
    const frame = { position: [x[1], -2, 0.5], rotation: x.slice(6, 10), velocity: x.slice(10, 13) };
    if (x[2] === 1) pid.reset(frame);
    if (x[0] === 0 && (x[1] === 5 || x[1] === 27)) pid.startDataCollection();
    if (x[0] === 0 && x[1] === 13) pid.stopDataCollection();
    const r = pid.advance(frame, x[13], x[4], x[5]);
    assert.equal(r.collecting, x[3] === 1);
    [r.output, r.speed, r.error, r.derivative, r.integral].forEach((a, j) => {
        const b = x[14 + j], err = Math.abs(a - b);
        assert.ok(err <= TOL * Math.max(Math.abs(b), 1), `row ${x[0]}/${x[1]}, field ${j}: ${a} vs ${b}`);
        worst = Math.max(worst, err);
    });
    ++steps;
}
assert.equal(steps, 82);
const log = lines.filter(f => f[0] === "9").map(f => f.slice(2).map(v => v + "\t").join(""));
assert.equal(log.length, 22);
assert.deepEqual(controllers[0].outputText().split("\n").slice(0, -1), log);

// Rejections keep the state.
const still = { position: [0, 0, 0], rotation: [1, 0, 0, 0], velocity: [2, 0, 0] };
const pid = await createSpeedController(module, { gains: [1, 0.5, 0.25] });
assert.equal(pid.outputText(), null);
pid.startDataCollection();
assert.equal(pid.outputText(), "");
const first = pid.advance(still, 3, 0, 0.1);
assert.throws(() => pid.advance(still, 3, 0.1, 0), RangeError);
assert.throws(() => pid.advance({ ...still, velocity: [NaN, 0, 0] }, 3, 0.1, 0.1), RangeError);
assert.throws(() => pid.setGains(Infinity, 0, 0), RangeError);
const again = pid.advance(still, 3, 0.1, 0.1);
assert.equal(again.integral, first.integral + 0.1);
await assert.rejects(createSpeedController(module, { json: '{"Gains": {"Kp": 1}}' }), RangeError);
await assert.rejects(createSpeedController(module, { gains: [NaN, 0, 0] }), RangeError);
// The log keeps at most 2^17 rows.
{
    const log = await createSpeedController(module, { gains: [1, 0, 0] });
    log.startDataCollection();
    for (let i = 0; i < 2 ** 17 + 3; ++i) log.advance(still, 1, i, 0.1);
    assert.equal(log.outputText().split("\n").length - 1, 2 ** 17);
}
console.log(`vehicle-speed-controller: ${steps} steps, ${log.length} log lines, largest error ${worst}`);

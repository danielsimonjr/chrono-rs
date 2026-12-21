// A steering loop driven by the live HMMWV reference frame. The C++ trace is
// compared after each tick. Neither steering nor poses come from the trace.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createLaneChangeMonitor, createPathSteering } from "../web/chrono.mjs";
import { vehicleBench } from "./common/vehicle_bench.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("vehicle-feedback.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 640);
const dt = 0.0005;
const { system, world, train, rack, base, corners } = await vehicleBench(module, true);
const path = "7 9\n" + [0, 0, .020, 0, -.018, 0, 0].map((y, i) => {
    const x = 4.75 + .25*i;
    return [x, y, 0, x - 1/12, y, 0, x + 1/12, y, 0].join(" ");
}).join("\n");
const pid = await createPathSteering(module, path, { lookahead: 5, gains: [.95, .125, .0078125] });
const monitor = await createLaneChangeMonitor(module, dt);
const point = world.referenceToCom(base).position;
point[0] -= 1.688965; // REF - half wheelbase, in chassis COM coordinates
let previous = 0, integral = 0, applied = 0, reversals = 0;
for (const [i, expected] of rows.entries()) {
    const reference = world.referenceFrame(base);
    const pose = { position: reference.position, rotation: reference.orientation };
    if (i === 0) pid.reset(pose);
    const next = pid.advance(pose, dt);
    const derivative = (next.error - previous) / dt;
    integral += (next.error + previous) * dt * .5;
    previous = next.error;
    const speed = world.directionToLocal(base, reference.velocity)[0];
    const lateral = world.directionToLocal(base, world.pointAcceleration(base, point))[1];
    const log = monitor.advance(speed, lateral, applied);
    world.setSteering(rack.actuator, applied);
    const torques = i < 320 ? [-30, -50, -40, -45] : [10, 20, 15, 12];
    const loads = corners.flatMap(({ wheel, shaft }, j) => {
        const force = world.wheelState(wheel).force;
        assert.ok(force[2] > 0);
        train.setTorque(shaft, torques[j]);
        return force;
    });
    system.step(dt);
    const forward = world.directionToWorld(base, [1, 0, 0]);
    const actual = [
        i + 1, world.time, applied, next.steering, next.error, derivative, integral, next.raw,
        ...next.sentinel, ...next.target, speed, lateral, log.meanSpeed, log.lateralAcceleration,
        log.steeringAngle, log.steeringRate, world.steeringState(rack.actuator).displacement,
        Math.atan2(forward[1], forward[0]), world.state(base).angularVelocity[2], ...loads,
    ];
    assert.equal(expected.length, 35);
    assert.equal(actual.length, 35);
    actual.forEach((v, j) => {
        const tolerance = j === 15 ? 1e-8 : j >= 23 ? 2e-5 : 1e-9;
        assert.ok(Math.abs(v - expected[j]) < tolerance, `step ${i+1} column ${j}: ${v} vs ${expected[j]}`);
    });
    if (applied * next.steering < 0) reversals++;
    applied = next.steering;
}
assert.equal(reversals, 2);

for (const dt of [NaN, 0, -.1, .25, Number.MIN_VALUE, "0.1"]) {
    await assert.rejects(createLaneChangeMonitor(module, dt), RangeError);
}
monitor.reset();
const first = monitor.advance(3, -2, .5);
for (const args of [[NaN, 2, 0], [2, Infinity, 0], [2, 1, 1.01], [2, 1, "1"]]) {
    assert.throws(() => monitor.advance(...args), RangeError);
}
const second = monitor.advance(4, 0, 0);
monitor.reset();
assert.deepEqual(monitor.advance(3, -2, .5), first);
assert.deepEqual(monitor.advance(4, 0, 0), second);
console.log("HMMWV feedback passed (640 steps, two steering reversals)");

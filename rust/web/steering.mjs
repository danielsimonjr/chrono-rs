// Sweep the HMMWV rack from center to left, then right and back to center.
// Each tie rod links the moving rack to the corresponding front upright.
import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { createShaftCoupledSystem } from "./chrono.mjs";

const bytes = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const steering = await readFile(process.argv[4] ?? new URL("HMMWV_RackPinion.json", import.meta.url), "utf8");
const suspension = await readFile(process.argv[5] ?? new URL("HMMWV_DoubleWishboneReducedFront.json", import.meta.url), "utf8");
const system = await createShaftCoupledSystem(bytes, [0, 0, 0]);
const { world } = system;
world.setJointSolver("bb");
const chassis = world.addBody({ mass: 1200, fixed: true });
const mount = [-0.250, 0, 0.054];
const rack = world.addSteering(chassis, steering, mount);
const axle = system.addReducedAxle(chassis, suspension, [0, 0, 0], [0, 0], rack.link);

const dt = 0.00025, degrees = 180 / Math.PI;
function command(i) {
    // Zero rack speed at the endpoints and each reversal.
    if (i <= 125) return 0.05 * (1 - Math.cos(Math.PI * i / 125));
    if (i <= 375) return 0.1 * Math.cos(Math.PI * (i - 125) / 250);
    return -0.05 * (1 + Math.cos(Math.PI * (i - 375) / 125));
}
function advance(scene, input) {
    scene.world.setSteering(rack.actuator, input);
    scene.step(dt);
}
function near(actual, expected, tolerance) {
    assert.ok(Math.abs(actual - expected) < tolerance, `expected ${expected}, got ${actual}`);
}

const { Tierod, Upright } = JSON.parse(suspension);
const delta = (a, b) => a.map((x, i) => x - b[i]);
const base = Tierod["Location Chassis"], tip = Tierod["Location Upright"];
const rodLength = Math.hypot(...delta(tip, base));
function heading(id, side) {
    const mirror = ([x, y, z]) => [x, side === 0 ? y : -y, z];
    const a = world.pointToWorld(rack.link, mirror(delta(base, mount)));
    const b = world.pointToWorld(axle.uprights[side], mirror(delta(tip, Upright.COM)));
    near(Math.hypot(...delta(b, a)), rodLength, 1e-5);
    // The axle direction is independent of spin about the spindle.
    const [x, y] = world.directionToWorld(id, [0, 1, 0]);
    return Math.atan2(-x, y) * degrees;
}

let replay, previous = 0;
console.log("time_s,steering_input,target_mm,rack_mm,rack_m_s,left_yaw_deg,right_yaw_deg");
for (let i = 0; i <= 500; i++) {
    const input = command(i);
    if (i) advance(system, input);
    if (replay) advance(replay, input);
    if (i === 200) {
        const checkpoint = system.checkpoint();
        if (process.argv[3]) await writeFile(process.argv[3], checkpoint, { flag: "wx" });
        replay = await createShaftCoupledSystem(bytes);
        replay.restore(checkpoint);
    }
    const state = world.steeringState(rack.actuator);
    // The pinion drives the link along chassis -Y for positive steering.
    const target = -0.1 * (50 / degrees) * input;
    near(state.input, input, 1e-12);
    near(state.target, target, 1e-12);
    near(state.displacement, target, 1e-8);
    near(state.velocity, (target - previous) / dt, 1e-6);
    near(world.state(rack.link).position[1], target, 1e-8);
    previous = target;
    if (i % 5 !== 0) continue;
    const [left, right] = axle.spindles.map(heading);
    if (i === 125) assert.ok(left > 0.5 && right > 0.5);
    if (i === 375) assert.ok(left < -0.5 && right < -0.5);
    if (replay) {
        assert.deepEqual(replay.world.steeringState(rack.actuator), state);
        for (const id of axle.spindles) assert.deepEqual(replay.world.state(id), world.state(id));
    }
    console.log([i * dt, input, 1000 * target, 1000 * state.displacement, state.velocity, left, right]
        .map(x => x.toFixed(10)).join(","));
}

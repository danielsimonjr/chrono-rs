// Sweep the HMMWV Pitman linkage on a fixed chassis with full front wishbones.
import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { createShaftCoupledSystem } from "./chrono.mjs";
import { steeringLaw } from "./steering-law.mjs";

const bytes = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const steering = await readFile(process.argv[4] ?? new URL("HMMWV_PitmanArm.json", import.meta.url), "utf8");
const suspension = await readFile(process.argv[5] ?? new URL("HMMWV_DoubleWishboneFront.json", import.meta.url), "utf8");
const system = await createShaftCoupledSystem(bytes, [0, 0, -9.81]);
const { world } = system;
world.setJointSolver("bb");
const chassis = world.addBody({ fixed: true });
const mount = [1.24498 - 1.688965, 0, 0.101322];
const rotation = [0.98699637, 0, 0.16074256, 0];
const pitman = world.addPitmanArm(chassis, steering, mount, rotation);
const axle = system.addDoubleWishbone(chassis, suspension, [0, 0, 0], [0, 0], pitman.link);

const dt = 0.0002, degrees = 180 / Math.PI;
function command(i) {
    // Half-cosine ramps give zero speed at both reversals and at center endpoints.
    if (i <= 100) return 0.1 * (1 - Math.cos(Math.PI * i / 100));
    if (i <= 300) return 0.2 * Math.cos(Math.PI * (i - 100) / 200);
    return -0.1 * (1 + Math.cos(Math.PI * (i - 300) / 100));
}
function advance(scene, input) {
    scene.world.setSteering(pitman.actuator, input);
    scene.step(dt);
}
function near(actual, expected, tolerance) {
    assert.ok(Math.abs(actual - expected) < tolerance, `expected ${expected}, got ${actual}`);
}
function heading(id) {
    const [x, y] = world.directionToWorld(id, [0, 1, 0]);
    return Math.atan2(-x, y) * degrees;
}

const spec = JSON.parse(steering);
const maxAngle = spec["Revolute Joint"]["Maximum Angle (deg)"] / degrees;
const delta = (a, b) => a.map((x, i) => x - b[i]);
const linkCOM = spec["Steering Link"].COM;
const idler = spec["Revolute-Spherical Joint"];
const armTip = spec["Universal Joint"].Location;
const linkTip = delta(armTip, linkCOM);
const armEye = delta(armTip, spec["Pitman Arm"].COM);
const idlerEye = delta(idler["Location Link"], linkCOM);
const idlerLength = Math.hypot(...delta(idler["Location Link"], idler["Location Chassis"]));
const idlerBase = world.pointToWorld(pitman.link, delta(idler["Location Chassis"], linkCOM));
const startX = world.directionToWorld(pitman.arm, [1, 0, 0]);
const startY = world.directionToWorld(pitman.arm, [0, 1, 0]);
const dot = (a, b) => a.reduce((s, x, i) => s + x * b[i], 0);

const law = steeringLaw(-maxAngle, dt);
let replay;
console.log("time_s,steering_input,target_deg,arm_deg,arm_rad_s,link_y_mm,left_yaw_deg,right_yaw_deg");
for (let i = 0; i <= 400; i++) {
    const input = command(i);
    if (i) advance(system, input), law.step(input);
    if (replay) advance(replay, input);
    if (i === 160) {
        const checkpoint = system.checkpoint();
        if (process.argv[3]) await writeFile(process.argv[3], checkpoint, { flag: "wx" });
        replay = await createShaftCoupledSystem(bytes);
        replay.restore(checkpoint);
    }
    if (i % 4 !== 0) continue;
    const state = world.steeringState(pitman.actuator);
    near(state.input, input, 1e-12);
    near(state.target, -maxAngle * input, 1e-12);
    near(state.displacement, law.angle, 1e-9);

    // Resolve the physical arm angle in its tilted mounting frame. Check
    // closure at the universal and the fixed length of the opposite idler.
    const axis = world.directionToWorld(pitman.arm, [1, 0, 0]);
    near(Math.atan2(dot(axis, startY), dot(axis, startX)), state.displacement, 1e-7);
    const arm = world.pointToWorld(pitman.arm, armEye);
    const link = world.pointToWorld(pitman.link, linkTip);
    const end = world.pointToWorld(pitman.link, idlerEye);
    near(Math.hypot(...delta(arm, link)), 0, 1e-5);
    near(Math.hypot(...delta(end, idlerBase)), idlerLength, 1e-5);
    const lateral = world.state(pitman.link).position[1];
    const [left, right] = axle.spindles.map(heading);
    if (i === 100 || i === 300) {
        const sign = Math.sign(state.target);
        assert.ok(sign * lateral > 0.01);
        assert.ok(-sign * left > 1 && -sign * right > 1);
    }
    if (replay) assert.deepEqual(replay.checkpoint(), system.checkpoint());
    console.log([i * dt, input, state.target * degrees, state.displacement * degrees,
        state.velocity, lateral * 1000, left, right].map(x => x.toFixed(10)).join(","));
}

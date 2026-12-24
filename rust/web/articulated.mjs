// Two free ACV chassis sections steer about their common hitch in zero gravity.
// With no external forces, their combined center of mass must stay at rest.
import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { createSystem } from "./chrono.mjs";
import { steeringLaw } from "./steering-law.mjs";

const bytes = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const readPart = (arg, name) => readFile(process.argv[arg] ?? new URL(name, import.meta.url), "utf8");
const world = await createSystem(bytes);
const front = world.addChassis(await readPart(4, "ACV_FrontChassis.json"));
const rearJSON = await readPart(5, "ACV_RearChassis.json");
const connector = await readPart(6, "ACV_Connector.json");
const { chassis: rear, actuator } = world.addRearChassis(front, rearJSON, connector);
const degrees = 180 / Math.PI;
const limit = JSON.parse(connector)["Maximum Steering Angle (deg)"] / degrees;
const start = world.massProperties();
assert.equal(start.mass, 4000);
const dt = 0.001;

function advance(scene, input) {
    scene.setSteering(actuator, input);
    scene.step(dt);
}
function distance(a, b) {
    return Math.hypot(...a.map((x, i) => x - b[i]));
}
function near(actual, expected, tolerance) {
    assert.ok(Math.abs(actual - expected) < tolerance, `expected ${expected}, got ${actual}`);
}
near(distance(start.center, [-1, 0, 0.4]), 0, 1e-10);

const law = steeringLaw(-limit, dt, { rate: false });
let replay;
console.log("time_s,input,target_deg,angle_deg,rate_rad_s,front_x_m,rear_x_m,hitch_y_m,hitch_gap_m,com_drift_m");
for (let i = 0; i <= 2000; i++) {
    // Cubing the sine brings the drive smoothly to rest at both endpoints.
    const input = 0.8 * Math.sin(Math.PI * i / 1000) ** 3;
    if (i) advance(world, input), law.step(input);
    if (replay) advance(replay, input);
    if (i === 800) {
        const saved = world.checkpoint();
        if (process.argv[3]) await writeFile(process.argv[3], saved, { flag: "wx" });
        replay = await createSystem(bytes);
        replay.restore(saved);
    }
    if (i % 20 !== 0) continue;
    const state = world.steeringState(actuator);
    near(state.input, input, 1e-12);
    near(state.target, -limit * input, 1e-12);
    near(state.displacement, law.angle, 1e-9);
    // Both ACV inertia tensors are diagonal in their chassis frames. Project
    // the rear forward axis into the front frame even when the pair tilts.
    const rearX = world.directionToWorld(rear.body, [1, 0, 0]);
    const [x, y] = world.directionToLocal(front.body, rearX);
    near(Math.atan2(y, x), state.displacement, 1e-6);
    const a = world.pointToWorld(front.body, front.rear);
    const b = world.pointToWorld(rear.body, rear.front);
    const gap = distance(a, b);
    const drift = distance(world.massProperties().center, start.center);
    near(gap, 0, 1e-5);
    near(drift, 0, 1e-9);
    if (i === 500 || i === 1500) assert.ok(a[1] * input < -0.05);
    if (replay) assert.deepEqual(replay.checkpoint(), world.checkpoint());
    console.log([i * dt, input, state.target * degrees, state.displacement * degrees, state.velocity,
        world.state(front.body).position[0], world.state(rear.body).position[0], a[1], gap, drift]
        .map(value => value.toFixed(12)).join(","));
}

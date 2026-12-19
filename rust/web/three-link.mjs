// Polaris rear suspension test rig. Compare both sides as an upward force
// pulse at the left spindle twists the two halves of the antiroll bar.
import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { createShaftCoupledSystem } from "./chrono.mjs";

const bytes = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const suspension = await readFile(process.argv[4] ?? new URL("Polaris_Rear_TrailingArm.json", import.meta.url), "utf8");
const antiroll = await readFile(process.argv[5] ?? new URL("Polaris_Antirollbar.json", import.meta.url), "utf8");
const system = await createShaftCoupledSystem(bytes, [0, 0, -9.81]);
const { world } = system;
world.setJointSolver("bb");
const chassis = world.addBody({ fixed: true });
// Rear subsystem mounting points from Polaris.json.
const barMount = [-1.999488, 0, 0.4318];
const axle = system.addThreeLinkIRS(chassis, suspension, [0, 0, 0.07], [0, 0]);
const bar = world.addAntirollBar(chassis, axle.arms, antiroll, barMount);

function near(actual, expected, tolerance) {
    assert.ok(Math.abs(actual - expected) < tolerance, `expected ${expected}, got ${actual}`);
}
const { Arm, Droplink } = JSON.parse(antiroll);
// The Polaris suspension file includes line comments next to its free length.
const { Spring, Shock, Spindle } = JSON.parse(suspension.replace(/\/\/.*$/gm, ""));
near(axle.track, 2 * Spindle.COM[1], 1e-12);

// Each fixed-length droplink joins a bar tip to the moving trailing arm.
// Store its lower eye in arm coordinates before the first step.
const lower = axle.arms.map((id, i) => world.pointToLocal(id, [
    barMount[0] + Arm.Width, (i === 0 ? 1 : -1) * Arm.Length, barMount[2] + Droplink.Height,
]));
function measure(id, i) {
    const top = world.pointToWorld(bar.arms[i], [Arm.Width, (i === 0 ? 1 : -1) * Arm.Length / 2, 0]);
    const bottom = world.pointToWorld(axle.arms[i], lower[i]);
    near(Math.hypot(...top.map((x, j) => x - bottom[j])), Math.abs(Droplink.Height), 1e-5);
    const spring = world.springState(axle.springs[i]);
    const shock = world.springState(axle.shocks[i]);
    // This suspension shares both spring and shock eyes.
    near(spring.length, shock.length, 1e-10);
    near(spring.velocity, shock.velocity, 1e-10);
    near(spring.force, Spring["Spring Coefficient"] * (Spring["Free Length"] - spring.length), 1e-7);
    near(shock.force, -Shock["Damping Coefficient"] * shock.velocity, 1e-7);
    const [x, , z] = world.directionToWorld(bar.arms[i], [0, 0, 1]);
    return { height: world.state(id).position[2], spring: spring.force, shock: shock.force,
        angle: Math.atan2(x, z) * 180 / Math.PI };
}

const dt = 0.0001;
function advance(scene, load) {
    scene.world.applyForce(axle.spindles[0], [0, 0, load]);
    scene.step(dt);
}
let replay;
console.log("time_s,left_load_N,left_z_m,right_z_m,left_spring_N,right_spring_N," +
    "left_shock_N,right_shock_N,left_bar_deg,right_bar_deg,twist_deg");
for (let i = 0; i <= 320; i++) {
    const load = i > 80 && i <= 240 ? 2500 : 0;
    if (i) advance(system, load);
    if (replay) advance(replay, load);
    if (i === 120) {
        const saved = system.checkpoint();
        if (process.argv[3]) await writeFile(process.argv[3], saved, { flag: "wx" });
        replay = await createShaftCoupledSystem(bytes);
        replay.restore(saved);
    }
    if (i % 4 !== 0) continue;
    const [left, right] = axle.spindles.map(measure);
    const twist = right.angle - left.angle;
    if (i <= 80) {
        near(left.height, right.height, 1e-6);
        near(twist, 0, 1e-4);
    }
    if (i === 240) {
        assert.ok(left.height > right.height + 0.001);
        assert.ok(left.spring > right.spring);
        assert.ok(twist > 0.1);
    }
    if (replay) assert.deepEqual(system.checkpoint(), replay.checkpoint());
    console.log([i * dt, load, left.height, right.height, left.spring, right.spring,
        left.shock, right.shock, left.angle, right.angle, twist].map(x => x.toFixed(10)).join(","));
}

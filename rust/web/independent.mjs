// Compare two independent front suspensions under identical steering and
// left-spindle loads. The fixed test stands are three metres apart.
import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { join } from "node:path";
import { createShaftCoupledSystem } from "./chrono.mjs";
import { steeringLaw } from "./steering-law.mjs";

const bytes = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const part = (dir, file) => readFile(process.argv[4] ? join(process.argv[4], dir, file)
    : new URL(file, import.meta.url), "utf8");
const pitman = await part("steering", "PitmanArm.json");
const sim = await createShaftCoupledSystem(bytes, [0, 0, -9.81]);
const { world } = sim;
world.setJointSolver("bb");

async function stand(y, file, install) {
    // Both generic vehicle manifests use these front axle and steering mounts.
    const base = world.addBody({ fixed: true, position: [0, y, 0] });
    const steering = world.addPitmanArm(base, pitman, [1.1, 0, -0.4], [0.98699637, 0, 0.16074256, 0]);
    const json = await part("suspension", file);
    const axle = install(base, json, [1.25, 0, -0.21], [0, 0], steering.link);
    const { Spring, Shock } = JSON.parse(json);
    return { axle, steering, Spring, Shock };
}
const rigs = [
    await stand(0, "MacPhersonStrut.json", sim.addMacPhersonStrut),
    await stand(3, "MultiLink.json", sim.addMultiLink),
];
const dt = 0.0001;
function advance(scene, input, load) {
    for (const { axle, steering } of rigs) {
        scene.world.setSteering(steering.actuator, input);
        scene.world.applyForce(axle.spindles[0], [0, 0, load]);
    }
    scene.step(dt);
}
function near(actual, expected, tolerance) {
    assert.ok(Math.abs(actual - expected) < tolerance, `expected ${expected}, got ${actual}`);
}
function measure({ axle, steering, Spring, Shock }) {
    const angle = world.steeringState(steering.actuator).displacement;
    near(angle, law.angle, 1e-9);
    const spring = world.springState(axle.springs[0]);
    const shock = world.springState(axle.shocks[0]);
    near(spring.force, Spring["Spring Coefficient"] * (Spring["Free Length"] - spring.length), 1e-7);
    near(shock.force, -Shock["Damping Coefficient"] * shock.velocity, 1e-7);
    const [left, right] = axle.spindles.map(id => world.state(id).position[2]);
    const [x, y] = world.directionToWorld(axle.spindles[0], [0, 1, 0]);
    return [1000 * (left - right), Math.atan2(-x, y) * 180 / Math.PI, spring.force, shock.force];
}

const law = steeringLaw(-Math.PI / 6, dt);
let replay;
console.log("time_s,input,left_load_N,strut_delta_z_mm,strut_yaw_deg,strut_spring_N,strut_damper_N," +
    "multi_delta_z_mm,multi_yaw_deg,multi_spring_N,multi_damper_N");
for (let i = 0; i <= 240; i++) {
    const input = 0.08 * Math.sin(Math.PI * i / 240) ** 2;
    const load = i > 40 && i <= 180 ? 3500 : 0;
    if (i) advance(sim, input, load), law.step(input);
    if (replay) advance(replay, input, load);
    if (i === 96) {
        const saved = sim.checkpoint();
        if (process.argv[3]) await writeFile(process.argv[3], saved, { flag: "wx" });
        replay = await createShaftCoupledSystem(bytes);
        replay.restore(saved);
    }
    if (i % 4 !== 0) continue;
    const values = rigs.map(measure);
    for (const [height, yaw] of values) {
        if (i === 120) assert.ok(yaw > 0.5);
        if (i === 180) assert.ok(height > 0.2);
    }
    if (replay) assert.deepEqual(replay.checkpoint(), sim.checkpoint());
    console.log([i * dt, input, load, ...values.flat()].map(v => v.toFixed(10)).join(","));
}

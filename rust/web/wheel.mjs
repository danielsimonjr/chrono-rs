// Single-wheel flat-road test based on demo_VEH_WheelTestRig.cpp. The
// spindle starts rolling with downward velocity, then brakes for 150 ms.
import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { createSystem } from "./chrono.mjs";

const bytes = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const rim = await readFile(process.argv[4] ?? new URL("HMMWV_Wheel.json", import.meta.url), "utf8");
const tire = await readFile(process.argv[5] ?? new URL("HMMWV_FialaTire.json", import.meta.url), "utf8");
const world = await createSystem(bytes, [0, 0, -9.81]);
const spindle = world.addBody({ mass: 343.6, position: [0, 0, 0.45] });
world.setInertia(spindle, [2, 2, 2]);
world.setVelocity(spindle, [12, 0, -0.6]);
world.setAngularVelocity(spindle, [0, 12 / 0.45, 0]);
const wheel = world.addWheel(spindle, rim, tire);
world.setWheelRoad(wheel, [0, 0, 0], [0, 0, 1], 0.8);

// First 40 mm of the HMMWV tire's force curve at 5 mm intervals.
// The curve takes precedence over the linear stiffness in the JSON.
const loads = [0, 585, 1286, 2352, 3477, 4798, 6190, 7540, 9027];
const dt = 0.00025;
function near(actual, expected) {
    assert.ok(Math.abs(actual - expected) < 1e-7, `expected ${expected}, got ${actual}`);
}
function advance(scene, brake) {
    scene.applyTorque(spindle, [0, brake, 0]);
    scene.step(dt);
}

let replay;
console.log("time_s,height_m,vx_m_s,vz_m_s,omega_rad_s,depth_m,slip,brake_Nm,fx_N,fz_N,my_Nm");
for (let i = 0; i <= 2400; i++) {
    const state = world.wheelState(wheel);
    const { depth, omega, force, moment } = state;
    const height = state.position[2], [vx, , vz] = state.velocity;
    const slip = (omega * height - vx) / vx;
    const brake = i >= 1200 && i < 1800 ? -1850 : 0;
    near(depth, 0.47 - height);
    assert.ok(depth > 0 && depth < 0.04 && vx > 0.5 && omega > 0);
    const p = depth / 0.005, j = Math.floor(p);
    const normal = loads[j] + (p - j) * (loads[j + 1] - loads[j]) - 7500 * vz;
    near(force[2], normal);
    near(force[1], 0);
    // At positive rolling speed the ISO Y moment combines the tangential
    // force at the road and the tire's rolling resistance moment.
    near(moment[1], -height * force[0] - 0.015 * normal);
    if (i === 0) near(slip, 0);
    if (i === 200) assert.ok(depth > 0.035);
    if (i === 800) assert.ok(depth < 0.018);
    if (i === 1800) assert.ok(slip < -0.1 && force[0] < -3000);
    if (i === 2400) assert.ok(Math.abs(slip) < 0.001);

    if (i === 1500) {
        const checkpoint = world.checkpoint();
        if (process.argv[3]) await writeFile(process.argv[3], checkpoint, { flag: "wx" });
        replay = await createSystem(bytes);
        replay.restore(checkpoint);
    }
    if (i % 10 === 0) {
        if (replay) assert.deepEqual(replay.wheelState(wheel), state);
        console.log([i * dt, height, vx, vz, omega, depth, slip, brake, force[0], force[2], moment[1]]
            .map(value => value.toFixed(10)).join(","));
    }
    if (i === 2400) break;
    advance(world, brake);
    if (replay) advance(replay, brake);
    // Wheel and tire add 56.4 kg of mass and 7.3143 kg m² about local Y.
    const next = world.state(spindle);
    near(next.velocity[0], vx + dt * force[0] / 400);
    near(next.velocity[2], vz + dt * (normal / 400 - 9.81));
    near(next.angularVelocity[1], omega + dt * (brake + moment[1]) / 9.3143);
}

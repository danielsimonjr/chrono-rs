// A loaded HMMWV front hub slides, locks, then releases under reverse drive.
// Opposing torque changes sign when the wheel spins backwards.
import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { createSystem } from "./chrono.mjs";

const bytes = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const json = await readFile(process.argv[4] ?? new URL("HMMWV_BrakeSimple_Front.json", import.meta.url), "utf8");
const world = await createSystem(bytes, [0, 0, 0]);
const base = world.addBody({ fixed: true });
const wheel = world.addBody({ mass: 50 });
const inertia = 10, dt = 0.005;
world.setInertia(wheel, [6, inertia, 6]);
world.setAngularVelocity(wheel, [0, 30, 0]);
const hub = world.addRevolute(base, wheel, [0, 0, 0], [0, 1, 0]);
const brake = world.addSimpleBrake(hub, json, true);

function near(actual, expected) {
    assert.ok(Math.abs(actual - expected) < 1e-7, `expected ${expected}, got ${actual}`);
}
function advance(scene, load, pedal) {
    scene.setBraking(brake, pedal);
    scene.applyTorque(wheel, [0, load, 0]);
    scene.step(dt);
}

let replay, speed = 30;
console.log("time_s,modulation,locked,capacity_Nm,drive_Nm,brake_Nm,wheel_rad_s,expected_rad_s,kinetic_J");
for (let i = 1; i <= 200; i++) {
    const load = i <= 120 ? 200 : -200;
    const pedal = i <= 72 ? 0.25 : i <= 120 ? 1 : i <= 160 ? 0 : 0.075;
    advance(world, load, pedal);
    if (replay) advance(replay, load, pedal);

    const state = world.brakeState(brake);
    const effort = world.driveReaction(brake);
    const omega = world.state(wheel).angularVelocity[1];
    const locked = pedal > 0.99;
    near(state.modulation, pedal);
    near(state.capacity, 4000 * pedal);
    assert.equal(state.locked, locked);
    // A locked hub removes the incoming angular momentum in one step,
    // then supplies exactly the reaction needed to balance the drive.
    const reaction = locked ? -inertia * speed / dt - load : (speed > 0 ? -1 : 1) * state.capacity;
    speed = locked ? 0 : speed + dt * (load + reaction) / inertia;
    near(effort, reaction);
    near(omega, speed);
    const energy = world.kineticEnergy(wheel);
    near(energy, 0.5 * inertia * speed ** 2);
    console.log([i * dt, pedal, Number(locked), state.capacity, load, effort, omega, speed, energy]
        .map(value => value.toFixed(9)).join(","));

    if (i === 100) {
        const checkpoint = world.checkpoint();
        if (process.argv[3]) await writeFile(process.argv[3], checkpoint, { flag: "wx" });
        replay = await createSystem(bytes, [0, 0, 0]);
        replay.restore(checkpoint);
        assert.deepEqual(replay.brakeState(brake), state);
    }
    if (replay) assert.deepEqual(replay.checkpoint(), world.checkpoint());
}

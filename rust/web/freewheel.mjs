// Two identical rotors coast forward before the same torque tries to reverse
// them. A jamming clutch stops at the peak angle, a ratchet at the last tooth.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShaftSystem } from "./chrono.mjs";

const bytes = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const train = await createShaftSystem(bytes);
const housing = train.addShaft({ inertia: 1, fixed: true });
const inertia = 1, speed = 2, torque = -20, dt = 0.005;
const teeth = 24, pitch = 2 * Math.PI / teeth;
const rotors = ["jamming", "ratchet"].map(mode => {
    const shaft = train.addShaft({ inertia, speed });
    const link = train.addFreewheel(shaft, housing, mode === "ratchet" ? { teeth } : { pitch: 0 });
    return { mode, shaft, link };
});

// Sum the end-of-step velocities before engagement. The braking interval
// has exactly 20 steps to zero speed, so its last two angles coincide.
const coast = 60, stop = coast + Math.round(-speed * inertia / (torque * dt));
function freeAngle(step) {
    const n = Math.max(0, step - coast);
    return speed * dt * step + 0.5 * torque / inertia * dt ** 2 * n * (n + 1);
}
const peak = freeAngle(stop);
const tooth = Math.floor(peak / pitch) * pitch;
function expected(step, mode) {
    if (step <= stop) return freeAngle(step);
    return mode === "jamming" ? peak : Math.max(tooth, freeAngle(step));
}
function near(actual, expected) {
    assert.ok(Math.abs(actual - expected) < 1e-7, `expected ${expected}, got ${actual}`);
}

console.log("time_s,mode,applied_Nm,angle_rad,expected_rad,speed_rad_s,record_rad,gap_rad,reaction_Nm");
for (let step = 1; step <= 140; step++) {
    if (step === coast + 1) {
        for (const { shaft } of rotors) train.setTorque(shaft, torque);
    }
    train.step(dt);
    const applied = step > coast ? torque : 0;
    for (const { mode, shaft, link } of rotors) {
        const state = train.state(shaft);
        const { record, gap } = train.freewheelState(link);
        const reaction = train.reaction(link);
        const angle = expected(step, mode);
        const previous = expected(step - 1, mode);
        const omega = (angle - previous) / dt;
        const priorSpeed = step === 1 ? speed : (previous - expected(step - 2, mode)) / dt;
        const maximum = freeAngle(Math.min(step, stop));
        near(state.angle, angle);
        near(state.speed, omega);
        near(record, maximum);
        near(gap, mode === "jamming" ? 0 : angle - Math.floor(maximum / pitch) * pitch);
        // Angular impulse also checks the brief arrest at the tooth flank.
        near(reaction, inertia * (omega - priorSpeed) / dt - applied);
        assert.ok(reaction >= -1e-8);
        console.log([step * dt, mode, applied, state.angle, angle, state.speed, record, gap, reaction]
            .map(value => typeof value === "number" ? value.toFixed(9) : value).join(","));
    }
}

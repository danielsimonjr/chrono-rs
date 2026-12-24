// Two freely spinning rotors exchange energy through a damped torsion spring.
import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { createShaftSystem } from "./chrono.mjs";

const bytes = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const train = await createShaftSystem(bytes);
const ia = 2, ib = 3, drift = 0.6, rest = 0.15, amplitude = 0.5;
const stiffness = 120, damping = 2.4, dt = 0.001;
const a = train.addShaft({ inertia: ia, angle: amplitude, speed: drift });
const b = train.addShaft({ inertia: ib, angle: -rest, speed: drift });
const link = train.addTorsion(a, b, stiffness, damping, rest);
if (process.argv[3]) await writeFile(process.argv[3], train.checkpoint(), { flag: "wx" });

// The relative twist obeys J q'' + c q' + k q = 0. Backward Euler maps
// each continuous eigenvalue lambda to the multiplier 1 / (1 - dt * lambda).
const reduced = ia * ib / (ia + ib);
const decay = damping / (2 * reduced);
const omega = Math.sqrt(stiffness / reduced - decay ** 2);
const scale = 1 / Math.hypot(1 + dt * decay, dt * omega);
const phase = Math.atan2(dt * omega, 1 + dt * decay);
function near(actual, expected) {
    assert.ok(Math.abs(actual - expected) < 1e-8, `expected ${expected}, got ${actual}`);
}

let previous;
console.log("time_s,angle_a_rad,angle_b_rad,speed_a_rad_s,speed_b_rad_s,twist_rad,rate_rad_s,torque_Nm,energy_J,loss_W");
for (let i = 0; i <= 3000; i++) {
    if (i) train.step(dt);
    const x = train.state(a), y = train.state(b), s = train.torsionState(link);
    const envelope = amplitude * scale ** i;
    const twist = envelope * (Math.cos(i * phase) + decay / omega * Math.sin(i * phase));
    const rate = -envelope * stiffness / (reduced * omega) * Math.sin(i * phase);
    near(s.twist, twist);
    near(s.rate, rate);
    near(s.torque, -stiffness * twist - damping * rate);
    near(s.energy, 0.5 * stiffness * twist ** 2);
    near(s.lossPower, damping * rate ** 2);
    near(x.angle - y.angle, rest + twist);
    near(x.speed - y.speed, rate);
    near(ia * x.speed + ib * y.speed, (ia + ib) * drift);
    if (previous) {
        // Separate viscous dissipation from backward Euler's numerical loss.
        const decrease = previous.energy - s.energy + 0.5 * reduced * (previous.rate ** 2 - s.rate ** 2);
        const numerical = 0.5 * (reduced * (s.rate - previous.rate) ** 2
            + stiffness * (s.twist - previous.twist) ** 2);
        near(decrease, dt * s.lossPower + numerical);
        near(train.reaction(link), s.torque);
    }
    previous = s;
    if (i % 10 === 0) {
        console.log([i * dt, x.angle, y.angle, x.speed, y.speed, s.twist, s.rate, s.torque, s.energy, s.lossPower]
            .map(value => value.toFixed(10)).join(","));
    }
}

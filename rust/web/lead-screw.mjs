// Back-drive two frictionless screws with the same axial thrust.
// Reversing the thread reverses the spin while preserving axial travel.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "./chrono.mjs";

const bytes = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const mass = 2, inertia = 0.01, thrust = 100, dt = 0.001;
const tau = 2 * Math.PI;
console.log("lead_m_rev,time_s,turns,travel_m,exact_travel_m,speed_m_s,spin_rad_s,exact_spin_rad_s");
for (const lead of [0.02, -0.02]) {
    const scene = await createSystem(bytes, [0, 0, 0]);
    const housing = scene.addBody({ fixed: true });
    const screw = scene.addBody({ mass });
    scene.setInertia(screw, [0.02, 0.02, inertia]);
    scene.addScrew(housing, screw, [0, 0, 0], [0, 0, 1], lead);
    scene.addLoad(screw, { force: [0, 0, thrust] });

    // With z = h * angle, the reflected translational inertia is m h²
    // and virtual work gives a constant generalized torque F h.
    const h = lead / tau;
    const alpha = thrust * h / (inertia + mass * h ** 2);
    let angle = 0, previous = 0;
    for (let i = 0; i <= 1000; i++) {
        if (i) scene.step(dt);
        const t = scene.time;
        const { position, velocity, angularVelocity } = scene.state(screw);
        const [x, y] = scene.directionToWorld(screw, [1, 0, 0]);
        const phase = Math.atan2(y, x);
        // Unwrap the measured marker direction across multiple turns.
        angle += Math.atan2(Math.sin(phase - previous), Math.cos(phase - previous));
        previous = phase;

        const spin = alpha * t;
        const exactTravel = h * alpha * t ** 2 / 2;
        // Semi-implicit Euler integrates the end-of-step velocity. For
        // constant acceleration the resulting position bias is v(t) dt / 2.
        const travel = exactTravel + h * spin * dt / 2;
        assert.ok(Math.abs(angularVelocity[2] - spin) < 1e-7);
        assert.ok(Math.abs(velocity[2] - h * spin) < 1e-8);
        assert.ok(Math.abs(position[2] - travel) < 1e-8);
        assert.ok(Math.abs(position[2] - h * angle) < 1e-8);
        assert.ok(Math.hypot(position[0], position[1], angularVelocity[0], angularVelocity[1]) < 1e-10);
        if (i % 10 === 0) {
            console.log([lead, t, angle / tau, position[2], exactTravel, velocity[2], angularVelocity[2], spin]
                .map(value => value.toFixed(10)).join(","));
        }
    }
    assert.ok(Math.sign(lead) * angle > 2 * tau);
}

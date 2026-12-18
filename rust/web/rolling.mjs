// A solid sphere starts sliding without spin. Compare the transition to
// rolling with a second sphere on an otherwise identical frictionless floor.
import { readFile } from "node:fs/promises";
import { createDem } from "./chrono.mjs";

const bytes = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const radius = 0.1, mass = 0.5, stiffness = 5e6, g = 9.81;
const dt = 0.0001, initialSpeed = 1.5;
const friction = { coefficient: 0.35, stiffness: 1e7, damping: 4000 };
// Balance the Hertz wall force k δ sqrt(δ/R) against the weight. The
// moment arm is the center-to-plane distance, slightly less than R.
const overlap = (mass * g * Math.sqrt(radius) / stiffness) ** (2 / 3);
const arm = radius - overlap;
const inertia = 0.4 * mass * radius ** 2;
const config = {
    radius, mass, stiffness, damping: 1000, gravity: [0, 0, -g],
    min: [-1, -1, 0], max: [1, 1, 1],
    particles: [{ position: [0, 0, arm], velocity: [initialSpeed, 0, 0] }],
};
const rolling = await createDem(bytes, { ...config, friction });
const smooth = await createDem(bytes, config);

// A braking impulse J reduces slip v - arm*omega by J times this factor.
// Once slip vanishes, angular momentum about the contact fixes the speed.
const inverseMass = 1 / mass + arm ** 2 / inertia;
const rollingSpeed = initialSpeed - initialSpeed / (mass * inverseMass);
const limit = friction.coefficient * mass * g;
const drag = Math.sqrt(overlap / radius) * (dt * friction.stiffness + friction.damping * mass);
// Under Coulomb saturation the slip decreases linearly. Below the force
// limit the explicit velocity updates give an exact geometric decay.
const decrement = dt * inverseMass * limit;
const saturatedSteps = Math.ceil((initialSpeed - limit / drag) / decrement);
function expectedSlip(step) {
    const capped = Math.min(step, saturatedSteps);
    return (initialSpeed - capped * decrement) * (1 - dt * inverseMass * drag) ** (step - capped);
}

let maxSlipError = 0, maxMomentumError = 0, maxSmoothError = 0, finalSpeed;
console.log("time_s,speed_m_s,spin_rad_s,slip_m_s,analytic_slip_m_s,rolling_speed_m_s,frictionless_speed_m_s");
for (let i = 0; i <= 2400; i += 10) {
    if (i) {
        await rolling.step(dt, 10);
        await smooth.step(dt, 10);
    }
    const { position, velocity: [speed, vy, vz] } = rolling.particle(0);
    const spin = rolling.angularVelocity(0)[1];
    const slip = speed - arm * spin;
    const expected = expectedSlip(i);
    const control = smooth.particle(0);
    maxSmoothError = Math.max(maxSmoothError, Math.abs(control.velocity[0] - initialSpeed),
        Math.hypot(...smooth.angularVelocity(0)));
    maxSlipError = Math.max(maxSlipError, Math.abs(slip - expected));
    maxMomentumError = Math.max(maxMomentumError, Math.abs(inertia * spin + mass * arm * (speed - initialSpeed)));
    if (!(Math.abs(position[2] - arm) < 1e-9 && Math.hypot(vy, vz) < 1e-9)) {
        throw new Error("Sphere lost normal force balance");
    }
    finalSpeed = speed;
    console.log([rolling.time, speed, spin, slip, expected, rollingSpeed, control.velocity[0]].join(","));
}
rolling.dispose();
smooth.dispose();
console.error(JSON.stringify({ finalSpeed, rollingSpeed, maxSlipError, maxMomentumError, maxSmoothError }));
if (!(Math.abs(finalSpeed - rollingSpeed) < 1e-9 && maxSlipError < 1e-9
    && maxMomentumError < 1e-10 && maxSmoothError < 1e-10)) {
    throw new Error("Rolling speed, slip, angular momentum or frictionless control failed");
}

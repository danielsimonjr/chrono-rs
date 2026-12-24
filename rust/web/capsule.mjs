// A uniform capsule drops onto a flat floor and slides into steady rolling.
// Run with Node and redirect stdout to a CSV file to inspect the transition.
import { readFile } from "node:fs/promises";
import { createSystem } from "./chrono.mjs";

const bytes = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const gravity = 9.81;
const world = await createSystem(bytes, [0, 0, -gravity]);
// The closed form is that of the linear penalty law, not the default ChSystemNSC contact.
world.setSpringDamper();
world.setFriction(0.3, 0.1);
world.addBody({ fixed: true, position: [0, 0, -0.1], box: [12, 2, 0.2] });

const mass = 0.5, radius = 0.1, height = 0.4, initialSpeed = 2;
const body = world.addBody({ mass, position: [0, 0, radius + 0.01], capsule: [radius, height] });
// Rotate the local Z axis onto world Y, perpendicular to the motion.
world.setOrientation(body, [Math.SQRT1_2, -Math.SQRT1_2, 0, 0]);
world.setVelocity(body, [initialSpeed, 0, 0]);

// The hemispherical ends together have the axial inertia of a solid sphere.
// A horizontal friction impulse J gives m(v0 - v) = J and Iω = RJ.
// At rolling, v = Rω. The result is independent of the time spent sliding.
const cylinderMass = mass * height / (height + 4 * radius / 3);
const inertia = (0.5 * cylinderMass + 0.4 * (mass - cylinderMass)) * radius ** 2;
const rollingSpeed = initialSpeed / (1 + inertia / (mass * radius ** 2));

// Parallel contact creates two witnesses. Each default contact spring
// supports half the weight at equilibrium.
const contactStiffness = 1e4;
const settledHeight = radius - mass * gravity / (2 * contactStiffness);
const dt = 0.0002;
let maxSpeedError = 0, maxSlip = 0, maxHeightError = 0, maxVerticalSpeed = 0;
console.log("time_s,x_m,z_m,vx_m_s,vz_m_s,omega_y_rad_s,slip_m_s,rolling_target_m_s");
for (let i = 0; i <= 10000; i++) {
    if (i) world.step(dt);
    if (i % 25 !== 0) continue;
    const { position: [x, , z], velocity: [vx, , vz], angularVelocity: [, omega] } = world.state(body);
    const slip = vx - radius * omega;
    console.log([world.time, x, z, vx, vz, omega, slip, rollingSpeed].map(v => v.toFixed(10)).join(","));
    if (i >= 7500) {
        maxSpeedError = Math.max(maxSpeedError, Math.abs(vx - rollingSpeed));
        maxSlip = Math.max(maxSlip, Math.abs(slip));
        maxHeightError = Math.max(maxHeightError, Math.abs(z - settledHeight));
        maxVerticalSpeed = Math.max(maxVerticalSpeed, Math.abs(vz));
    }
}
console.error(JSON.stringify({ rollingSpeed, settledHeight, maxSpeedError, maxSlip, maxHeightError, maxVerticalSpeed }));
// Compliant contact allows a small static indentation under the weight.
if (!(maxSpeedError < 1e-5 && maxSlip < 1e-5 && maxHeightError < 1e-6 && maxVerticalSpeed < 1e-4)) {
    throw new Error("Capsule failed to settle at the expected rolling speed");
}

// A reversing reduction gear spins a tilted rigid flywheel up and back down.
// The bearing axis is in world coordinates, the shaft coupling uses local Z.
import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { createShaftCoupledSystem } from "./chrono.mjs";

const bytes = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const system = await createShaftCoupledSystem(bytes);
const { world, train } = system;
const tilt = Math.PI / 3, s = Math.sin(tilt), c = Math.cos(tilt);
const axis = [s, 0, c], center = [0, 0, 0], wheelInertia = 1.5;
const base = world.addBody({ fixed: true });
const wheel = world.addBody({ mass: 12 });
world.setInertia(wheel, [0.8, 0.8, wheelInertia]);
world.setOrientation(wheel, [Math.cos(tilt / 2), 0, Math.sin(tilt / 2), 0]);
world.addRevolute(base, wheel, center, axis);

const ratio = -0.5, drive = 24;
const input = train.addShaft({ inertia: 1, torque: drive });
const output = train.addShaft({ inertia: 0.5 });
const gear = train.addGear(input, output, ratio);
const coupling = system.coupleRotation(output, wheel, [0, 0, 1]);
if (process.argv[3]) await writeFile(process.argv[3], system.checkpoint(), { flag: "wx" });
const reflected = 1 + ratio ** 2 * (0.5 + wheelInertia);
const dt = 0.002, half = 500;
function near(actual, expected) {
    assert.ok(Math.abs(actual - expected) < 1e-6, `expected ${expected}, got ${actual}`);
}

console.log("time_s,input_Nm,input_rad_s,output_rad_s,wheel_rad_s,wheel_rad,shaft_reaction_Nm,expected_Nm,wheel_J");
for (let i = 1; i <= 2 * half; i++) {
    if (i === half + 1) train.setTorque(input, -drive);
    system.step(dt);
    const torque = i <= half ? drive : -drive;
    const alpha = ratio * torque / reflected;
    const speed = drive / reflected * dt * Math.min(i, 2 * half - i);
    // Sum the two ramps of end-of-step speeds to recover the unwrapped angle.
    const up = Math.min(i, half), down = i - up;
    const sum = up * (up + 1) / 2 + down * half - down * (down + 1) / 2;
    const angle = ratio * drive / reflected * dt ** 2 * sum;

    const a = train.state(input), b = train.state(output);
    const omega = world.state(wheel).angularVelocity;
    const spin = s * omega[0] + c * omega[2];
    const marker = world.directionToWorld(wheel, [1, 0, 0]);
    const reaction = system.reaction(coupling);
    const energy = world.kineticEnergy(wheel);
    near(a.speed, speed);
    near(b.speed, ratio * speed);
    near(b.angle, angle);
    near(spin, ratio * speed);
    near(c * marker[0] - s * marker[2], Math.cos(angle));
    near(marker[1], Math.sin(angle));
    near(energy, 0.5 * wheelInertia * (ratio * speed) ** 2);
    // The shaft feels the opposite of the torque accelerating the wheel.
    near(reaction, -wheelInertia * alpha);
    near(train.reaction(gear), -(0.5 + wheelInertia) * alpha);
    if (i % 5 === 0 || i === 1 || i === half + 1) {
        console.log([i * dt, torque, a.speed, b.speed, spin, b.angle, reaction, -wheelInertia * alpha, energy]
            .map(value => value.toFixed(9)).join(","));
    }
}

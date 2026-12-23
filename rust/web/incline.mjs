// Two independent rigid boxes start at rest on opposite sides of the
// Coulomb sliding threshold. Each world uses ramp-local coordinates with
// X downhill and Z normal to the surface.
import { readFile } from "node:fs/promises";
import { createSystem } from "./chrono.mjs";

const bytes = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const source = await WebAssembly.compile(bytes);
const g = 9.81, friction = 0.5, dt = 0.002;
// The narrow phase requires penetration. Disable overlap recovery to avoid
// injecting an initial separating velocity into the friction comparison.
const height = 0.1 - 1e-5;

async function ramp(degrees) {
    const angle = degrees * Math.PI / 180;
    const downhill = g * Math.sin(angle);
    const normal = g * Math.cos(angle);
    const world = await createSystem(source, [downhill, 0, -normal]);
    // The closed form needs a converged solve, which the fixed sweeps of the default ChSolverPSOR do not reach.
    world.setJointSolver("psor");
    world.setNsc({ friction, restitution: 0, bounceThreshold: 0.1, recovery: 0, maxRecoverySpeed: 0.6 });
    world.addBody({ fixed: true, position: [0, 0, -0.1], box: [12, 2, 0.2] });
    const block = world.addBody({ mass: 2, position: [0, 0, height], box: [0.8, 0.6, 0.2] });
    // Static friction balances the downslope weight up to μmg cos(angle).
    // Beyond that limit the excess force gives constant sliding acceleration.
    const acceleration = Math.max(0, downhill - friction * normal);
    return { world, block, degrees, acceleration, maxSpeedError: 0, maxHeightDrift: 0 };
}

const ramps = [await ramp(15), await ramp(35)];
console.log("time_s,angle_deg,downhill_m,speed_m_s,analytic_speed_m_s,speed_error_m_s,height_drift_m");
for (let i = 0; i <= 1000; i++) {
    for (const test of ramps) {
        const { world, block, degrees, acceleration } = test;
        if (i) world.step(dt);
        const { position: [x, , z], velocity: [vx, vy, vz] } = world.state(block);
        const expected = acceleration * world.time;
        const error = Math.hypot(vx - expected, vy, vz);
        test.maxSpeedError = Math.max(test.maxSpeedError, error);
        test.maxHeightDrift = Math.max(test.maxHeightDrift, Math.abs(z - height));
        if (i % 10 === 0) {
            console.log([world.time, degrees, x, vx, expected, error, z - height]
                .map(v => v.toFixed(10)).join(","));
        }
    }
}
for (const { degrees, acceleration, maxSpeedError, maxHeightDrift } of ramps) {
    console.error(JSON.stringify({ degrees, acceleration, maxSpeedError, maxHeightDrift }));
    if (!(maxSpeedError < 1e-5 && maxHeightDrift < 1e-6)) {
        throw new Error(`Unexpected contact response on the ${degrees}-degree ramp`);
    }
}

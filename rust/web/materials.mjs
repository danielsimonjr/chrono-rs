// Three materials in one non-smooth contact system. Separate lanes on the
// same floor isolate each block's stopping distance from the other blocks.
import { readFile } from "node:fs/promises";
import { createSystem } from "./chrono.mjs";

const bytes = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const gravity = 9.81, initialSpeed = 2, dt = 0.001;
const world = await createSystem(bytes, [0, 0, -gravity]);
// The closed form needs a converged solve, which the fixed sweeps of the default ChSolverPSOR do not reach.
world.setJointSolver("psor");
// The floor inherits friction 1. Each contact uses the smaller coefficient.
// A small initial overlap with zero recovery keeps all four corners in contact.
world.setNsc({ friction: 1, recovery: 0 });
world.addBody({ fixed: true, position: [1, 0, -0.1], box: [6, 4, 0.2] });
const blocks = [0.1, 0.3, 0.6].map((friction, lane) => {
    // A low center of mass keeps the normal resultant inside the footprint.
    const body = world.addBody({ mass: 2, position: [0, lane - 1, 0.1 - 1e-5], box: [0.8, 0.6, 0.2] });
    world.setMaterial(body, { friction });
    world.setVelocity(body, [initialSpeed, 0, 0]);
    const deceleration = friction * gravity;
    return {
        body, friction, deceleration,
        stopTime: initialSpeed / deceleration,
        stopDistance: initialSpeed ** 2 / (2 * deceleration),
        maxSpeedError: 0, maxDistanceError: 0,
    };
});

console.log("time_s,friction,speed_m_s,analytic_speed_m_s,distance_m,analytic_distance_m");
for (let i = 0; i <= 2200; i++) {
    if (i) world.step(dt);
    const time = world.time;
    for (const block of blocks) {
        const { body, friction, deceleration, stopTime } = block;
        const { position: [x], velocity: [vx, vy, vz] } = world.state(body);
        const movingTime = Math.min(time, stopTime);
        const expectedSpeed = Math.max(0, initialSpeed - deceleration * time);
        const expectedDistance = movingTime * (initialSpeed - 0.5 * deceleration * movingTime);
        block.maxSpeedError = Math.max(block.maxSpeedError, Math.hypot(vx - expectedSpeed, vy, vz));
        block.maxDistanceError = Math.max(block.maxDistanceError, Math.abs(x - expectedDistance));
        if (i % 20 === 0) {
            console.log([time, friction, vx, expectedSpeed, x, expectedDistance]
                .map(value => value.toFixed(9)).join(","));
        }
    }
}

for (const { body, friction, stopDistance, maxSpeedError, maxDistanceError } of blocks) {
    const { position: [distance], velocity } = world.state(body);
    console.error(JSON.stringify({ friction, distance, stopDistance, maxSpeedError, maxDistanceError }));
    // Semi-implicit Euler sums endpoint speeds. Relative to the continuous
    // ramp down to rest, the lost area is at most half a step at initial speed.
    const distanceTolerance = 0.5 * initialSpeed * dt + 1e-6;
    if (!(maxSpeedError < 1e-6 && maxDistanceError < distanceTolerance
        && Math.abs(distance - stopDistance) < distanceTolerance && Math.hypot(...velocity) < 1e-6)) {
        throw new Error(`Unexpected stopping response for friction ${friction}`);
    }
}

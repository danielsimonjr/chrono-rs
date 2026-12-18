// Drop RoboSimian onto a compliant plane with its four wheels facing down.
// Compare the integrated ground reaction with the whole robot's momentum.
import { readFile } from "node:fs/promises";
import { parseUrdf } from "./chrono.mjs";

const bytes = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const text = await readFile(process.argv[3] ?? new URL("rs.urdf", import.meta.url), "utf8");
const robot = await parseUrdf(bytes, text);
const gravity = [0, 0, -9.81], dt = 0.001;
const ground = { height: 0, stiffness: 30000, damping: 800, friction: 0.4, slipSpeed: 0.1 };
// At the zero joint pose the lowest wheel rim sits 1.21427 m below the base.
const gap = 0.03073;
let root = { position: [0, 0, 1.21427 + gap], rotation: [1, 0, 0, 0] };
let linear = [0, 0, 0], angular = [0, 0, 0];
let position = new Map(), velocity = new Map();
let state = robot.forward(position, root);
const weight = -gravity[2] * state.mass;
let impact, peakForce = 0, maxDepth = 0, netImpulse = 0, maxError = 0, finalForce;

console.log("time_s,base_z_m,com_z_m,contacts,max_depth_m,normal_force_N,vertical_momentum_Ns,net_impulse_Ns");
for (let i = 0; i <= 400; i++) {
    const time = i * dt;
    const load = state.groundLoads({ velocity, linear, angular, ground });
    const normal = load.force[2];
    if (load.contacts > 0) impact ??= time;
    if (!(normal >= 0 && Math.hypot(load.force[0], load.force[1]) <= ground.friction * normal + 1e-8)) {
        throw new Error("Ground force outside the Coulomb friction cone");
    }
    peakForce = Math.max(peakForce, normal);
    maxDepth = Math.max(maxDepth, load.maxDepth);
    if (i % 5 === 0 || time === impact) {
        // The third row of M times the full velocity gives world Z momentum.
        const matrix = state.floatingMassMatrix();
        const rates = [...linear, ...angular, ...Array.from(robot.joints.keys(), key => velocity.get(key) ?? 0)];
        const momentum = rates.reduce((sum, v, j) => sum + matrix[2 * rates.length + j] * v, 0);
        maxError = Math.max(maxError, Math.abs(momentum - netImpulse));
        console.log([time, root.position[2], state.com[2], load.contacts, load.maxDepth,
            normal, momentum, netImpulse].join(","));
    }
    if (i === 400) {
        finalForce = normal;
        break;
    }
    netImpulse += dt * (normal - weight);
    ({ root, linear, angular, position, velocity } =
        state.stepFloating(dt, { velocity, gravity, linear, angular, ground }));
    state = robot.forward(position, root);
}
console.error(JSON.stringify({ impact, weight, peakForce, maxDepth, maxError, finalForce }));
if (!(Math.abs(impact - Math.sqrt(2 * gap / -gravity[2])) <= dt && peakForce > 2 * weight
    && maxDepth < 0.015 && maxError < 0.001 && Math.abs(finalForce - weight) < 0.01 * weight)) {
    throw new Error("Unexpected impact time, penetration, impulse balance or settled load");
}

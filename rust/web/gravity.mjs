// Holding torques for RoboSimian at rest, with the base supported at a
// prescribed pitch. Check each actuator against gravitational potential.
import { readFile } from "node:fs/promises";
import { parseUrdf } from "./chrono.mjs";

const bytes = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const text = await readFile(process.argv[3] ?? new URL("rs.urdf", import.meta.url), "utf8");
const robot = await parseUrdf(bytes, text);
const actuators = [...robot.joints].filter(([, joint]) => joint.kind === "revolute");
if (actuators.length !== 32) throw new Error("Expected eight revolute joints on each of four limbs");

// U = M g z_com. The torque required to hold a joint is +dU/dq.
// Vary just that joint and use a fourth-order centered derivative.
function holdingTorque(q, root, name) {
    const h = 0.001;
    function energy(offset) {
        const perturbed = new Map(q).set(name, q.get(name) + offset);
        const { mass, com } = robot.forward(perturbed, root);
        return mass * 9.81 * com[2];
    }
    return (8 * (energy(h) - energy(-h)) - (energy(2 * h) - energy(-2 * h))) / (12 * h);
}

const poses = [
    { name: "home", bend: 0, pitch: 0 },
    { name: "flexed", bend: 0.6, pitch: 0 },
    { name: "pitched_up", bend: 0.6, pitch: Math.PI / 6 },
    { name: "pitched_down", bend: -0.4, pitch: -Math.PI / 6 },
];
let maxError = 0, peakTorque = 0;
console.log("pose,base_pitch_rad,joint,angle_rad,holding_torque_Nm,energy_derivative_Nm,abs_error_Nm");
for (const { name: pose, bend, pitch } of poses) {
    const root = { rotation: [Math.cos(pitch / 2), 0, Math.sin(pitch / 2), 0] };
    const q = new Map(actuators.map(([name], i) => [name, bend * Math.sin(i + 1)]));
    const effort = robot.forward(q, root).inverseDynamics();
    for (const [name, joint] of robot.joints) {
        const torque = effort.get(name);
        if (joint.kind === "fixed") {
            if (torque !== 0) throw new Error(`Unexpected fixed-joint effort for ${name}`);
            continue;
        }
        const derivative = holdingTorque(q, root, name);
        const error = Math.abs(torque - derivative);
        maxError = Math.max(maxError, error);
        peakTorque = Math.max(peakTorque, Math.abs(torque));
        console.log([pose, pitch, name, q.get(name), torque, derivative, error].join(","));
    }
}
console.error(JSON.stringify({ poses: poses.length, actuators: actuators.length, peakTorque, maxError }));
if (!(peakTorque > 1 && maxError < 1e-7)) {
    throw new Error("Gravity compensation failed the potential energy check");
}

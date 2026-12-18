// Point the extended gripper down and measure the ground reaction as the
// jaws open. Each DAE is shared by the left and right collision instances.
import { readFile } from "node:fs/promises";
import { parseCollada, parseUrdf } from "./chrono.mjs";

const bytes = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const text = await readFile(process.argv[3] ?? new URL("r2d2.urdf", import.meta.url), "utf8");
const finger = await readFile(process.argv[4] ?? new URL("l_finger.dae", import.meta.url), "utf8");
const tip = await readFile(process.argv[5] ?? new URL("l_finger_tip.dae", import.meta.url), "utf8");
const assets = new Map([["meshes/l_finger.dae", finger], ["meshes/l_finger_tip.dae", tip]]);
const primitives = await parseUrdf(bytes, text);
const robot = await parseUrdf(bytes, text, assets);

// Parse the scene geometry separately, then apply this model's fixed offsets
// and right-hand roll explicitly. The standalone parser returns Z-up meters.
const points = [];
for (const [filename, source] of assets) {
    const { positions, indices } = await parseCollada(bytes, source);
    const isTip = filename.endsWith("_tip.dae");
    const count = isTip ? 502 : 1002;
    const vertices = new Set(indices);
    if (vertices.size !== count) throw new Error(`Unexpected vertex count in ${filename}`);
    for (const side of [1, -1]) {
        const roll = side === 1 ? 0 : -3.1415;
        for (const index of vertices) {
            const [x, y, z] = positions.subarray(3 * index, 3 * index + 3);
            points.push({
                side,
                x: x + (isTip ? 0.09137 : 0),
                y: y * Math.cos(roll) - z * Math.sin(roll) + (isTip ? 0.00495 : 0),
            });
        }
    }
}

// The root's +90 degree pitch sends local +X toward the plane. The two
// hinge axes have opposite signs and lie 0.19 + 0.20 m along that axis.
const height = 0.48;
const root = { position: [0, 0, height], rotation: [Math.SQRT1_2, 0, Math.SQRT1_2, 0] };
const ground = { height: 0, stiffness: 100, damping: 0, friction: 0, slipSpeed: 0.1 };
let maxForceError = 0, maxTorqueError = 0, closedForce, openForce;
console.log("angle_rad,contacts,depth_m,primitive_N,mesh_N,reference_N,left_Nm,right_Nm");
for (let i = 0; i <= 20; i++) {
    const angle = 0.548 * i / 20;
    const q = new Map([["left_gripper_joint", angle], ["right_gripper_joint", angle]]);
    const baseline = primitives.forward(q, root).groundLoads({ ground });
    const load = robot.forward(q, root).groundLoads({ ground });
    const left = load.effort.get("left_gripper_joint"), right = load.effort.get("right_gripper_joint");
    const c = Math.cos(angle), s = Math.sin(angle);
    let contacts = 0, depth = 0, normal = 0, leftMoment = 0, rightMoment = 0;
    for (const { x, y, side } of points) {
        const penetration = 0.39 + x * c - side * y * s - height;
        if (penetration <= 0) continue;
        contacts++;
        depth = Math.max(depth, penetration);
        const force = ground.stiffness * penetration;
        normal += force;
        // Virtual work gives the hinge torque as force times dz/d(angle).
        const moment = force * (x * s + side * y * c);
        if (side === 1) leftMoment += moment;
        else rightMoment += moment;
    }
    if (!(baseline.contacts === 0 && load.contacts === contacts && Math.abs(load.maxDepth - depth) < 1e-10)) {
        throw new Error(`Unexpected gripper contacts at ${angle} rad`);
    }
    closedForce ??= load.force[2];
    openForce = load.force[2];
    maxForceError = Math.max(maxForceError, Math.abs(load.force[2] - normal));
    maxTorqueError = Math.max(maxTorqueError, Math.abs(left - leftMoment), Math.abs(right - rightMoment));
    console.log([angle, contacts, depth, baseline.force[2], load.force[2], normal, left, right].join(","));
}
console.error(JSON.stringify({ closedForce, openForce, maxForceError, maxTorqueError }));
if (!(closedForce > openForce && openForce > 0 && maxForceError < 1e-8 && maxTorqueError < 1e-8)) {
    throw new Error("Unexpected gripper force or hinge torque");
}

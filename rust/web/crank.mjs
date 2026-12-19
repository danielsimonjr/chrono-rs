// One revolution of the motorized slider crank from demo_MBS_crank.cpp.
// The piston and prismatic joint replace the demo's point-on-line constraint.
import { readFile } from "node:fs/promises";
import { createSystem } from "./chrono.mjs";

const source = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const world = await createSystem(source, [0, -9.81, 0]);
const base = world.addBody({ fixed: true });
const crank = world.addBody({ mass: 2, position: [1, 0, 0] });
const rod = world.addBody({ mass: 3, position: [4, 0, 0] });
const piston = world.addBody({ position: [6, 0, 0] });
world.setInertia(crank, [1, 4, 4]);
world.setInertia(rod, [1, 8, 8]);
world.addRevolute(base, crank, [0, 0, 0], [0, 0, 1]);
world.addSpherical(crank, rod, [2, 0, 0]);
world.addSpherical(rod, piston, [6, 0, 0]);
world.addPrismatic(base, piston, [6, 0, 0], [1, 0, 0]);
const motor = world.addRotationMotor(base, crank, [0, 0, 1], Math.PI);

console.log("time_s,angle_rad,piston_m,reference_m,speed_m_s,reference_m_s,motor_Nm");
let positionError = 0, speedError = 0;
for (let i = 1; i <= 2000; i++) {
    world.step(0.001);
    const angle = Math.PI * world.time;
    const sin = Math.sin(angle), cos = Math.cos(angle);
    const span = Math.sqrt(16 - 4 * sin ** 2);
    const x = 2 * cos + span;
    const v = -2 * Math.PI * sin * (1 + 2 * cos / span);
    const { position: [actual], velocity: [speed] } = world.state(piston);
    positionError = Math.max(positionError, Math.abs(x - actual));
    speedError = Math.max(speedError, Math.abs(v - speed));
    console.log([world.time, angle, actual, x, speed, v, world.driveReaction(motor)]
        .map(value => value.toFixed(9)).join(","));
}
console.error(JSON.stringify({ positionError, speedError }));
if (!(positionError < 2e-5 && speedError < 0.03)) throw new Error("Slider crank tolerance exceeded");

// Continue the native motor, rack, screw and pendulum fixture from rust/examples/checkpoint.rs.
import { readFile, writeFile } from "node:fs/promises";
import { createSystem } from "./chrono.mjs";

const file = name => new URL(name, import.meta.url);
const world = await createSystem(await readFile(file("chrono_rs.wasm")));
world.restore(await readFile(file("native.bin")));
console.log("time_s,torque_Nm,pendulum_x_m,pendulum_y_m,screw_z_m,rack_y_m");
for (let i = 0; i < 60; ++i) {
    world.step(0.005);
    const [x, y] = world.state(2).position;
    console.log([world.time, world.driveReaction(1), x, y, world.state(3).position[2], world.state(4).position[1]].map(value => value.toFixed(10)).join(","));
}
// Queue the same torque used by the independent native reference.
world.applyTorque(2, [0, 0, -7]);
if (process.argv[2]) await writeFile(process.argv[2], world.checkpoint(), { flag: "wx" });

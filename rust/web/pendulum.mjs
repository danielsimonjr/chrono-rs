// Reproduce the geometry, gravity and time step in utest_CH_double_pend.cpp.
import { readFile } from "node:fs/promises";
import { createSystem } from "./chrono.mjs";

const source = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const world = await createSystem(source, [0, -10, 0]);
const ground = world.addBody({ fixed: true });
const first = world.addBody({ position: [0.5, 0, 0] });
const second = world.addBody({ position: [1.5, 0, 0] });
world.addRevolute(ground, first, [0, 0, 0], [0, 0, 1]);
world.addRevolute(first, second, [1, 0, 0], [0, 0, 1]);

console.log("time_s,x1_m,y1_m,x2_m,y2_m,vx2_m_s,vy2_m_s,energy_J,joint_gap_m");
for (let i = 0; i <= 5000; i++) {
    if (i > 0) world.step(0.0002);
    if (i % 10 !== 0) continue;
    const [x1, y1] = world.state(first).position;
    const { position: [x2, y2], velocity: [vx, vy] } = world.state(second);
    const energy = world.kineticEnergy(first) + world.kineticEnergy(second) + 10 * (y1 + y2);
    const a = world.pointToWorld(first, [0.5, 0, 0]);
    const b = world.pointToWorld(second, [-0.5, 0, 0]);
    const gap = Math.hypot(...a.map((v, j) => v - b[j]));
    if (!(gap < 1e-5)) throw new Error("Hinge drift exceeded tolerance");
    console.log([i * 0.0002, x1, y1, x2, y2, vx, vy, energy, gap].map(v => v.toFixed(10)).join(","));
}

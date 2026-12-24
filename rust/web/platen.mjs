// Squeeze three free grains between counter-rotating platens. Equal spin
// about opposite inward normals keeps each center stationary in zero gravity.
import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { createDem, resumeDem } from "./chrono.mjs";

const source = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const radius = 0.025, mass = 0.1, stiffness = 50000, damping = 300;
const dt = 0.00005, speed = 0.025, area = 0.2 * 0.08; // nominal box footprint in m²
const sim = await createDem(source, {
    radius, mass, stiffness, damping, gravity: [0, 0, 0],
    min: [-0.1, -0.04, -0.1], max: [0.1, 0.04, 0.1],
    friction: { mode: "multi", coefficient: 0.3, stiffness: 15000, damping: 300 },
    particles: [-0.06, 0, 0.06].map(x => ({ position: [x, 0, 0] })),
    planes: [1, -1].map(side => ({
        position: [-0.06, 0, side * radius], normal: [0, 0, -side],
        velocity: [0, 0, -side * speed], spin: 2,
    })),
});

let replay;
console.log("time_s,gap_m,top_fz_N,bottom_fz_N,nominal_pressure_Pa,top_fy_N," +
    "axis_wx_rad_s,middle_wx_rad_s,outer_wx_rad_s");
for (let i = 0; i <= 800; i += 20) {
    if (i) await sim.step(dt, 20);
    if (replay) await replay.step(dt, 20);
    if (i === 400) {
        const bytes = sim.checkpoint();
        if (process.argv[3]) await writeFile(process.argv[3], bytes, { flag: "wx" });
        replay = await resumeDem(source, bytes);
    }
    if (replay) assert.deepEqual(replay.checkpoint(), sim.checkpoint());
    const top = sim.plane(0), bottom = sim.plane(1);
    const gap = top.position[2] - bottom.position[2];
    // Reactions come from the start of the last step. The reported gap
    // includes the final motion of both planes.
    const depth = speed * dt * Math.max(0, i - 1);
    const load = 3 * Math.sqrt(depth / radius) * (stiffness * depth + damping * mass * speed);
    assert.ok(Math.abs(gap - 2 * (radius - speed * sim.time)) < 1e-12);
    assert.ok(Math.abs(top.force[2] - load) < 1e-8);
    top.force.forEach((force, j) => assert.ok(Math.abs(force + bottom.force[j]) < 1e-10));
    const spins = [0, 1, 2].map(id => sim.angularVelocity(id)[0]);
    if (i === 400) assert.ok(spins[0] === 0 && spins[1] > 0 && spins[2] > spins[1]);
    console.log([sim.time, gap, top.force[2], bottom.force[2], top.force[2] / area, top.force[1], ...spins]
        .map(v => v.toFixed(12)).join(","));
}
sim.dispose();
replay.dispose();

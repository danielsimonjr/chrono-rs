// SPH flow between two fixed walls, driven by a body force along the periodic axis X (start of a Poiseuille flow).
// Prints one row per 10 steps for the native example `periodic`.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSphRun } from "./chrono.mjs";

const source = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const spacing = 0.04, half = 0.18, dt = 1e-3, force = 2;
const Z_NEG = 1 << 5, Z_POS = 1 << 4;
const run = await createSphRun(source, {
    spacing, density: 1000, viscosity: 50, soundSpeed: 10, gravity: [0, 0, 0], bodyForce: [force, 0, 0], zeroHeight: 0,
    box: { size: [0.32, 0.32, 0.2], sides: Z_NEG | Z_POS },
    domain: { min: [-half, -half, -0.32], max: [half, half, 0.52], periodic: [true, true, false] },
});
console.log("time_s,mean_vx_m_s,center_vx_m_s,wall_vx_m_s,probe_x_m,max_density_change_kg_m3");
let wrapped = false;
for (let row = 0; row <= 20; ++row) {
    const { time, fluid, markers } = run.state();
    const particles = markers.slice(0, fluid);
    assert.ok(particles.every(m => Math.abs(m.position[0]) <= half && Math.abs(m.position[1]) <= half));
    const mean = list => list.reduce((sum, m) => sum + m.velocity[0], 0) / list.length;
    const layer = z => particles.filter(m => Math.abs(m.position[2] - z) < spacing / 2);
    const [average, center, wall] = [mean(particles), mean(layer(0.08)), mean(layer(0))];
    // Friction at the walls keeps the flow below free acceleration, and the layer next to a wall below the center.
    if (row > 0) assert.ok(0 < wall && wall < average && average < center && center <= force * time * (1 + 1e-9));
    const probe = Math.min(...particles.map(m => m.position[0]));
    wrapped ||= probe < -half + spacing / 4;
    const change = Math.max(...particles.map(m => Math.abs(m.rho - 1000)));
    console.log([time, average, center, wall, probe, change].map(v => v.toFixed(12)).join(","));
    if (row < 20) for (let i = 0; i < 10; ++i) run.step(dt);
}
assert.ok(wrapped);

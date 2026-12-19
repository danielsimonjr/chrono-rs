// A rotating cylindrical wall drives three grains around a stationary core.
// The 49 mm gap preloads each 50 mm grain by 0.5 mm at each contact.
import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { createDem, resumeDem } from "./chrono.mjs";

const source = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const dt = 0.00005, radius = 0.025, stiffness = 50000, orbit = 0.125;
const sim = await createDem(source, {
    radius, mass: 0.1, stiffness, damping: 600, gravity: [0, 0, 0],
    min: [-0.2, -0.2, -0.1], max: [0.2, 0.2, 0.1],
    friction: { mode: "multi", coefficient: 0.3, stiffness: 15000, damping: 900 },
    cylinders: [
        { center: [0, 0, 0], radius: 0.1495, spin: 4 },
        { center: [0, 0, 0], radius: 0.1005, outward: true },
    ],
    particles: [[orbit, 0, 0], [0, orbit, 0], [-orbit, 0, 0]].map(position => ({ position })),
});

let replay;
console.log("time_s,x_m,y_m,tangential_m_s,omega_z_rad_s,wall_slip_m_s,core_slip_m_s," +
    "wall_fx_N,wall_fy_N,core_fx_N,core_fy_N");
for (let i = 0; i <= 2000; ++i) {
    if (i) await sim.step(dt);
    if (replay) await replay.step(dt);
    if (i === 1) {
        // The grains at ±X cancel. The grain at +Y loads both walls with
        // the same Hertz force and slips against the rotating outer wall.
        const load = stiffness * 0.0005 * Math.sqrt(0.0005 / radius);
        const [fx, fy] = sim.cylinder(0).force;
        assert.ok(Math.abs(fy - load) < 1e-9 && Math.abs(fx - 0.3 * load) < 1e-9);
        assert.ok(Math.abs(sim.cylinder(1).force[1] + load) < 1e-9);
    }
    if (i === 1000) {
        const bytes = sim.checkpoint();
        if (process.argv[3]) await writeFile(process.argv[3], bytes, { flag: "wx" });
        replay = await resumeDem(source, bytes);
    }
    if (i % 50) continue;
    if (replay) assert.deepEqual(replay.checkpoint(), sim.checkpoint());
    const wall = sim.cylinder(0), core = sim.cylinder(1);
    const { position: [x, y], velocity: [vx, vy] } = sim.particle(0);
    const rho = Math.hypot(x, y), speed = (x * vy - y * vx) / rho;
    const spin = sim.angularVelocity(0)[2];
    // The signed distance from the grain center to each wall is the
    // moment arm for spin. Both relative surface speeds tend to zero.
    const slip = c => speed + (c.radius - rho) * spin - c.radius * c.spin;
    console.log([sim.time, x, y, speed, spin, slip(wall), slip(core),
        wall.force[0], wall.force[1], core.force[0], core.force[1]].map(v => v.toFixed(12)).join(","));
    if (i === 2000) {
        assert.ok(speed > 0 && spin > 0 && y > 0);
        assert.ok(Math.abs(slip(wall)) < 1e-5 && Math.abs(slip(core)) < 1e-5);
    }
}
sim.dispose();
replay.dispose();

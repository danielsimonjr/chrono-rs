// An oblique collision with two free grains spins and deflects a larger
// boundary sphere. Zero gravity isolates the exchange of momentum.
import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { createDem, resumeDem } from "./chrono.mjs";

const source = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const dt = 0.00005, radius = 0.025, mass = 0.1;
const impactor = { center: [0, 0, 0.075], radius: 0.05, mass: 0.08, velocity: [0.3, 0, -1] };
const sim = await createDem(source, {
    radius, mass, stiffness: 50000, damping: 300, gravity: [0, 0, 0],
    min: [-0.2, -0.2, -0.2], max: [0.2, 0.2, 0.2],
    friction: { mode: "multi", coefficient: 0.3, stiffness: 15000, damping: 300 },
    particles: [-0.03, 0.03].map(y => ({ position: [0, y, 0] })),
    spheres: [impactor],
});

const crossY = (a, b) => a[2] * b[0] - a[0] * b[2];
const initialLy = impactor.mass * crossY(impactor.center, impactor.velocity);
let replay;
console.log("time_s,x_m,z_m,vx_m_s,vz_m_s,omega_y_rad_s,fx_N,fz_N,ty_Nm," +
    "grain_vy_m_s,grain_vz_m_s,grain_omega_y_rad_s,raw_pz_Ns,total_pz_Ns,total_ly_Nms");
for (let i = 0; i <= 400; i += 10) {
    if (i) await sim.step(dt, 10);
    if (replay) await replay.step(dt, 10);
    const s = sim.sphere(0);
    if (i === 200) {
        assert.ok(s.force[2] > 0 && s.torque[1] > 0);
        const bytes = sim.checkpoint();
        if (process.argv[3]) await writeFile(process.argv[3], bytes, { flag: "wx" });
        replay = await resumeDem(source, bytes);
    }
    if (replay) assert.deepEqual(replay.checkpoint(), sim.checkpoint());

    // The grains already received their impulses. The sphere applies its
    // reaction at the start of the next step, so include that impulse here.
    const p = s.velocity.map(v => s.mass * v);
    let ly = s.mass * (crossY(s.center, s.velocity) + 0.4 * s.radius ** 2 * s.angularVelocity[1]);
    for (const id of [0, 1]) {
        const g = sim.particle(id);
        g.velocity.forEach((v, j) => p[j] += mass * v);
        ly += mass * (crossY(g.position, g.velocity) + 0.4 * radius ** 2 * sim.angularVelocity(id)[1]);
    }
    const rawPz = p[2];
    s.force.forEach((f, j) => p[j] += dt * f);
    ly += dt * (crossY(s.center, s.force) + s.torque[1]);
    p.forEach((v, j) => assert.ok(Math.abs(v - impactor.mass * impactor.velocity[j]) < 1e-12));
    assert.ok(Math.abs(ly - initialLy) < 1e-12);
    const grain = sim.particle(1);
    console.log([sim.time, s.center[0], s.center[2], s.velocity[0], s.velocity[2], s.angularVelocity[1],
        s.force[0], s.force[2], s.torque[1], grain.velocity[1], grain.velocity[2], sim.angularVelocity(1)[1],
        rawPz, p[2], ly].map(v => v.toFixed(12)).join(","));
    if (i === 400) assert.ok(s.velocity[2] > 0 && s.angularVelocity[1] > 0 && grain.velocity[2] < 0);
}
sim.dispose();
replay.dispose();

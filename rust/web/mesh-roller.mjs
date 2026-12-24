// A moving triangle carries a grain from sliding to rolling. The face is
// scaled from testing/dem/one_facet.obj in utest_DEM_meshrolling.cpp.
import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { createDem, resumeDem } from "./chrono.mjs";

const source = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const dt = 0.0001, speed = 0.4, radius = 0.05, mass = 0.1, gravity = 9.81;
// Choose the overlap so k δ sqrt(δ / R) balances the weight at rest.
const depth = 0.0005, stiffness = 19620, weight = mass * gravity;
const velocity = [speed, 0, 0];
const sim = await createDem(source, {
    radius, mass, stiffness, damping: 1000, gravity: [0, 0, -gravity],
    min: [-1, -1, -1], max: [1, 1, 1],
    friction: { mode: "multi", coefficient: 0.2, stiffness: 20000, damping: 1500 },
    particles: [{ position: [0.1, -0.1, radius - depth] }],
    meshes: [{
        positions: [-0.5, -0.5, 0, 0.5, -0.5, 0, 0.5, 0.5, 0],
        indices: [0, 1, 2], mass: 1, velocity,
    }],
});

function advance(run) {
    // Prescribe the pose at the start of every step, as in ApplyMeshMotion.
    run.setMeshMotion(0, { position: [speed * run.time, 0, 0], rotation: [1, 0, 0, 0],
        velocity, angularVelocity: [0, 0, 0] });
    return run.step(dt);
}

// The mesh law evaluates slip halfway through the overlap. The grain
// torque uses the full radius, so I omega = -m R vx throughout the run.
const arm = radius - depth / 2, inertia = 0.4 * mass * radius ** 2;
const rolling = speed / (1 + mass * radius * arm / inertia);
let replay;
console.log("time_s,mesh_x_m,grain_x_m,grain_z_m,vx_m_s,omega_y_rad_s,slip_m_s,mesh_fx_N,mesh_fz_N,mesh_ty_Nm");
for (let i = 0; i <= 1200; ++i) {
    if (i) await advance(sim);
    if (replay) await advance(replay);
    if (i === 600) {
        const bytes = sim.checkpoint();
        if (process.argv[3]) await writeFile(process.argv[3], bytes, { flag: "wx" });
        replay = await resumeDem(source, bytes);
    }
    if (i % 30) continue;
    if (replay) assert.deepEqual(replay.checkpoint(), sim.checkpoint());
    const { position: [origin], force: [fx, , fz], torque: [, ty] } = sim.mesh(0);
    const { position: [x, , z], velocity: [vx] } = sim.particle(0);
    const omega = sim.angularVelocity(0)[1], slip = vx - arm * omega - speed;
    assert.ok(Math.abs(inertia * omega + mass * radius * vx) < 1e-10);
    if (i) {
        // Reactions use the projected contact point before integration.
        assert.ok(Math.abs(fz + weight) < 1e-8);
        assert.ok(Math.abs(ty - (x - dt * vx - origin) * weight) < 1e-8);
    }
    if (i === 600) assert.ok(fx < 0 && -fx < 0.2 * weight);
    if (i === 1200) assert.ok(Math.abs(slip) < 1e-7 && Math.abs(vx - rolling) < 1e-7);
    console.log([sim.time, origin, x, z, vx, omega, slip, fx, fz, ty].map(v => v.toFixed(12)).join(","));
}
sim.dispose();
replay.dispose();

// Drive a wheel over the moving patch of a CRM terrain with the explicit SPH step of Chrono::FSI: a granular block
// (mu(I) rheology, 0.3 x 0.1 x 0.08 m at 0.01 m spacing) built by CRMTerrain::ConstructMovingPatch, and a wheel
// (radius 0.03 m, width 0.04 m) that rolls forward at 2 m/s with 1 cm of sinkage. Before each step Synchronize moves
// the walls, the rear slab of particles and the computational domain ahead of the wheel when it comes within 0.06 m
// of the front. Prints one CSV row every 10 steps: time (s), wheel X (m), patch moves so far, force on the wheel (N)
// and torque about its center (N m). `cargo run --locked --example crm_wheel -- crm-wheel.csv` runs the same steps
// natively and compares the rows.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSphRun } from "./chrono.mjs";

const source = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const d0 = 0.01, dt = 1e-4, steps = 200, speed = 2, radius = 0.03;
const E = 1e6, nu = 0.3, rho0 = 1700;
const run = await createSphRun(source, {
    problem: "crm", spacing: d0, h: 1.2 * d0, density: rho0, viscosity: 0.001,
    soundSpeed: Math.sqrt(E / (3 * (1 - 2 * nu)) / rho0), viscosityMethod: "artificialBilateral", artificialViscosity: 0.5,
    gravity: [0, 0, -9.81], freeSurfaceThreshold: 2.4,
    granular: { rheology: "muOfI", youngModulus: E, poissonRatio: nu, muS: 0.7, mu2: 0.7, i0: 0.03, diameter: 0.005 },
    integrator: "rk2", layers: 3, zeroHeight: 0.08, box: { size: [0.3, 0.1, 0.08] },
    patch: { buffer: 0.06, shift: 0.02 },
    // The cylinder axis (body Z) lies along Y.
    bodies: [{ pos: [0.25, 0.05, 0.1], rot: [Math.SQRT1_2, -Math.SQRT1_2, 0, 0], velocity: [speed, 0, 0],
        angularVelocity: [0, 0, speed / radius], shapes: [{ kind: "cylinder", radius, length: 0.04 }] }],
});
console.log("time_s,wheel_x_m,moves,fx_n,fy_n,fz_n,tx_nm,ty_nm,tz_nm");
let moves = 0;
for (let step = 0; step < steps; step++) {
    const x = 0.25 + speed * step * dt;
    const angle = speed / radius * step * dt;
    const [c, s] = [Math.cos(angle / 2), Math.sin(angle / 2)];
    // The orientation is the X rotation by -90 degrees followed by the spin about the body Z axis.
    run.setBody(0, { pos: [x, 0.05, 0.1], rot: [Math.SQRT1_2 * c, -Math.SQRT1_2 * c, Math.SQRT1_2 * s, Math.SQRT1_2 * s],
        velocity: [speed, 0, 0], angularVelocity: [0, 0, speed / radius] });
    if (run.synchronize(x)) moves++;
    run.step(dt);
    if ((step + 1) % 10 === 0) {
        const { time, loads: [{ force, torque }] } = run.state();
        console.log([time, x, moves, ...force, ...torque].map(v => v.toPrecision(17)).join(","));
        assert.ok([...force, ...torque].every(Number.isFinite));
    }
}
assert.equal(moves, 2);

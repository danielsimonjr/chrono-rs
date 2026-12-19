// Drop a grain onto a sphere with a fixed center and prescribed spin.
// The moving surface transfers tangential impulse during the bounce.
import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { createDem, resumeDem } from "./chrono.mjs";

const source = await WebAssembly.compile(await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url)));
const dt = 0.00005, gravity = 9.81, radius = 0.05, height = 0.105;
const options = {
    radius, mass: 0.1, stiffness: 50000, damping: 600, gravity: [0, 0, -gravity],
    min: [-0.5, -0.5, -0.5], max: [0.5, 0.5, 0.5],
    friction: { mode: "multi", coefficient: 0.3, stiffness: 15000, damping: 300 },
    particles: [
        { position: [0, 0, 0], fixed: true, angularVelocity: [0, 6, 0] },
        { position: [0, 0, height], velocity: [0, 0, -1] },
    ],
};
const modes = ["centeredDifference", "forwardEuler", "extendedTaylor", "chung"];
const runs = await Promise.all(modes.map(integrator => createDem(source, { ...options, integrator })));
const chung = runs[3];

function sample(sim, step) {
    assert.ok(sim.isFixed(0) && !sim.isFixed(1));
    assert.deepEqual(sim.particle(0).position, [0, 0, 0]);
    assert.deepEqual(sim.angularVelocity(0), [0, 6, 0]);
    const { position: [x, , z], velocity: [vx, , vz] } = sim.particle(1);
    const spin = sim.angularVelocity(1)[1];
    const overlap = Math.max(0, 2 * radius - Math.hypot(x, z));
    if (step === 20) {
        // Free fall before impact. The first Chung update uses zero prior
        // acceleration and a position coefficient of 28/27.
        const correction = { centeredDifference: step / 2, forwardEuler: -step / 2,
            extendedTaylor: 0, chung: step / 2 + 1 / 27 };
        const fall = step * dt + gravity * dt ** 2 * (step ** 2 / 2 + correction[sim.integrator]);
        assert.ok(Math.abs(z - (height - fall)) < 1e-12);
    }
    if (step === 200) assert.ok(overlap > 0 && vx > 0 && spin < 0);
    if (step === 800) assert.ok(overlap === 0 && vz > 0 && vx > 0 && spin < 0);
    return [x, z, vx, vz, spin, overlap];
}

const fields = ["x_m", "z_m", "vx_m_s", "vz_m_s", "omega_y_rad_s", "overlap_m"];
console.log(["time_s", ...modes.flatMap(mode => fields.map(field => `${mode}_${field}`))].join(","));
let replay;
for (let i = 0; i <= 800; i += 20) {
    if (i) for (const sim of runs) await sim.step(dt, 20);
    if (replay) await replay.step(dt, 20);
    if (i === 200) {
        // Resume during contact so both shear history and previous accelerations matter.
        const bytes = chung.checkpoint();
        if (process.argv[3]) await writeFile(process.argv[3], bytes, { flag: "wx" });
        replay = await resumeDem(source, bytes);
        assert.equal(replay.integrator, "chung");
        assert.ok(replay.isFixed(0) && !replay.isFixed(1));
    }
    if (replay) assert.deepEqual(replay.checkpoint(), chung.checkpoint());
    console.log([chung.time, ...runs.flatMap(sim => sample(sim, i))].map(v => v.toFixed(12)).join(","));
}
for (const sim of [...runs, replay]) sim.dispose();

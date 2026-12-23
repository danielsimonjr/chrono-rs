// Head-on collision from sequential/utest_SMC_cor_normal.cpp. Each sphere
// has mass 1 kg, radius 0.5 m and speed 1 m/s. Gravity is off.
import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { createSystem } from "./chrono.mjs";

const source = await WebAssembly.compile(await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url)));
const world = await createSystem(source);
// The closed form uses the radius of the sphere pair, which the analytic path reports, not the Bullet default.
world.setMeshContactMode("auto");
const dt = 3e-5, restitution = 0.5;
const elasticity = { young: 2e5, poisson: Math.fround(0.3) }; // C++ material parameters are floats
world.setHertz(true);
for (const sign of [1, -1]) {
    const id = world.addBody({ mass: 1, radius: 0.5, position: [0, sign * 0.625, 0] });
    world.setInertia(id, [0.1, 0.1, 0.1]);
    world.setVelocity(id, [0, -sign, 0]);
    world.setMaterial(id, { restitution, friction: Math.fround(0.3) });
    world.setHertzMaterial(id, elasticity);
}

// Independently integrate the upper sphere's scalar motion. Symmetry gives
// a reduced mass of 0.5 kg, an effective radius of 0.25 m and normal speed 2v.
// Chrono combines material properties and takes log(restitution) as floats.
const f32 = Math.fround;
const compliance = f32(f32(1 - f32(elasticity.poisson ** 2)) / elasticity.young);
const E = f32(1 / (2 * compliance));
const log = f32(Math.log(restitution)), beta = log / Math.hypot(log, Math.PI);
let y = 0.625, v = -1, force = 0, step = 0, replay;
const near = (a, b) => assert.ok(Math.abs(a - b) < 1e-8, a + " != " + b);
console.log("time_s,upper_y_m,upper_vy_m_s,overlap_m,upper_force_y_N,kinetic_energy_J");
for (let row = 0; row <= 40; row++) {
    // Keep both endpoints and concentrate the 39 interior samples around impact.
    const target = row === 0 ? 0 : row === 40 ? 16667 : 3900 + 30 * row;
    while (step < target) {
        const overlap = Math.max(0, 1 - 2 * y);
        const sn = 2 * E * Math.sqrt(0.25 * overlap);
        const damping = -2 * beta * Math.sqrt(5 / 6 * 0.5 * sn);
        force = Math.max(0, (2 / 3) * sn * overlap - damping * 2 * v);
        v += dt * force;
        y += dt * v;
        world.step(dt);
        if (replay) replay.step(dt);
        step++;
    }
    const upper = world.state(0), lower = world.state(1);
    const overlap = Math.max(0, 1 - (upper.position[1] - lower.position[1]));
    const load = world.contactLoad(0).force[1]; // force applied over the last step
    const energy = world.kineticEnergy(0) + world.kineticEnergy(1);
    near(upper.position[1], y);
    near(upper.velocity[1], v);
    near(lower.position[1], -y);
    near(lower.velocity[1], -v);
    near(load, force);
    near(world.contactLoad(1).force[1], -force);
    near(energy, v * v);
    if (row === 20) {
        assert.ok(overlap > 0 && load > 0 && v < 0);
        const saved = world.checkpoint();
        if (process.argv[3]) await writeFile(process.argv[3], saved, { flag: "wx" });
        replay = await createSystem(source);
        replay.restore(saved);
        assert.ok(replay.hertz());
        for (const id of [0, 1]) assert.deepEqual(replay.hertzMaterial(id), elasticity);
    }
    if (replay) assert.deepEqual(replay.checkpoint(), world.checkpoint());
    if (row > 20) assert.deepEqual(replay.contactLoad(0), world.contactLoad(0));
    console.log([world.time, upper.position[1], upper.velocity[1], overlap, load, energy]
        .map(x => x.toFixed(12)).join(","));
}
// The law clips tensile force during rebound. Measure the resulting speed
// ratio independently of the restitution parameter used in the damping term.
assert.ok(y > 0.5 && v > 0 && v < 1);
const measured = (world.state(0).velocity[1] - world.state(1).velocity[1]) / 2;
console.error(JSON.stringify({ restitution, measured }));

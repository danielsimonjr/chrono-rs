// Redistribute a periodic 6 × 6 × 6 block during free fall. Alternating
// X gaps start 15% too short or too long. Uniform density and velocity
// keep pressure and relative fluid motion zero throughout the experiment.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createFluid } from "./chrono.mjs";

const source = await WebAssembly.compile(await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url)));
const side = 6, spacing = 1 / 16, length = side * spacing, gravity = 9.81;
const density = 1000, mass = density * spacing ** 3, soundSpeed = 12;
const dt = 0.3 * spacing / soundSpeed; // Courant limit with uniform physical velocity

async function block(shifting) {
    const fluid = await createFluid(source, {
        h: spacing, mass, restDensity: density, soundSpeed, viscosity: 0, gravity: [0, 0, -gravity],
        periodic: { min: [0, 0, 0], max: [length, length, length] }, shifting,
    });
    for (let z = 0; z < side; ++z) {
        for (let y = 0; y < side; ++y) {
            for (let x = 0; x < side; ++x) {
                const offset = x % 2 ? -0.075 : 0.075;
                fluid.addParticle([x + 0.5 + offset, y + 0.5, z + 0.5].map(v => v * spacing), [0, 1, 0]);
            }
        }
    }
    return fluid;
}

function sample(fluid) {
    const particles = Array.from({ length: side ** 3 }, (_, i) => fluid.particle(i));
    const momentum = [0, 0, 0];
    let squared = 0;
    for (const [i, p] of particles.entries()) {
        // Include the last-to-first gap in every row.
        const next = (i + 1) % side ? i + 1 : i + 1 - side;
        const gap = (particles[next].position[0] - p.position[0] + length) % length;
        squared += (gap / spacing - 1) ** 2;
        p.velocity.forEach((v, j) => momentum[j] += mass * v);
    }
    const total = mass * particles.length, z = particles[0].position[2];
    assert.ok(Math.hypot(momentum[0], momentum[1] - total, momentum[2] + total * gravity * fluid.time) < 1e-9);
    assert.ok(Math.abs(z - (spacing / 2 - gravity * fluid.time ** 2 / 2)) < 1e-10);
    return { rms: 100 * Math.sqrt(squared / particles.length), x: particles[0].position[0], z };
}

const control = await block(), ppst = await block({ method: "ppst", spacing });
const diffusion = await block({ method: "diffusion", spacing });
console.log("time_s,control_gap_rms_pct,ppst_gap_rms_pct,diffusion_gap_rms_pct,ppst_dx_m,diffusion_dx_m,probe_z_m");
for (let i = 0; i <= 40; ++i) {
    if (i) {
        control.step(dt, "symplectic");
        for (const fluid of [ppst, diffusion]) {
            const used = fluid.stepAdaptive(2 * dt, "symplectic");
            assert.ok(Math.abs(used - dt) < 1e-14);
        }
    }
    const a = sample(control), b = sample(ppst), c = sample(diffusion);
    console.log([control.time, a.rms, b.rms, c.rms, b.x - a.x, c.x - a.x, c.z].map(v => v.toFixed(12)).join(","));
    assert.ok(Math.abs(a.rms - 15) < 1e-10);
    if (i === 40) assert.ok(b.rms < a.rms / 2 && c.rms < a.rms / 2);
}

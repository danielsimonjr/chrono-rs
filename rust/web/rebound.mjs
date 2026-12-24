// Compare a sphere striking the floor with two spheres meeting head-on.
// Both impacts start at 1 m/s relative speed. Zero gravity isolates the
// restitution law from acceleration during contact.
import { readFile } from "node:fs/promises";
import { createDem } from "./chrono.mjs";

const bytes = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const radius = 0.05, dt = 4e-6;
const base = {
    radius, mass: 0.2, gravity: [0, 0, 0], min: [-1, -1, 0], max: [1, 1, 1],
    particles: [
        { position: [0, 0, radius], velocity: [0, 0, -1] },
        { position: [-radius, 0, 0.5], velocity: [0.5, 0, 0] },
        { position: [radius, 0, 0.5], velocity: [-0.5, 0, 0] },
    ],
};

function sample(sim) {
    const ball = sim.particle(0), left = sim.particle(1), right = sim.particle(2);
    const a = left.velocity[0], b = right.velocity[0];
    if (!(Math.abs(a + b) < 1e-10)) throw new Error("Pair momentum changed during impact");
    return {
        wall: ball.velocity[2], pair: b - a,
        wallGap: ball.position[2] - radius,
        pairGap: right.position[0] - left.position[0] - 2 * radius,
    };
}

let coarseError = 0, fineError = 0, maxDifference = 0;
console.log("sphere_e,wall_e,time_s,wall_gap_m,pair_gap_m,wall_m_s,pair_m_s,refined_wall_m_s,refined_pair_m_s");
// Omit the wall override for the first case. The remaining cases exercise
// both orderings of the two coefficients in the wall's minimum rule.
for (const [sphere, wall] of [[1], [0.8, 0.6], [0.3, 0.8]]) {
    const material = { young: 1e8, poisson: 0.25, restitution: sphere };
    const config = { ...base, material };
    if (wall !== undefined) config.wallMaterial = { ...material, restitution: wall };
    const coarse = await createDem(bytes, config);
    const fine = await createDem(bytes, config);
    let a, b;
    for (let i = 0; i <= 100; i++) {
        if (i) {
            await coarse.step(dt, 10);
            await fine.step(dt / 4, 40);
        }
        a = sample(coarse);
        b = sample(fine);
        console.log([sphere, wall ?? sphere, coarse.time, b.wallGap, b.pairGap,
            a.wall, a.pair, b.wall, b.pair].join(","));
    }
    coarse.dispose();
    fine.dispose();
    if (![a, b].every(s => s.wallGap > 0 && s.pairGap > 0)) throw new Error("Impact did not finish");
    const expectedWall = Math.min(sphere, wall ?? sphere);
    const error = s => Math.max(Math.abs(s.wall - expectedWall), Math.abs(s.pair - sphere));
    coarseError = Math.max(coarseError, error(a));
    fineError = Math.max(fineError, error(b));
    maxDifference = Math.max(maxDifference, Math.abs(a.wall - b.wall), Math.abs(a.pair - b.pair));
}
console.error(JSON.stringify({ coarseError, fineError, maxDifference }));
if (!(fineError < 1e-4 && fineError < coarseError && maxDifference < 5e-4)) {
    throw new Error("Material restitution or time-step refinement check failed");
}

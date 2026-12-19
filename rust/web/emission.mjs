// Drop two families through a rectangular counter. Each crossing removes
// the particle, so active and collected mass must account for every emission.
import { readFile } from "node:fs/promises";
import { createEmitter } from "./emitter.mjs";

const bytes = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const countLimit = 24;
const emitter = await createEmitter(bytes, {
    seed: 42, rate: 20, countLimit, position: [0, 0, 1],
    source: { shape: "rectangle", size: [0.6, 0.6] },
    velocity: [0, 0, -1], uniformRotation: true,
    families: [
        { shape: "sphere", radius: 0.012, density: 7800, scale: [0.9, 1.1] },
        { shape: "box", size: [0.02, 0.016, 0.024], density: 2700 },
    ],
    trigger: { shape: "rectangle", size: [1, 1], remove: true },
});

console.log("time_s,emitted,active_spheres,active_boxes,collected,emitted_kg,active_kg,collected_kg");
const seen = new Set();
let collected = 0;
for (let i = 1; i <= 2000; i++) {
    const { time, particles, totalCount, totalMass, eventCount, eventMass } = emitter.step(0.001);
    let activeMass = 0;
    let spheres = 0;
    for (const p of particles) {
        seen.add(p.shape);
        if (p.shape === "sphere") spheres++;
        const expectedMass = p.shape === "sphere" ? 7800 * 4 * Math.PI * p.radius ** 3 / 3
            : 2700 * p.size[0] * p.size[1] * p.size[2];
        if (!(Math.abs(expectedMass - p.mass) < 1e-10 && Math.abs(Math.hypot(...p.orientation) - 1) < 1e-10)) {
            throw new Error("Invalid emitted geometry or orientation");
        }
        activeMass += p.mass;
    }
    if (totalCount !== eventCount + particles.length || eventCount < collected ||
        !(Math.abs(totalMass - eventMass - activeMass) < 1e-10)) {
        throw new Error("Particle count or mass balance failed");
    }
    collected = eventCount;
    if (i % 25 === 0) {
        console.log([time.toFixed(3), totalCount, spheres, particles.length - spheres, eventCount,
            totalMass.toFixed(9), activeMass.toFixed(9), eventMass.toFixed(9)].join(","));
    }
}
if (seen.size !== 2 || collected !== countLimit) throw new Error("Incomplete mixed-particle collection");

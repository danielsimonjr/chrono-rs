// Both triangle orders from dem-mesh-rolling.sh --seam.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createDem, resumeDem } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(process.argv[3] ?? new URL("dem-mesh-seam.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
const positions = [0.25, -4, 0, 0.25, 4, 0, -3.75, 0, 0, 4.25, 0, 0];
const dt = 1e-4;
let cursor = 0;
let maxLoadError = 0;
let maxStateError = 0;
for (const order of [0, 1]) {
    const indices = order ? [1, 0, 3, 0, 1, 2] : [0, 1, 2, 1, 0, 3];
    let sim = await createDem(source, {
        radius: 0.5, mass: Math.PI, stiffness: 1e11, damping: 1e4,
        min: [-10, -10, -5], max: [10, 10, 5], gravity: [0, 0, -980],
        friction: { mode: "multi", coefficient: 0.2, stiffness: 1e7, damping: 1e4 },
        rollingResistance: { mesh: 0.0008 },
        particles: [{ position: [0, 0, 0.5], velocity: [1, 0, 0] }],
        meshes: [{ positions, indices, mass: 100 }],
    });
    assert.equal(sim.particlesKineticEnergy(), Math.PI / 2);
    assert.deepEqual(sim.meshContacts(0, 0), []);
    assert.throws(() => sim.meshContacts(1, 0));
    assert.throws(() => sim.meshContacts(0, 1));
    let stopped;
    let shared = 0;
    for (let step = 1; step <= 12690; ++step) {
        const hits = sim.meshContacts(0, 0);
        if (hits.length === 2) ++shared;
        const before = sim.angularVelocity(0);
        await sim.step(dt);
        const { position, velocity } = sim.particle(0);
        const spin = sim.angularVelocity(0);
        // The upstream stopping criterion uses diagnostic mass 100 and inertia 10.
        const ke = 50 * Math.hypot(...velocity) ** 2 + 5 * Math.hypot(...spin) ** 2;
        if (step > 1000 && ke < 0.001) stopped ??= step;
        if (step === rows[cursor]?.[1]) {
            const expected = rows[cursor++];
            const { force, torque } = sim.mesh(0);
            const grainTorque = spin.map((w, j) => (w - before[j]) * Math.PI * 0.1 / dt);
            const actual = [order, step, sim.time, ...position, ...velocity, ...spin, sim.particlesKineticEnergy(),
                ke, ...force, ...torque, ...grainTorque, hits.length];
            for (const hit of hits) actual.push(hit.face, hit.overlap, ...hit.point, ...hit.normal);
            assert.equal(actual.length, expected.length);
            actual.forEach((x, i) => {
                const error = Math.abs(x - expected[i]);
                if (i >= 14 && i < 23) maxLoadError = Math.max(maxLoadError, error);
                else maxStateError = Math.max(maxStateError, error);
            });
        }
        if (step === 4140) {
            const saved = sim.checkpoint();
            assert.equal(sim.meshContacts(0, 0).length, 2);
            assert.deepEqual(saved, sim.checkpoint());
            sim = await resumeDem(source, saved);
        }
    }
    assert.equal(stopped, 12690);
    assert.equal(shared, 116);
}
assert.equal(cursor, rows.length);
console.log({ samples: cursor, maxLoadError, maxStateError });
assert.ok(maxLoadError < 2e-6 && maxStateError < 1e-10);

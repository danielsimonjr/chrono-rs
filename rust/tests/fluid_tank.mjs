// Five strips across the free surface. Two cycles after the initial settling interval.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createFluid } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(process.argv[3] ?? new URL("fluid-tank.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
const h = 1 / 32;
const dt = 1 / 1024;
const tank = await createFluid(source, {
    h, mass: 1000 * h ** 3, restDensity: 1000, soundSpeed: 10, viscosity: 1,
    gravity: [0, 0, -9.81], eos: "tait", deltaSph: 0.1, artificialViscosity: 0.05,
});
const moving = [];
const fixed = [];
for (let x = 0; x <= 11; ++x) {
    for (let y = 0; y <= 4; ++y) {
        for (let z = 0; z <= 5; ++z) {
            const p = [x * h, y * h, z * h];
            if (x === 11 || !y || y === 4 || !z) fixed.push(p);
            else if (!x) moving.push(p);
            else if (z <= 4) {
                const pressure = (4.5 - z) * h * 1000 * 9.81;
                tank.addParticle(p, [0, 0, 0], 1000 * (1 + pressure / (1e5 / 7)) ** (1 / 7));
            }
        }
    }
}
const wave = { moving, fixed, delay: 1 / 16, stroke: h / 8, frequency: 4 };
const profile = { xMin: h / 2, width: 2 * h, bins: 5, spacing: h };
const initial = tank.particle(0);
for (const invalid of [{ width: -1 }, { spacing: 0 }, { bins: 0 }, { bins: 65537 },
    { bins: 1.5 }, { xMin: NaN }, { threshold: -1 }]) {
    assert.throws(() => tank.stepWaveTank(dt, { ...wave, surface: { ...profile, ...invalid } }));
    assert.equal(tank.time, 0);
    assert.deepEqual(tank.particle(0), initial);
}
let cursor = 0;
let maxForceError = 0;
let maxHeightError = 0;
const total = Array(6).fill(0);
for (let step = 1; step <= 576; ++step) {
    const sample = step % 8 === 0 || step === 65;
    const load = tank.stepWaveTank(dt, { ...wave, surface: sample ? profile : undefined });
    const forces = [...load.force, ...load.fixedForce];
    [...load.impulse, ...load.fixedImpulse].forEach((v, j) => {
        assert.equal(v, forces[j] * dt);
        total[j] += v;
    });
    assert.equal(load.surface.length, sample ? 5 : 0);
    if (!sample) continue;
    const row = rows[cursor++];
    assert.equal(row.length, 23);
    assert.equal(row[0], step);
    [...forces, ...total].forEach((v, j) => {
        maxForceError = Math.max(maxForceError, Math.abs(v - row[1 + j]));
    });
    load.surface.forEach(({ count, height }, j) => {
        assert.equal(count, row[13 + 2 * j]);
        assert.ok(Number.isFinite(height));
        maxHeightError = Math.max(maxHeightError, Math.abs(height - row[14 + 2 * j]));
    });
    if (step === 64 || step === 320) total.fill(0);
}
assert.equal(cursor, rows.length);
assert.ok(maxForceError < 1e-8);
assert.ok(maxHeightError < 1e-10);
console.log({ samples: cursor, maxForceError, maxHeightError });
const empty = tank.stepWaveTank(dt, { ...wave, surface: { ...profile, threshold: 0 } });
for (const bin of empty.surface) assert.deepEqual(bin, { count: 0, height: null });

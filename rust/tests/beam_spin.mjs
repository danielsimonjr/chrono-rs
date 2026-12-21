// Prescribed spin-up, section tangents and undamped clamped modes from beam-spin.sh.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { join } from "node:path";
import { createBeamInertia, createDynamics } from "../web/chrono.mjs";

const wasm = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
async function csv(file, count, width) {
    const path = process.argv[3] ? join(process.argv[3], file) : new URL(file, import.meta.url);
    const rows = (await readFile(path, "utf8")).trim().split("\n").map(line => line.split(",").map(Number));
    assert.equal(rows.length, count);
    assert.ok(rows.every(row => row.length === width && row.every(Number.isFinite)));
    return rows;
}

const spin = await csv("beam-spin.csv", 195, 31);
const local = await csv("beam-inertia.csv", 9, 137);
const maxima = {};
function compare(name, actual, expected, tol) {
    assert.equal(actual.length, expected.length);
    for (const [i, v] of actual.entries()) {
        const error = Math.abs(v - expected[i]);
        assert.ok(error <= tol, `${name} component ${i}: ${v} vs ${expected[i]}`);
        maxima[name] = Math.max(maxima[name] ?? 0, error);
    }
}
const nodes = [{ position: [0, 0, 0], fixed: true }, { position: [1.5, 0, 0] }];
const properties = { massPerLength: 3, polarInertiaPerLength: 0.03 };
for (let kind = 0; kind < 3; kind++) {
    const c = Math.cos(0.42), s = Math.sin(0.42);
    const mass = { ...properties, massCenter: kind ? [0.05, -0.06] : [0, 0],
        transverseInertiaPerLength: kind === 2 ?
            [0.01*c*c + 0.02*s*s, 0.02*c*c + 0.01*s*s, 0.01*s*c] : undefined };
    const section = kind ? { centroid: [0.02, -0.03], shearCenter: [-0.025, 0.01], rotation: 0.35 } : {};
    const beams = [{ a: 0, b: 1, up: [0, 1, 0], ea: 24000, gj: 40, eiy: 75, eiz: 120, section, ...mass }];
    const model = await createDynamics(wasm, { nodes, beams, beamMass: "lumped", modes: 6 });
    const beam = await createBeamInertia(wasm, mass);
    for (let i = 0; i < 3; i++) {
        const row = local[3 * kind + i];
        assert.deepEqual(row.slice(0, 2), [kind, 32 * i]);
        const response = beam.section(row.slice(2, 5), row.slice(5, 8), row.slice(8, 11));
        const { quadratic, total, damping, stiffness } = response;
        compare("section", [...quadratic.force, ...quadratic.torque, ...total.force, ...total.torque,
            ...response.mass, ...damping, ...stiffness], row.slice(11, 131), 1e-13);
        compare("frequency", model.modes.map(mode => mode.frequency), row.slice(131), 1e-11);
    }
    let work = 0, energyChange = 0;
    for (let i = 0; i <= 64; i++) {
        const row = spin[65 * kind + i];
        assert.deepEqual(row.slice(0, 3), [kind, i, i / 128]);
        const { force, torque, power, kineticEnergy, potentialEnergy } = beam.support(1.5, {
            position: row.slice(3, 6), orientation: row.slice(6, 10), velocity: row.slice(10, 13),
            angularVelocity: row.slice(13, 16), acceleration: row.slice(16, 19), angularAcceleration: row.slice(19, 22)
        }, [0, 0, -9.81]);
        compare("support", [...force, ...torque, power], row.slice(22, 29), 1e-11);
        compare("energy", [kineticEnergy, potentialEnergy], row.slice(29), 1e-12);
        work += power * (i === 0 || i === 64 ? 1 : i % 2 ? 4 : 2) / 384;
        if (i === 0) energyChange -= kineticEnergy + potentialEnergy;
        if (i === 64) energyChange += kineticEnergy + potentialEnergy;
    }
    compare("work", [work], [energyChange], 2e-7);
}
console.log("Maximum beam component and integrated energy balance errors", maxima);
const beam = await createBeamInertia(wasm, properties);
await assert.rejects(createBeamInertia(wasm, { ...properties, transverseInertiaPerLength: [1, 2, 0] }), RangeError);
for (const input of [{ orientation: [0,0,0,0] }, { acceleration: [0,NaN,0] }, { spin: [1,2,3] }]) {
    assert.throws(() => beam.support(1, input), RangeError);
}
assert.throws(() => beam.section([Number.MAX_VALUE, 2, Number.MAX_VALUE], [0, 0, 0], [0, 0, 0]), RangeError);
assert.throws(() => beam.support(-1, {}), RangeError);

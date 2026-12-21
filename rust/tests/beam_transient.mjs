// Linearized ChElementBeamEuler matrices and ChTimestepperNewmark.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createDynamics } from "../web/chrono.mjs";

const wasm = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(process.argv[3] ?? new URL("beam-transient.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 192);
const properties = { up: [0, 1, 0], ea: 24000, gj: 40, eiy: 75, eiz: 120,
    massPerLength: 3, polarInertiaPerLength: 0.03 };
const settings = { dt: 1 / 256, alpha: 0.12, beta: 0.0005 };
const maxima = [0, 0, 0, 0];
for (let kind = 0; kind < 3; kind++) {
    const tip = kind === 2 ? [0.5, 1, 1] : [1.5, 0, 0];
    const nodes = Array.from({ length: 4 }, (_, i) =>
        ({ position: tip.map(x => x * (i / 3)), fixed: i === 0 }));
    const section = kind ? { centroid: [0.02, -0.03], shearCenter: [-0.025, 0.01], rotation: 0.35 } : {};
    const massCenter = kind ? [0.05, -0.06] : [0, 0];
    const c = Math.cos(0.42), s = Math.sin(0.42);
    const transverseInertiaPerLength = kind === 2 ?
        [0.01*c*c + 0.02*s*s, 0.02*c*c + 0.01*s*s, 0.01*s*c] : undefined;
    const beams = Array.from({ length: 3 }, (_, a) =>
        ({ a, b: a + 1, ...properties, section, massCenter, transverseInertiaPerLength }));
    const model = await createDynamics(wasm, { nodes, beams, beamMass: "lumped" });
    assert.equal(model.dofs, 18);
    assert.throws(() => model.reactions(), RangeError);
    model.initialize(settings);
    for (let step = 1; step <= 64; step++) {
        const row = rows[kind * 64 + step - 1];
        assert.equal(row.length, 33);
        assert.deepEqual(row.slice(0, 2), [kind, step]);
        const load = new Float64Array(18);
        load.set(row.slice(3, 9), 12);
        model.step(load);
        const { time, displacement, velocity, acceleration } = model.state();
        assert.equal(time, row[2]);
        const [support, ...free] = model.reactions();
        assert.equal(free.length, 3);
        assert.ok(free.every(r => [...r.force, ...r.torque].every(x => x === 0)));
        const vectors = [displacement.slice(12), velocity.slice(12), acceleration.slice(12),
            [...support.force, ...support.torque]];
        vectors.forEach((values, j) => {
            for (const [k, actual] of values.entries()) {
                const expected = row[9 + 6*j + k];
                const error = Math.abs(actual - expected);
                maxima[j] = Math.max(maxima[j], error);
                assert.ok(error <= [1e-13, 2e-12, 2e-10, 1e-11][j],
                    `case ${kind} step ${step} vector ${j} component ${k}: ${actual} vs ${expected}`);
            }
        });
    }
}
console.log("Euler beam maximum component errors in position, speed, acceleration and clamp load", maxima);

const nodes = [{ position: [0, 0, 0] }, { position: [1, 0, 0], fixed: true, force: [0, 1, 0] }];
const beam = { a: 0, b: 1, ...properties };
for (const bad of [{ massCenter: [0] }, { massCenter: [0, Infinity] },
    { transverseInertiaPerLength: [1, 4, 2] }, { transverseInertiaPerLength: null },
    { transverseInertiaPerLength: [1, 0, 0] }, { polarInertiaPerLength: 0 }]) {
    await assert.rejects(createDynamics(wasm, { nodes, beams: [{ ...beam, ...bad }], beamMass: "lumped" }), RangeError);
}
await assert.rejects(createDynamics(wasm, { nodes, beams: [{ ...beam, massCenter: [0, 0] }] }), RangeError);
await assert.rejects(createDynamics(wasm, { nodes, beams: [beam], beamMass: "other" }), RangeError);

// The reduced motion path must expand velocity before recovering the damped reaction.
const modal = await createDynamics(wasm, { nodes, beams: [beam], beamMass: "lumped", modes: 6 });
modal.initialize({ dt: 1 / 256, beta: 0.125, velocity: [2, 0, 0, 0, 0, 0], retain: 6 });
const support = modal.reactions()[1];
assert.ok(Math.abs(support.force[0] + 6000) < 1e-10);
assert.equal(support.force[1], -1);

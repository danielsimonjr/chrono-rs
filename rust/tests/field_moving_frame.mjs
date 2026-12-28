// ChLinkFieldFrame in the coupled implicit mechanical solve. Tolerances in
// SI units follow field_moving_frame.rs, including the final two reactions.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createFieldHeat, createFieldStressMaterial } from "../web/chrono.mjs";

const path = process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm";
const wasm = await readFile(path);
const { linkedModel } = await createFieldStressMaterial(wasm);
const { thermoModel } = await createFieldHeat(wasm);
const rows = (await readFile(new URL("field-moving-frame.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 39);
const nodes = [[1, 0, 0], [0, 1, 0], [0, 0, 1], [0, 0, 0]], elements = [[0, 1, 2, 3]];
const stress = { kind: "stvenant", young: 2e6, poisson: 0.25, density: 1000 };
const material = { conductivity: 40, specificHeat: 50, density: 1000 };
const position = [0.5, -0.1, 1.2], rotation = [Math.cos(0.125), 0, 0, Math.sin(0.125)];
const body = { position, rotation, mass: 2, inertia: [0.4, 0.5, 0.6] };
const moving = { ...body, velocity: [0.05, 0, -0.02], spin: [0, 0, 0.6] };
const c = Math.cos(0.25), s = Math.sin(0.25);
const local = { position: [-0.5 * c + 0.1 * s, 0.5 * s + 0.1 * c, 1 - 1.2], rotation: [Math.cos(0.15), Math.sin(0.15), 0, 0] };
const link = { node: 2, body: 0, local };
const common = { loads: [[2, [0, 1200, 500]]], fixed: [0, 1, 3], orders: [[0, 2]], bodies: [moving], bodyLinks: [link],
    steps: 12, dt: 0.001, maxIterations: 16, tolerance: 1e-10, acceptTerminated: false };
function mechanical(options = {}) {
    return linkedModel(stress, nodes, elements, { ...common, ...options });
}
let values = 0;
for (const id of [0, 1, 2]) {
    const states = id === 2 ? thermoModel(material, stress, nodes, elements, {
        ...common, fixedPositions: common.fixed, temperatures: [300, 300, 305, 300], heat: [[2, 2000]],
        expansion: 2e-4, rest: 300, density: 1000,
    }) : mechanical({ bodies: [id === 1 ? { ...body, fixed: true } : moving] });
    assert.equal(states.length, 13);
    for (const [step, state] of states.entries()) {
        const [b] = state.bodies, [l] = state.bodyLinks, expected = rows[13 * id + step];
        assert.equal(state.converged, true);
        const actual = [id, step, state.time, ...state.positions[2], ...state.velocities[2], ...b.position, ...b.rotation,
            ...b.velocity, ...b.spin, ...l.localPosition, ...l.position, ...l.violation, ...l.reactionOnNode, ...l.reactionOnBody,
            ...l.moment, id === 2 ? state.temperatures[2] : 0, state.iterations];
        assert.equal(expected.length, 42);
        assert.equal(actual.length, expected.length);
        for (const [j, a] of actual.entries()) {
            const tol = j <= 1 || j === 41 ? 0 : j === 40 ? 1e-9 : j >= 31 ? 1e-7 : 1e-10;
            assert.ok(Math.abs(a - expected[j]) <= tol, `case ${id} step ${step} column ${j}: ${a} != ${expected[j]}`);
            values++;
        }
        if (id === 0 && step === 1) {
            assert.ok(Math.hypot(...l.moment) > 100 && b.velocity[1] > 0.1 && b.spin[2] < 0.4);
        }
    }
}
for (const options of [
    { bodies: [{ ...body, rotation: [0, 0, 0, 0] }] },
    { bodies: [{ ...body, inertia: [1, 0, 1] }] },
    { bodyLinks: [{ node: 4, body: 0 }] }, { bodyLinks: [{ node: 2, body: 1 }] },
    { bodyLinks: [link, link] }, { bodyLinks: [{ ...link, local: { ...local, rotation: [0, 0, 0, 0] } }] },
    { bodyLinks: [{ node: 0, body: 0 }], bodies: [{ ...body, fixed: true }] },
    { maxIterations: 1 }, { maxIterations: 2 ** 32 + 16 },
]) assert.throws(() => mechanical(options), RangeError);
const [initial] = mechanical({ steps: 0, bodyLinks: [{ node: 2, body: 0 }] });
assert.ok(Math.hypot(...initial.bodyLinks[0].violation) < 1e-15);
console.log(`field-moving-frame: ${values} values checked through WebAssembly, including the exact Newton iteration counts`);

// Face loads must reach the coupled solves even when a body follows the loaded node.
const pressures = [{ element: 0, face: 3, pressure: 1500, order: 3 }];
for (const solve of [
    loads => mechanical({ steps: 1, pressures: loads }),
    loads => thermoModel(material, stress, nodes, elements, {
        ...common, steps: 1, fixedPositions: common.fixed, temperatures: [300, 300, 300, 300], pressures: loads,
    }),
]) {
    const free = solve([])[1], loaded = solve(pressures)[1];
    assert.ok(loaded.converged);
    assert.ok(Math.hypot(...loaded.bodies[0].velocity.map((v, i) => v - free.bodies[0].velocity[i])) > 1e-6);
    assert.throws(() => solve([{ ...pressures[0], element: 1 }]), RangeError);
}

// Replays src/tests/rust/multicore-resistance.sh through createMulticoreSystem
// (the native replay is multicore_resistance.rs): a fixed wall prescribed by
// setBody before every step under one or two balls, in the SPINNING layout.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMulticoreSystem } from "../web/chrono.mjs";
import { add, compare, contactColumns, material, omegaParent, rotate, rows as parse, settings } from "./common/multicore_replay.mjs";

const wasm = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = parse(await readFile(new URL("multicore-resistance.csv", import.meta.url), "utf8"));
// Largest absolute difference of any column, declared before the comparison
// (as the native replay; the Wasm math library may differ in the last bits).
const TOL = 1e-12;
const dt = 1 / 256;

function bodies(id) {
    const mat = material(id === 2 ? 0 : 1 / 64);
    const wall = { fixed: true, position: [0, 0, -.125], shapes: [{ type: "box", size: [2, 2, .125], material: mat }] };
    const balls = Array.from({ length: id === 1 ? 2 : 1 }, (_, i) => {
        const mass = i ? 1.5 : 1;
        const moving = id !== 2;
        return {
            mass, inertia: [.1 * mass, .1 * mass, .1 * mass], position: [id === 1 ? (i ? .5 : -.5) : -.375, .125, .5],
            velocity: moving ? [i ? -.125 : .125, -.25, -.125] : [0, 0, 0],
            angularVelocity: moving ? [.5, 1, i ? -1 : .75] : [0, 0, .75],
            shapes: [{ type: "sphere", size: [.5], material: mat }],
        };
    });
    return [wall, ...balls];
}

function prescribe(sim, id, step) {
    const t = (step - 1) * dt;
    const drift = id === 2 ? [0, 0, 0] : [.0625, .03125, .125];
    const omega = [[0, .75, 0], [0, 0, .75], [0, 0, 0]][id];
    const half = (id === 0 ? .75 * t : omega[2] * t) / 2;
    const rotation = id === 0 ? [Math.cos(half), 0, Math.sin(half), 0] : [Math.cos(half), 0, 0, Math.sin(half)];
    sim.setBody(0, { position: add([0, 0, -.125], drift.map(x => x * t)), rotation, velocity: drift, angularVelocity: omega });
    return rotation;
}

let index = 0, worst = 0, contacts = 0;
for (const id of [0, 1, 2]) {
    const sim = await createMulticoreSystem(wasm, { ...settings("spinning", 12), bodies: bodies(id) });
    const count = id === 1 ? 2 : 1;
    for (let step = 1; step <= (id === 2 ? 4 : 64); ++step) {
        const q = prescribe(sim, id, step);
        const state = sim.step(dt);
        const row = rows[index++];
        assert.deepEqual(row.slice(0, 3), [id, step, state.contacts]);
        const [{ force, torque }] = sim.contactForces();
        const got = [...force, ...rotate(q, torque)];
        for (let i = 1; i <= 2; ++i) {
            if (i > count) got.push(0, 0, 0, 0, 0, 0, 0, 0, 0);
            else got.push(...state.bodies[i].position, ...state.bodies[i].velocity, ...omegaParent(state.bodies[i]));
        }
        got.push(...contactColumns(sim.contacts(), dt, { offset: 1, spinning: true }));
        worst = Math.max(worst, compare(got, row.slice(3), TOL, `scene ${id} step ${step}`));
        contacts += state.contacts;
    }
}
assert.equal(index, rows.length);
assert.equal(contacts, 64 + 183 + 4);

// setBody refuses a bad state and leaves the body as it was.
const sim = await createMulticoreSystem(wasm, { ...settings("spinning", 12), bodies: bodies(0) });
prescribe(sim, 0, 3);
const reference = await createMulticoreSystem(wasm, { ...settings("spinning", 12), bodies: bodies(0) });
prescribe(reference, 0, 3);
for (const bad of [
    { position: [0, NaN, 0] }, { position: [0, 0, 0], rotation: [1, 1, 0, 0] }, { position: [0, 0, 0], velocity: [Infinity, 0, 0] },
    { position: [0, 0, 0], angularVelocity: [0, 0, NaN] }, { position: [0, 0] },
]) assert.throws(() => sim.setBody(0, bad), RangeError);
assert.throws(() => sim.setBody(5, { position: [0, 0, 0] }), RangeError);
assert.deepEqual(sim.step(dt), reference.step(dt));
console.log(`multicore resistance: ${index} rows, ${contacts} contacts, largest error ${worst}`);

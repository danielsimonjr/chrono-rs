// Replays src/tests/rust/multicore-inertia.sh through createMulticoreSystem
// (the native replay is multicore_inertia.rs): a free box with a full
// inertia tensor and glancing ball impacts, the third scene in SPINNING.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMulticoreSystem } from "../web/chrono.mjs";
import { add, compare, contactColumns, material, normalized, omegaParent, rotate, rows as parse, settings } from "./common/multicore_replay.mjs";

const wasm = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = parse(await readFile(new URL("multicore-inertia.csv", import.meta.url), "utf8"));
// Largest absolute difference of any column, declared before the comparison.
const TOL = 1e-12;
const dt = 1 / 256;

function bodies(id) {
    const mat = material(1 / 64);
    const q = normalized(9, 1, 2, -3);
    const p = [.125, -.125, .25], v = [.125, -.125, .25];
    const box = {
        mass: 3, inertia: [1.25, 1.5, 1.875], products: [.09375, -.125, .0625], position: p, rotation: q, velocity: v,
        angularVelocity: [.75, -.375, .625], shapes: [{ type: "box", size: [1.25, 1, .125], material: mat }],
    };
    const local = [[-.5, .25, id ? .625 : 3], [.5, .25, .625], [.25, -.25, -.625]];
    const speed = [[.25, .125, -1], [-.25, 0, -.75], [0, .125, 1]];
    const balls = Array.from({ length: id === 2 ? 3 : 1 }, (_, i) => {
        const mass = 1 + .5 * i;
        return {
            mass, inertia: [.1 * mass, .1 * mass, .1 * mass], position: add(p, rotate(q, local[i])), velocity: add(v, rotate(q, speed[i])),
            angularVelocity: [.5, 1, i ? -1 : .75], shapes: [{ type: "sphere", size: [.5], material: mat }],
        };
    });
    return [box, ...balls];
}

let index = 0, worst = 0, contacts = 0;
for (const id of [0, 1, 2]) {
    const spinning = id === 2;
    const sim = await createMulticoreSystem(wasm, { ...settings(spinning ? "spinning" : "sliding", spinning ? 12 : 0), bodies: bodies(id) });
    let incoming = normalized(9, 1, 2, -3);
    for (let step = 1; step <= 48; ++step) {
        const state = sim.step(dt);
        const row = rows[index++];
        assert.deepEqual(row.slice(0, 3), [id, step, state.contacts]);
        const [{ force, torque }] = sim.contactForces();
        const [box, ...balls] = state.bodies;
        const got = [...force, ...rotate(incoming, torque), ...box.position, ...box.rotation, ...box.velocity, ...omegaParent(box)];
        for (const b of balls) got.push(...b.position, ...b.velocity, ...omegaParent(b));
        got.push(...contactColumns(sim.contacts(), dt, { offset: 1, spinning }));
        worst = Math.max(worst, compare(got, row.slice(3), TOL, `scene ${id} step ${step}`));
        contacts += state.contacts;
        incoming = box.rotation;
    }
}
assert.equal(index, rows.length);
assert.ok(contacts > 0);
console.log(`multicore inertia: ${index} rows, ${contacts} contacts, largest error ${worst}`);

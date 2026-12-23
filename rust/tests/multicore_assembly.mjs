// Replays src/tests/rust/multicore-assembly.sh through createMulticoreSystem
// (the native replay is multicore_assembly.rs): free boxes with full inertia
// tensors, changing contact manifolds and, in the third scene, a sphere.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMulticoreSystem } from "../web/chrono.mjs";
import { compare, contactColumns, material, normalized, omegaParent, rotate, rows as parse, settings } from "./common/multicore_replay.mjs";

const wasm = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = parse(await readFile(new URL("multicore-assembly.csv", import.meta.url), "utf8"));
// Largest absolute difference of any column, declared before the comparison.
const TOL = 1e-12;
const dt = 1 / 256;

function bodies(id) {
    const mat = material(1 / 64);
    const out = [];
    for (let i = 0; i < (id === 2 ? 3 : 2); ++i) {
        let q = [1, 0, 0, 0], p = [0, 0, 0], v = [0, 0, 0], w = [0, 0, 0], half = [1.25, 1, .125];
        if (i === 0) {
            if (id === 0) half = [.5, .5, .125];
            if (id === 2) w = [.125, -.25, .5];
            if (id === 3) [half, q, w] = [[.875, .125, .125], [16, 3, 0, 0], [-.125, 0, -.25]];
        } else if (i === 1) {
            [p, half, v] = [[.125, -.125, .4375], [.5, .375, .25], [-.25, .125, -1.25]];
            if (id === 0) [p, half, q] = [[0, 0, .265625], [.5, .5, .125], [8, 0, 0, 1]];
            else if (id === 1) [q, w] = [[32, 0, 1, 0], [0, .5, 0]];
            else if (id === 2) [q, p, w] = [[64, 1, -1, 1], [.125, -.125, .40625], [.25, -.5, .625]];
            else [p, half, q, w] = [[.125, -.0625, .375], [.125, .875, .125], [16, 0, -3, 1], [.25, -.125, .5]];
        } else {
            [half, p, v, q, w] = [[.375, .5, .25], [-.25, .25, -.40625], [.125, 0, 1.25], [32, 0, -1, 1], [.375, .25, 0]];
        }
        out.push({
            mass: 3 - .5 * i, inertia: [1.25 + .125 * i, 1.5, 1.875], products: [.09375, -.125, .0625], position: p,
            rotation: normalized(...q), velocity: v, angularVelocity: w, shapes: [{ type: "box", size: half, material: mat }],
        });
    }
    if (id === 2) out.push({
        mass: 1, inertia: [.025, .025, .025], position: [.125, -.125, .9375], velocity: [0, .125, -1.875],
        angularVelocity: [.5, 1, .75], shapes: [{ type: "sphere", size: [.25], material: mat }],
    });
    return out;
}

let index = 0, worst = 0, contacts = 0;
for (const id of [0, 1, 2, 3]) {
    const spinning = id === 2;
    const list = bodies(id);
    const boxes = spinning ? 3 : 2;
    const sim = await createMulticoreSystem(wasm, { ...settings(spinning ? "spinning" : "sliding", spinning ? 12 : 0), bodies: list });
    let incoming = list.map(b => b.rotation ?? [1, 0, 0, 0]);
    for (let step = 1; step <= 48; ++step) {
        const state = sim.step(dt);
        const row = rows[index++];
        assert.deepEqual(row.slice(0, 3), [id, step, state.contacts]);
        const forces = sim.contactForces();
        const got = state.bodies.flatMap((b, i) => [
            ...forces[i].force, ...rotate(incoming[i], forces[i].torque), ...b.position,
            ...(i < boxes ? b.rotation : []), ...b.velocity, ...omegaParent(b),
        ]);
        got.push(...contactColumns(sim.contacts(), dt, { spinning, points: true }));
        worst = Math.max(worst, compare(got, row.slice(3), TOL, `scene ${id} step ${step}`));
        contacts += state.contacts;
        incoming = state.bodies.map(b => b.rotation);
    }
}
assert.equal(index, rows.length);
assert.ok(contacts > 0);
console.log(`multicore assembly: ${index} rows, ${contacts} contacts, largest error ${worst}`);

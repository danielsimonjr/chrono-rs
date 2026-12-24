// Replays src/tests/rust/multicore-bin.sh through createMulticoreSystem (the
// native replay is multicore_bin.rs): the tilted bin of demo_MCORE_ballsNSC
// with 25 balls and a bin translating under three balls, prescribed by
// setBody before every step.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMulticoreSystem } from "../web/chrono.mjs";
import { compare, omegaParent, rotate, rows as parse } from "./common/multicore_replay.mjs";

const wasm = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = parse(await readFile(new URL("multicore-bin.csv", import.meta.url), "utf8"));
assert.equal(rows.length, 271);
// Largest absolute difference of any column (N, N·m, m, m/s, rad/s),
// declared before the comparison, as in the native replay.
const TOL = 1e-12;
const dt = .001;
const belt = [.5, .125, .0625];
const material = { friction: Math.fround(.4) };

// utils::AddBoxContainer of a 4 × 4 × 1 bin with 0.2 walls at (0, 0, 0.5) in
// the body frame, in its operation order (the floor center is
// 0.5 + (-0.6), not -0.1).
function walls() {
    const [hx, hy, hz, ht] = [2, 2, .5, .1];
    const wall = (x, y, z, size) => ({ type: "box", position: [0 + x, 0 + y, .5 + z], size: size.map(s => s * .5), material });
    return [
        wall(0, 0, -hz - ht, [4, 4, .2]), wall(-hx - ht, 0, 0, [.2, 4, 1]), wall(hx + ht, 0, 0, [.2, 4, 1]),
        wall(0, -hy - ht, 0, [4, .2, 1]), wall(0, hy + ht, 0, [4, .2, 1]),
    ];
}

function ball(mass, position, velocity = [0, 0, 0], angularVelocity = [0, 0, 0]) {
    const inertia = 2.0 / 5.0 * mass * .15 * .15;
    return { mass, inertia: [inertia, inertia, inertia], position, velocity, angularVelocity, shapes: [{ type: "sphere", size: [.15], material }] };
}

function scene(moving) {
    const tilt = moving ? 0 : Math.PI / 20;
    const bin = { fixed: true, rotation: [Math.cos(tilt / 2), 0, Math.sin(tilt / 2), 0], shapes: walls() };
    const balls = moving
        ? [ball(1, [0, 0, .15], [0, 0, 0], [0, .5, 0]), ball(1.5, [0, 0, .45]), ball(1, [1.85, 0, .15], [.75, 0, 0])]
        : Array.from({ length: 25 }, (_, i) => ball(1, [.4 * (Math.floor(i / 5) - 2), .4 * (i % 5 - 2), 1]));
    return {
        envelope: .01, bins: [10, 10, 10], mode: "sliding", iterations: { normal: 100, sliding: 100, spinning: 0 },
        tolerance: .001, alpha: 0, recoverySpeed: 10000, bodies: [bin, ...balls],
    };
}

let index = 0, worst = 0;
for (const moving of [0, 1]) {
    const options = scene(moving);
    const sim = await createMulticoreSystem(wasm, options);
    const rotation = options.bodies[0].rotation;
    for (let step = 1; step <= (moving ? 128 : 512); ++step) {
        if (moving) sim.setBody(0, { position: belt.map(x => x * ((step - 1) * dt)), velocity: belt });
        const state = sim.step(dt);
        if (!moving && step < 376 && step !== 1 && step % 64) continue;
        const row = rows[index++];
        assert.deepEqual(row.slice(0, 3), [moving, step, state.contacts]);
        const [{ force, torque }] = sim.contactForces();
        const n = state.bodies.length;
        const got = [...force, ...rotate(rotation, torque)];
        for (const i of [1, Math.floor(n / 2), n - 1]) {
            const b = state.bodies[i];
            got.push(...b.position, ...b.velocity, ...omegaParent(b));
        }
        worst = Math.max(worst, compare(got, row.slice(3), TOL, `moving ${moving} step ${step}`));
    }
}
assert.equal(index, rows.length);

// A failed step leaves the state as it was.
const sim = await createMulticoreSystem(wasm, scene(1));
const twin = await createMulticoreSystem(wasm, scene(1));
for (const invalid of [0, -1, NaN]) assert.throws(() => sim.step(invalid), RangeError);
assert.deepEqual(sim.step(dt), twin.step(dt));
console.log(`multicore bin: ${index} rows, largest error ${worst}`);

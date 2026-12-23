// Replays rust/tests/core-inactive-load.csv (src/tests/rust/core-inactive-load.sh) through Wasm with the tolerances of
// core_inactive_load.rs: a ChLoadBodyBodyBushingGeneric reads the stored velocity of a fixed body, while the step
// keeps that body at rest. 1e-11 without a stored angular velocity; 1e-8 with one, an open gap that
// core_inactive_load.rs describes (the drift of the velocity in the R loop of ChLoad.cpp:450-454).
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const tolerance = 1e-11;
const spinTolerance = 1e-8;
const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("core-inactive-load.csv", import.meta.url), "utf8");
const table = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(table.length, 4 * 301);
const dt = 1e-3;
const zero = [0, 0, 0];

for (let id = 0; id < 4; id++) {
    const world = await createSystem(module, zero);
    const velocity = id === 0 || id === 1 ? [0.5, 0, 0] : zero;
    const spin = id === 0 || id === 2 ? [0, 0, 1] : zero;
    const ground = world.addBody({ mass: 1, fixed: true });
    world.setVelocity(ground, velocity);
    world.setAngularVelocity(ground, spin);
    const free = world.addBody({ mass: 1, position: [1, 0, 0] });
    if (id === 3) world.setVelocity(free, [0, 0.2, 0]);
    world.addBushing(ground, free, {
        position: [1, 0, 0], stiffness: [10, 10, 10, 0, 0, 0], damping: [4, 4, 4, 0, 0, 0], compiledQuirks: true,
    });
    const rows = table.filter(row => row[0] === id);
    let worst = 0;
    rows.forEach((row, step) => {
        assert.equal(row[1], step);
        if (step > 0) world.step(dt);
        const { position, orientation, velocity: v, angularVelocity } = world.state(free);
        [...position, ...v, ...angularVelocity, ...orientation].forEach((value, k) => {
            worst = Math.max(worst, Math.abs(value - row[2 + k]));
        });
    });
    // The fixed body keeps its pose and its stored velocities.
    const kept = world.state(ground);
    assert.deepEqual([...kept.position, ...kept.velocity, ...kept.angularVelocity], [...zero, ...velocity, ...spin]);
    const bound = spin[2] === 0 ? tolerance : spinTolerance;
    console.log(`scene ${id}: ${rows.length} rows, largest error ${worst}`);
    assert.ok(worst <= bound, `scene ${id}: ${worst}`);
}
console.log("core_inactive_load: ok");

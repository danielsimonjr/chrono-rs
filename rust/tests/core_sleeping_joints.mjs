// Replays rust/tests/core-sleeping-joints.csv (src/tests/rust/core-sleeping-joints.sh) through Wasm with the
// tolerance of core_sleeping_joints.rs: in ChSystem::ManageSleepingBodies every link wakes the bodies it joins, also
// through a fixed body, and a rod between two asleep bodies leaves the solve.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const tolerance = 1e-11;
const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("core-sleeping-joints.csv", import.meta.url), "utf8");
const table = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(table.length, 3000);
const dt = 1e-3;

// A new world is a ChSystemNSC with the PSOR solver.
async function scene(id) {
    const world = await createSystem(module, [0, 0, 0]);
    world.setSleepingAllowed(true);
    const a = world.addBody({ mass: 1, position: [0, 0, 0], fixed: id === 2 });
    const b = world.addBody({ mass: 1, position: [1, 0, 0] });
    if (id === 0) {
        world.setVelocity(a, [0.05, 0, 0]);
        world.setVelocity(b, [0.05, 0, 0]);
    } else if (id === 1) {
        world.setAsleep(a, true);
        world.setVelocity(b, [0, 0.5, 0]);
    } else {
        world.setVelocity(b, [0, 0.02, 0]);
    }
    world.addDistance(a, b, 1);
    return { world, steps: id === 1 ? 300 : 800 };
}

for (let id = 0; id < 3; ++id) {
    const { world, steps } = await scene(id);
    const rows = table.filter(r => r[0] === id);
    let next = 0, worst = 0;
    for (let step = 1; step <= steps; ++step) {
        world.step(dt);
        for (let b = id === 2 ? 1 : 0; b < 2; ++b) {
            const row = rows[next++];
            assert.deepEqual(row.slice(0, 4), [id, step, b, world.asleep(b) ? 1 : 0]);
            const { position, orientation, velocity, angularVelocity } = world.state(b);
            [...position, ...orientation, ...velocity, ...angularVelocity].forEach((value, k) => {
                worst = Math.max(worst, Math.abs(value - row[4 + k]));
            });
        }
    }
    assert.equal(next, rows.length);
    console.log(`scene ${id}: ${rows.length} rows, largest error ${worst}`);
    assert.ok(worst <= tolerance, `scene ${id}: ${worst}`);
}

// A rejected setting leaves the bodies as they were; the next step wakes body 0 through the rod.
{
    const { world } = await scene(1);
    const before = world.state(1);
    assert.throws(() => world.setSleepLimits(1, { minSpeed: NaN }));
    assert.deepEqual(world.state(1), before);
    assert.equal(world.asleep(0), true);
    world.step(dt);
    assert.equal(world.asleep(0), false);
}
console.log("core_sleeping_joints: ok");

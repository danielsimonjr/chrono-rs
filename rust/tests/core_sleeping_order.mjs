// Replays rust/tests/core-sleeping-order.csv (src/tests/rust/core-sleeping-order.sh) through Wasm with the tolerance
// of core_sleeping_order.rs: ChSystem::ManageSleepingBodies visits joints, springs and torsion links in the order
// they were added, so a spring added before the rod that wakes its partner wakes its own body one step later.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const tolerance = 1e-11;
const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("core-sleeping-order.csv", import.meta.url), "utf8");
const table = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(table.length, 4 * 40 * 3);
const dt = 1e-3;

for (let id = 0; id < 4; ++id) {
    const world = await createSystem(module, [0, 0, 0]);
    world.setSleepingAllowed(true);
    const bodies = [0, 1, 2].map(i => world.addBody({ mass: 1, position: [i, 0, 0] }));
    world.setAsleep(bodies[0], true);
    world.setAsleep(bodies[1], true);
    world.setVelocity(bodies[2], [0, 0.5, 0]);
    const spring = () => id < 2
        ? world.addSpringAt(bodies[0], bodies[1], [0, 0, 0], [0, 0, 0], 1, 10, 1)
        : world.addTorsion(bodies[0], bodies[1], [0, 0, 1], 10, 1);
    if (id % 2 === 0) spring();
    world.addDistance(bodies[1], bodies[2], 1);
    if (id % 2 === 1) spring();
    const rows = table.filter(r => r[0] === id);
    let next = 0, worst = 0;
    for (let step = 1; step <= 40; ++step) {
        world.step(dt);
        for (const b of bodies) {
            const row = rows[next++];
            assert.deepEqual(row.slice(0, 4), [id, step, b, world.asleep(b) ? 1 : 0]);
            const { position, orientation, velocity, angularVelocity } = world.state(b);
            [...position, ...orientation, ...velocity, ...angularVelocity].forEach((value, k) => {
                worst = Math.max(worst, Math.abs(value - row[4 + k]));
            });
        }
    }
    console.log(`scene ${id}: ${rows.length} rows, largest error ${worst}`);
    assert.ok(worst <= tolerance, `scene ${id}: ${worst}`);
}
console.log("core_sleeping_order: ok");

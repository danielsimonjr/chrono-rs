// Replays rust/tests/core-collision-switch.csv (src/tests/rust/core-collision-switch.sh) through Wasm with the scenes
// and tolerances of core_collision_switch.rs: ChBody::EnableCollision of a floor, a sphere and a box during a run.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("core-collision-switch.csv", import.meta.url), "utf8");
const table = csv.trim().split("\n").map(line => line.split(",").map(Number));
const steps = 130, dt = 2e-3;
assert.equal(table.length, 4 * steps * 3);
// Step, body and state. Bodies: 0 floor, 1 box, 2 upper sphere, 3 lower sphere.
const plans = [
    [[31, 0, false], [46, 0, true], [71, 2, false], [81, 2, true], [101, 1, false], [106, 1, true]],
    [[31, 0, false], [36, 0, true], [71, 2, false], [76, 2, true], [101, 1, false], [104, 1, true]],
    [[11, 2, true]],
    [[31, 1, false], [31, 2, false], [31, 3, false], [36, 2, true], [36, 3, true], [36, 1, true]],
];
// Single-precision distances of the box round the other way at these steps (see core_collision_switch.rs).
const tolerance = (scene, step) => scene === 3 && step >= 65 ? 1e-6
    : step >= [108, Infinity, Infinity, 36][scene] ? 4e-8 : 1e-11;

async function build(scene) {
    const world = await createSystem(module, [0, 0, -9.81]);
    if (scene === 1) world.setSmc();
    world.addBody({ fixed: true, box: [4, 4, 0.2], position: [0, 0, -0.1] });
    world.addBody({ mass: 2, box: [0.4, 0.4, 0.4], inertia: [0.05, 0.05, 0.05], position: [0, 0, 0.2] });
    const inertia = [0.016, 0.016, 0.016];
    const upper = world.addBody({ mass: 1, radius: 0.2, inertia, position: [0.05, 0.02, scene === 2 ? 0.59 : 0.6] });
    if (scene === 2) world.setCollisionEnabled(upper, false);
    const lower = world.addBody({ mass: 1, radius: 0.2, inertia, position: [0.7, 0, 0.2] });
    world.setVelocity(lower, [0.5, 0.1, 0]);
    return world;
}

for (let scene = 0; scene < 4; ++scene) {
    const world = await build(scene);
    const rows = table.filter(r => r[0] === scene);
    let next = 0, worst = 0;
    for (let step = 1; step <= steps; ++step) {
        for (const [at, body, state] of plans[scene]) if (at === step) world.setCollisionEnabled(body, state);
        const ray = world.rayHit([0.05, 0.02, 2], [0.05, 0.02, -1]);
        const hit = ray ? (ray.body === 0 ? 3 : ray.body - 1) : -1;
        world.step(dt);
        for (let i = 0; i < 3; ++i) {
            const row = rows[next++];
            assert.deepEqual(row.slice(1, 4), [step, i, world.collisionEnabled(i + 1) ? 1 : 0]);
            assert.equal(row[5], hit);
            const { position, orientation, velocity, angularVelocity } = world.state(i + 1);
            [ray ? ray.point[2] : 0, ...position, ...orientation, ...velocity, ...angularVelocity].forEach((v, k) => {
                const error = Math.abs(v - row[6 + k]);
                assert.ok(error <= tolerance(scene, step), `scene ${scene}, step ${step}, body ${i}: ${error}`);
                worst = Math.max(worst, error);
            });
        }
    }
    console.log(`scene ${scene}: ${rows.length} rows, largest error ${worst}`);
}

// Rejections leave the state unchanged.
const world = await build(0);
world.step(dt);
const before = world.checkpoint();
for (const call of [
    () => world.setCollisionEnabled(4, false), () => world.setCollisionEnabled(-1, false),
    () => world.setCollisionEnabled(0.5, false), () => world.setCollisionEnabled(1, 0),
    () => world.setCollisionEnabled(1), () => world.collisionEnabled(4),
]) assert.throws(call);
assert.deepEqual(world.checkpoint(), before);
console.log("core_collision_switch: ok");

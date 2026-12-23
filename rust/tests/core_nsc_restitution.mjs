// Replays rust/tests/core-nsc-restitution.csv (src/tests/rust/core-nsc-restitution.sh) through Wasm with the
// tolerance of core_nsc_restitution.rs: a sphere of the default restitution 0.4f drops on, rests on and approaches a
// fixed floor in a ChSystemNSC, with the minimum bounce speed at 0.15 m/s and at 0.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const tolerance = 1e-11;
const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("core-nsc-restitution.csv", import.meta.url), "utf8");
const table = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(table.length, 1500);
const dt = 1e-3;
// Minimum bounce speed, start height and vertical speed of each scene.
const scenes = [[0.15, 0.6, 0], [0, 0.6, 0], [0.15, 0.5 - 1 / 2048, 0], [0, 0.5 - 1 / 2048, 0], [0.15, 0.505, -2]];

for (const [id, [bounceThreshold, z, vz]] of scenes.entries()) {
    const world = await createSystem(module, [0, 0, -9.81]);
    world.setJointSolver("chrono-psor");
    // The generator replaces the Bullet point by the exact sphere-plane point in double precision.
    world.setMeshContactMode("auto");
    world.setNsc({ friction: 0.4, bounceThreshold });
    const floor = world.addBody({ mass: 1, position: [0, 0, -0.5], fixed: true, box: [8, 8, 1] });
    world.setMaterial(floor, { friction: 0.4 });
    world.setCollisionEnvelope(floor, 0.01);
    world.setMeshBoxMargin(floor, 0);
    const sphere = world.addBody({ mass: 1, position: [0, 0, z], radius: 0.5, inertia: [0.1, 0.1, 0.1] });
    world.setMaterial(sphere, { friction: 0.4 });
    world.setCollisionEnvelope(sphere, 0.01);
    world.setVelocity(sphere, [0.2, 0, vz]);
    const rows = table.filter(r => r[0] === id);
    assert.equal(rows.length, 300);
    let worst = 0;
    for (const [step, row] of rows.entries()) {
        world.step(dt);
        assert.deepEqual(row.slice(0, 2), [id, step]);
        const { position, orientation, velocity, angularVelocity } = world.state(sphere);
        [...position, ...orientation, ...velocity, ...angularVelocity].forEach((value, k) => {
            worst = Math.max(worst, Math.abs(value - row[2 + k]));
        });
    }
    console.log(`scene ${id}: largest error ${worst}`);
    assert.ok(worst <= tolerance, `scene ${id}: ${worst}`);
}

// A minimum bounce speed below zero or not finite is rejected.
{
    const world = await createSystem(module, [0, 0, -9.81]);
    for (const bounceThreshold of [-0.1, NaN, Infinity]) {
        assert.throws(() => world.setNsc({ bounceThreshold }));
    }
}
console.log("core_nsc_restitution: ok");

// Replays rust/tests/smc-physical-step.csv (src/tests/rust/smc-physical-step.sh) through Wasm with the tolerance
// of smc_physical_step.rs: ChSystemSMC with ChContactForcePhysicalSMC in the rigid SMC step.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("smc-physical-step.csv", import.meta.url), "utf8");
const table = csv.trim().split("\n").map(line => line.split(",").map(Number));
const steps = 400;
assert.equal(table.length, 5 * steps);
const dt = 1e-3;

async function scene(id) {
    const world = await createSystem(module, id === 1 ? [2, 0, -9.81] : [0, 0, -9.81]);
    world.setSmc({ oneStep: id !== 2, slipThreshold: id === 3 ? 0.5 : 1e-4 });
    world.setSmcForceLaw(id === 1 || id === 3 ? "hertz" : "hooke");
    world.setMeshContactMode("auto");
    const floor = world.addBody({ fixed: true, box: [8, 8, 1], position: [0, 0, -0.5] });
    world.setSmcMaterial(floor, { kn: 3e4, kt: 1.2e4, gn: 30, gt: 12 });
    world.setMaterial(floor, { friction: 0.5 });
    // Envelope 0.01 m and margin 0 of the generator, and the exact sphere-plane point of its narrowphase callback.
    world.setCollisionEnvelope(floor, 0.01);
    world.setMeshBoxMargin(floor, 0);
    const z = id === 4 ? 0.5 + 1 / 256 : 0.5 - 1 / 2048;
    const sphere = world.addBody({ mass: 1, radius: 0.5, inertia: [0.1, 0.1, 0.1], position: [0, 0, z] });
    world.setVelocity(sphere, [[2, 0, 0], [1, 0, 0], [1, 0, 0], [2, 0, 0], [0.3, 0, -1]][id]);
    world.setAngularVelocity(sphere, [[0, 0, 0], [0, 2, 0], [0, -6, 0], [0, 0, 0], [0, 0, 0]][id]);
    world.setSmcMaterial(sphere, { kn: 1e4, kt: 8e3, gn: 10, gt: 8 });
    world.setMaterial(sphere, { friction: 0.4 });
    world.setCollisionEnvelope(sphere, 0.01);
    return world;
}

const tolerance = 1e-11;
for (let id = 0; id < 5; ++id) {
    const world = await scene(id);
    const rows = table.filter(r => r[0] === id);
    let worst = 0;
    for (const [step, row] of rows.entries()) {
        assert.equal(row[1], step);
        world.step(dt);
        const { position, orientation, velocity, angularVelocity } = world.state(1);
        const dot = orientation.reduce((sum, q, k) => sum + q * row[6 + k], 0);
        const q = dot < 0 ? orientation.map(x => -x) : orientation;
        [...position, ...q, ...velocity, ...angularVelocity].forEach((value, k) => {
            worst = Math.max(worst, Math.abs(value - row[3 + k]));
        });
    }
    console.log(`scene ${id}: ${worst}`);
    assert.ok(worst < tolerance, `scene ${id}: ${worst}`);
}

// Rejections leave the state unchanged: no law without SMC, unknown names, and a step with adhesion.
{
    const world = await createSystem(module, [0, 0, -9.81]);
    assert.throws(() => world.setSmcForceLaw("hooke"));
    assert.equal(world.smcForceLaw(), null);
    world.setSmc({});
    assert.throws(() => world.setSmcForceLaw("flores"));
    assert.throws(() => world.setSmcForceLaw("toString"));
    assert.equal(world.smcForceLaw(), null);
    world.setSmcForceLaw("hertz");
    assert.equal(world.smcForceLaw(), "hertz");
    world.setSmc(null);
    assert.equal(world.smcForceLaw(), null);
}
{
    const world = await scene(0);
    world.setSmcMaterial(0, { kn: 3e4, kt: 1.2e4, gn: 30, gt: 12, adhesion: 1 });
    world.setSmcMaterial(1, { kn: 1e4, kt: 8e3, gn: 10, gt: 8, adhesion: 1 });
    const before = world.state(1);
    assert.throws(() => world.step(dt));
    assert.deepEqual(world.state(1), before);
}
console.log("smc_physical_step: ok");

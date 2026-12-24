// Replays rust/tests/core-remove.csv (src/tests/rust/core-remove.sh) through Wasm with the bounds of core_remove.rs:
// ChSystem::RemoveBody and RemoveLink during a run, and the item counts of ChSystem.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const tolerance = 1e-11, dt = 2e-3;
const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("core-remove.csv", import.meta.url), "utf8");
const table = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(table.length, 470);

const small = (position, radius = 0) => ({ mass: 1, inertia: [0.02, 0.02, 0.02], position, radius });
async function scene(sleeping) {
    const world = await createSystem(module, [0, 0, -9.81]);
    world.setSleepingAllowed(sleeping);
    world.addBody({ fixed: true, box: [8, 4, 0.2], position: [2, 0, -0.1] });
    world.addBody({ mass: 2, inertia: [0.05, 0.05, 0.05], box: [0.4, 0.4, 0.4], position: [0, 0, 0.2] });
    world.addBody(small([0.05, 0.02, 0.6], 0.2));
    world.addBody(small([0.1, 0.02, 0.9], 0.1));
    for (let x = 2; x <= 5; ++x) world.addBody(small([x, 0, 1]));
    world.setAngularVelocity(6, [0, 0, 2]);
    world.setAsleep(7, sleeping);
    const links = {
        rod: world.addDistanceAt(0, 4, [1.5, 0, 1.5], [2, 0, 1], Math.SQRT1_2),
        spring: world.addSpringAt(0, 5, [1, 0, 2.1], [0, 0, 0], 0.9, 200, 2),
        torsion: world.addTorsion(0, 6, [0, 0, 1], 3, 0.1),
        ball: world.addLockSpherical(0, 7, [5, 0.3, 1]),
    };
    return { world, links };
}

async function replay(restoreAt) {
    let { world, links } = await scene(restoreAt === undefined);
    const changes = {
        11: () => world.removeJoint(links.ball), 21: () => world.removeBody(3), 31: () => world.removeJoint(links.rod),
        36: () => world.removeSpring(links.spring), 41: () => world.removeTorsion(links.torsion),
        46: () => world.removeBody(1), 51: () => assert.equal(world.addBody(small([1, 0, 0.1], 0.1)), 8),
        56: () => world.removeBody(4),
    };
    let last = 0, worst = 0;
    for (const row of table) {
        const [step, id] = row;
        if (step !== last) {
            changes[step]?.();
            if (step === restoreAt) {
                const bytes = world.checkpoint();
                world = await createSystem(module);
                world.restore(bytes);
            }
            world.step(dt);
            last = step;
        }
        const { bodies, active, sleeping, fixed, links: count } = world.itemCounts();
        assert.deepEqual([bodies, active, sleeping, fixed, count, world.asleep(id) ? 1 : 0], row.slice(2, 8));
        const { position, orientation, velocity, angularVelocity } = world.state(id);
        [...position, ...orientation, ...velocity, ...angularVelocity].forEach((value, k) => {
            const error = Math.abs(value - row[8 + k]);
            assert.ok(error <= tolerance, `step ${step}, body ${id}: ${error}`);
            worst = Math.max(worst, error);
        });
    }
    return { world, worst };
}

const { world, worst } = await replay();
console.log(`${table.length} rows, largest error ${worst}`);
const { world: restored } = await replay(60);
for (const w of [world, restored]) for (const body of [1, 3, 4]) {
    assert.throws(() => w.state(body));
    assert.throws(() => w.setVelocity(body, [0, 0, 0]));
    assert.throws(() => w.removeBody(body));
}

// Rejections leave the state unchanged.
const { world: other, links } = await scene(false);
const before = other.checkpoint(), counts = other.itemCounts();
for (const call of [
    () => other.removeBody(0), () => other.removeBody(4), () => other.removeBody(5), () => other.removeBody(6),
    () => other.removeBody(9), () => other.removeBody(-1), () => other.removeJoint(2), () => other.removeJoint(-1),
    () => other.removeJoint(0.5), () => other.removeSpring(1), () => other.removeTorsion(1), () => other.removeTorsion(2 ** 32),
]) assert.throws(call);
assert.deepEqual(other.checkpoint(), before);
assert.deepEqual(other.itemCounts(), counts);
other.removeJoint(links.rod);
assert.throws(() => other.removeJoint(links.rod));
console.log("core_remove: ok");

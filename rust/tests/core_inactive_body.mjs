// Replays rust/tests/core-inactive-body.csv (src/tests/rust/core-inactive-body.sh) through Wasm with the tolerance
// of core_inactive_body.rs: fixed and sleeping bodies keep their pose and stored velocities, which springs and SMC
// contacts read and the NSC solver does not, and ChSystem::ManageSleepingBodies puts slow bodies to sleep.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const tolerance = 1e-11;
const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("core-inactive-body.csv", import.meta.url), "utf8");
const table = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(table.length, 4490);
const dt = 1e-3;

async function scene(id) {
    const world = await createSystem(module, (id >= 1 && id <= 4) || id === 7 ? [0, 0, -9.81] : [0, 0, 0]);
    if (id === 2) {
        world.setJointSolver("chrono-psor");
        world.setMeshContactMode("auto");
        world.setNsc({ friction: 0.4 });
    } else {
        world.setSmc({});
    }
    const body = (position, velocity, spin, options = {}) => {
        const b = world.addBody({ mass: 1, position, ...options });
        world.setVelocity(b, velocity);
        world.setAngularVelocity(b, spin);
        return b;
    };
    const zero = [0, 0, 0];
    if (id === 0) {
        body(zero, [0.5, 0, 0], [0, 0, 1], { fixed: true });
        body([1.2, 0.2, 0], zero, zero, { mass: 2, inertia: [0.1, 0.2, 0.3] });
        world.addSpringAt(0, 1, [0, 0.2, 0], zero, 1, 50, 4);
        return { world, shown: [1], steps: 300 };
    }
    if (id === 1 || id === 2 || id === 7) {
        world.setSleepingAllowed(id === 7);
        if (id !== 2) world.setSmcForceLaw("hooke");
        const floor = body([0, 0, -0.5], id === 7 ? zero : [1, 0, 0], zero, { fixed: true, box: [8, 8, 1] });
        world.setSmcMaterial(floor, { kn: 3e4, kt: 1.2e4, gn: 30, gt: 12 });
        world.setMaterial(floor, { friction: id === 2 ? 0.4 : 0.5 });
        world.setCollisionEnvelope(floor, 0.01);
        world.setMeshBoxMargin(floor, 0);
        const sphere = body([0, 0, 0.5 - 1 / 2048], zero, zero, { radius: 0.5, inertia: [0.1, 0.1, 0.1] });
        world.setCollisionEnvelope(sphere, 0.01);
        world.setSmcMaterial(sphere, { kn: 1e4, kt: 8e3, gn: 10, gt: 8 });
        world.setMaterial(sphere, { friction: 0.4 });
        return { world, shown: [1], steps: id === 7 ? 800 : 300 };
    }
    if (id === 3 || id === 4) {
        body(zero, [1, 0, 2], [0, 0, 1]);
        return { world, shown: [0], steps: 300 };
    }
    world.setSleepingAllowed(true);
    if (id === 5) {
        body(zero, [0.05, 0.02, 0], [0, 0, 0.01]);
        body([0, 3, 0], zero, zero, { fixed: true });
        body([0, 2, 0], [0.05, 0, 0], zero);
        world.addSpringAt(1, 2, zero, zero, 1, 0, 0.5);
        return { world, shown: [0, 2], steps: 800 };
    }
    body(zero, zero, zero);
    world.setAsleep(0, true);
    body([1, 0, 0], [0.5, 0, 0], zero);
    world.addSpringAt(0, 1, zero, zero, 1, 10, 1);
    return { world, shown: [0, 1], steps: 300 };
}

for (let id = 0; id < 8; ++id) {
    const { world, shown, steps } = await scene(id);
    const rows = table.filter(r => r[0] === id);
    let next = 0, worst = 0, fixed = false;
    for (let step = 0; step < steps; ++step) {
        if ((id === 3 || id === 4) && (step === 10 || step === 20)) {
            fixed = id === 3 && step === 10;
            if (id === 3) world.setFixed(0, step === 10);
            else world.setAsleep(0, step === 10);
        }
        world.step(dt);
        for (const b of shown) {
            if (fixed) continue;
            const row = rows[next++];
            assert.deepEqual(row.slice(0, 4), [id, step, b, world.asleep(b) ? 1 : 0]);
            const { position, orientation, velocity, angularVelocity } = world.state(b);
            const motion = [...velocity, ...angularVelocity, ...world.acceleration(b), ...world.angularAcceleration(b)];
            // The accelerations are velocity differences over one step: compare them as velocity changes.
            [...position, ...orientation, ...motion].forEach((value, k) => {
                worst = Math.max(worst, Math.abs(value - row[4 + k]) * (k < 13 ? 1 : dt));
            });
        }
    }
    assert.equal(next, rows.length);
    console.log(`scene ${id}: ${rows.length} rows, largest error ${worst}`);
    assert.ok(worst <= tolerance, `scene ${id}: ${worst}`);
}

// Rejections leave the state unchanged.
{
    const world = await createSystem(module, [0, 0, 0]);
    const b = world.addBody({ mass: 1 });
    assert.throws(() => world.setAsleep(b, 1));
    assert.throws(() => world.setAsleep(5, true));
    assert.equal(world.asleep(b), false);
    assert.throws(() => world.asleep(5));
    assert.throws(() => world.setSleepLimits(b, { time: -1 }));
    assert.throws(() => world.setSleepLimits(b, { minSpeed: 1e39 }));
    assert.throws(() => world.setSleepLimits(b, { minAngularSpeed: NaN }));
    // The getters return the ChBody defaults, then the stored float32 values; a refused call changed nothing.
    assert.deepEqual(world.sleepLimits(b), { allowed: true, time: Math.fround(0.6), minSpeed: Math.fround(0.1),
        minAngularSpeed: Math.fround(0.04) });
    world.setSleepLimits(b, { allowed: false, time: 1.5, minSpeed: 0.25, minAngularSpeed: 0.125 });
    assert.deepEqual(world.sleepLimits(b), { allowed: false, time: 1.5, minSpeed: 0.25, minAngularSpeed: 0.125 });
    assert.throws(() => world.sleepLimits(5));
    assert.throws(() => world.setSleepingAllowed(1));
    assert.equal(world.sleepingAllowed(), false);
    world.setSleepingAllowed(true);
    assert.equal(world.sleepingAllowed(), true);
}
console.log("core_inactive_body: ok");

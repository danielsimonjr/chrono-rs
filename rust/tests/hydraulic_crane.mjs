// Implicit hydraulic crane. Each step reads only the new command and transverse force.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("hydraulic-crane.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
const dt = 5e-4;
const angle = Math.PI / 6;
const tip = [Math.cos(angle), 0, Math.sin(angle)];
const zero = [0, 0, 0];

async function crane() {
    const world = await createSystem(module, [0, 0, -9.8]);
    const ground = world.addBody({ fixed: true });
    const boom = world.addBody({ mass: 500, position: tip.map(x => x / 2) });
    world.setOrientation(boom, [Math.cos(angle / 2), 0, -Math.sin(angle / 2), 0]);
    const ball = world.addBody({ mass: 100, position: [tip[0], 0, tip[2] - .3] });
    assert.equal(world.addAccumulator(ball), 0);
    assert.equal(world.addRevolute(ground, boom, zero, [0, -1, 0]), 0);
    assert.equal(world.addSpherical(boom, ball, tip), 1);
    assert.equal(world.addHydraulic(ground, boom, {
        anchorA: [Math.sqrt(3) / 2, 0, 0], cylinder: { lengths: [.221, .221] }, pressure: [4.163e6, 3.461e6, 0],
    }), 0);
    return world;
}

function measure(world) {
    const { spool, pressure, stroke, speed, force } = world.hydraulicState(0);
    const values = [spool, pressure[0], pressure[1], stroke, speed, force];
    for (const id of [1, 2]) {
        const b = world.state(id), applied = world.appliedLoad(id);
        values.push(...b.position, ...b.orientation, ...b.velocity, ...b.angularVelocity,
            ...applied.force, ...applied.torque);
    }
    // Joint insertion indices. Reactions are on the ground and boom respectively.
    for (const index of [0, 1]) {
        const load = world.hydraulicJointReaction(index);
        values.push(...load.force, ...load.torque);
    }
    return values;
}

assert.equal(rows.length, 80);
function tolerance(i) {
    if (i === 5) return 1e-14;
    if (i <= 7) return .01;
    if (i === 8 || i >= 11 && i <= 17 || i >= 30 && i <= 36) return 3e-12;
    if (i === 9 || i >= 18 && i <= 23 || i >= 37 && i <= 42) return 2e-9;
    if (i <= 48) return 4e-5;
    return (i - 49) % 6 < 3 ? 6e-4 : 5e-7;
}
for (const lateral of [false, true]) {
    const world = await crane();
    assert.throws(() => world.hydraulicJointReaction(0), RangeError);
    for (let step = 1; step <= 40; ++step) {
        const row = rows[40 * lateral + step - 1];
        assert.equal(row.length, 61);
        assert.deepEqual(row.slice(0, 2), [+lateral, step]);
        world.setHydraulicCommand(0, row[2]);
        world.emptyAccumulator(2, 0);
        world.accumulateForce(2, 0, [0, row[3], 0], zero, true);
        const corrections = world.stepImplicitHydraulics(dt, 50, 1e-4);
        // SparseQR and reduced Cholesky can stop at different corrections.
        assert.ok(Math.abs(corrections - row[4]) <= 3);
        assert.ok(Math.abs(world.time - dt * step) < 1e-15);
        const pin = world.hydraulicJointReaction(0), sphere = world.hydraulicJointReaction(1);
        for (const [id, mass] of [[1, 500], [2, 100]]) {
            const acceleration = world.acceleration(id);
            world.appliedLoad(id).force.forEach((f, i) => {
                const reaction = id === 1 ? sphere.force[i] - pin.force[i] : -sphere.force[i];
                assert.ok(dt * Math.abs(f + reaction - mass * acceleration[i]) <= 1e-4);
            });
        }
        const values = measure(world);
        assert.equal(values.length, 56);
        values.forEach((value, i) => {
            const col = i + 5;
            assert.ok(Math.abs(value - row[col]) <= tolerance(col),
                `lateral=${lateral}, step ${step} field ${col}: ${value} vs ${row[col]}`);
        });
        if (step === 20) {
            const before = world.checkpoint();
            assert.throws(() => world.stepImplicitHydraulics(dt, 1, 1e-4), RangeError);
            assert.deepEqual(world.checkpoint(), before);
            assert.deepEqual(measure(world), values);
            world.restore(before);
            assert.throws(() => world.hydraulicJointReaction(1), RangeError);
        }
    }
    for (const id of [-1, .5, 2, 2 ** 32, NaN]) {
        assert.throws(() => world.hydraulicJointReaction(id), RangeError);
    }
    world.step(dt);
    assert.throws(() => world.hydraulicJointReaction(0), RangeError);
}

for (const duplicate of [true, false]) {
    const world = await crane();
    if (duplicate) world.addSpherical(1, 2, tip);
    else world.addLockRevolute(0, 1, zero, [1, 0, 0, 0]);
    const before = world.checkpoint();
    assert.throws(() => world.stepImplicitHydraulics(dt, 50, 1e-4), RangeError);
    assert.deepEqual(world.checkpoint(), before);
}

// 48 independent scalar rows, then an excessive iteration budget and a 49th row.
{
    const world = await createSystem(module, zero);
    world.addBody({ fixed: true });
    for (let i = 1; i <= 17; ++i) {
        const p = [i, 0, 0];
        world.addBody({ position: p });
        if (i === 1) world.addHydraulic(0, 1, { pressure: zero });
        assert.equal(world.addSpherical(0, i, p), i - 1);
        if (i === 16) {
            assert.equal(world.stepImplicitHydraulics(dt, 1), 0);
            assert.deepEqual(world.hydraulicJointReaction(15).force, zero);
            const before = world.checkpoint();
            assert.throws(() => world.stepImplicitHydraulics(dt, 100000), RangeError);
            assert.deepEqual(world.checkpoint(), before);
        }
    }
    const before = world.checkpoint();
    assert.throws(() => world.stepImplicitHydraulics(dt), RangeError);
    assert.deepEqual(world.checkpoint(), before);
}

// Post-step force residual and independent contact reactions from ChBody.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

// The generator of this scene uses no envelope unless a case sets one.
function addSharp(world, spec = {}) {
    const id = world.addBody(spec);
    world.setCollisionEnvelope(id, 0);
    return id;
}

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("body-applied.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(row => row.split(",").map(Number));
assert.equal(rows.length, 64);
const zero = { force: [0, 0, 0], torque: [0, 0, 0] };
const dt = 1 / 1024;
for (const smc of [false, true]) for (const gyro of [false, true]) {
    const world = await createSystem(module, [0, 0, -2]);
    world.setMeshContactMode("scalar");
    world.setJointSolver("chrono-psor");
    if (smc) world.setSmc({ model: "hooke", useMaterialProperties: false });
    else world.setNsc({ friction: .125, restitution: 0, recovery: 1, maxRecoverySpeed: .01 });
    world.setMaxPenetrationRecoverySpeed(.01);
    const add = (mass, position, vertices) => addSharp(world, {
        mass, position, mesh: { vertices, triangles: [[0, 1, 2]], sweepRadius: 1 / 32 },
    });
    const plate = add(5, [0, 0, 0], [[-2, -2, 0], [2, -2, 0], [0, 2, 0]]);
    const tip = add(3, [-.0625, 0, .0625 - dt], [[.0625, 0, 0], [-.2, .2, .25], [.2, .2, .25]]);
    world.setAngularVelocity(tip, [.5, 1, 2]);
    world.setVelocity(tip, [.125, .125, -.125]);
    for (const id of [plate, tip]) {
        world.setInertia(id, [1, 1.25, 1.5]);
        world.setUseGyroTorque(id, gyro);
        world.setMaterial(id, { friction: .125, restitution: 0 });
        if (smc) world.setSmcMaterial(id, { kn: 8192, kt: 512, gn: 0, gt: 0 });
    }
    world.addSpringAt(plate, tip, [.25, .125, 0], [0, -.125, .25], .375, 64, 2);
    const slot = world.addAccumulator(tip);
    assert.deepEqual(world.appliedLoad(tip), zero);
    assert.throws(() => world.appliedLoad(2), RangeError);
    for (let n = 1; n <= 16; ++n) {
        world.emptyAccumulator(tip, slot);
        world.accumulateForce(tip, slot, [1, -.25, n <= 8 ? -8 : 256], [.125, 0, -.25], true);
        world.accumulateTorque(tip, slot, [.5, .25, -.125]);
        world.step(dt);
        world.accumulateTorque(tip, slot, [.25, 0, 0], true);
        // The first query samples all bodies, even the other body's accumulators.
        world.appliedLoad(plate);
        world.accumulateTorque(tip, slot, [16, 0, 0], true);
        const values = [+smc, +gyro, n, world.contactReports().length];
        for (const id of [plate, tip]) {
            const { position, velocity, angularVelocity } = world.state(id);
            const applied = world.appliedLoad(id);
            const contact = world.contactWrench(id);
            values.push(...position, ...velocity, ...angularVelocity, ...applied.force, ...applied.torque,
                ...contact.force, ...contact.torque);
        }
        const row = rows[32 * smc + 16 * gyro + n - 1];
        assert.equal(values.length, row.length);
        values.forEach((value, i) => {
            const tolerance = i < 4 ? 0 : 1e-11;
            assert.ok(Math.abs(value - row[i]) <= tolerance, `step ${n} field ${i}: ${value} vs ${row[i]}`);
        });
        if (n === 8) {
            const saved = world.checkpoint(), before = world.appliedLoad(tip);
            world.contacts();
            assert.throws(() => world.step(-dt), RangeError);
            assert.deepEqual(world.appliedLoad(tip), before);
            assert.deepEqual(world.checkpoint(), saved);
            world.restore(saved);
            assert.deepEqual(world.appliedLoad(tip), zero);
        }
    }
}

// A failed trial leaves the previous residual and pending load untouched.
{
    const world = await createSystem(module, [0, 0, -1]);
    const id = addSharp(world, { mass: 2 });
    world.applyForceAt(id, [0, 2, 0], [1, 0, 0]);
    world.step(dt);
    world.applyForce(id, [1, 0, 0]);
    const before = { force: [0, 2, -2], torque: [0, 0, 2] };
    assert.deepEqual(world.appliedLoad(id), before);
    const saved = world.checkpoint();
    assert.throws(() => world.step(Number.MAX_VALUE), RangeError);
    assert.deepEqual(world.appliedLoad(id), before);
    assert.deepEqual(world.checkpoint(), saved);
    world.step(dt);
    assert.deepEqual(world.appliedLoad(id), { force: [1, 0, -2], torque: [0, 0, 0] });
}

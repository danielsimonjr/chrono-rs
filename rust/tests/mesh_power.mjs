// Loaded, moving mesh contact under a reversing linear motor.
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
const csv = await readFile(new URL("mesh-power.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(row => row.split(",").map(Number));
assert.equal(rows.length, 80);

for (const resistance of [false, true]) {
    const world = await createSystem(module, [0, 0, 0]);
    world.setSpringDamper();
    world.setNsc({ friction: .125, restitution: 0, recovery: 1, maxRecoverySpeed: .01 });
    world.setMaxPenetrationRecoverySpeed(.01);
    world.setMeshContactMode("scalar");
    world.setJointSolver("chrono-psor");
    world.setChronoPsorSettings({ maxIterations: 50, tolerance: 0 });
    const dt = 1 / 1024;
    addSharp(world, { fixed: true });
    const add = (mass, position, vertices) => addSharp(world, {
        mass, position, mesh: { vertices, triangles: [[0, 1, 2]], sweepRadius: 1 / 32 },
    });
    const plate = add(5, [0, 0, 0], [[-2, -2, 0], [2, -2, 0], [0, 2, 0]]);
    const tip = add(3, [-.0625, 0, .0625 - dt], [[.0625, 0, 0], [-.2, .2, .25], [.2, .2, .25]]);
    world.setAngularVelocity(tip, [.5, 1, 2]);
    world.setVelocity(tip, [.125, .125, -.125]);
    if (resistance) for (const id of [plate, tip])
        world.setContactResistance(id, { rolling: 1 / 32, spinning: 1 / 64 });
    world.addPrismatic(0, plate, [0, 0, 0], [1, 0, 0]);
    const drive = world.addLinearMotor(0, plate, [0, 0, 0], [1, 0, 0], 0);
    world.setMotorWorkEnabled(drive);
    const initial = world.checkpoint();
    assert.equal(world.contactWorkEnabled(), false);
    assert.throws(() => world.contactWork(plate), RangeError);
    assert.throws(() => world.setContactWorkEnabled(1), RangeError);
    assert.deepEqual(world.contactPowers(), []);
    world.setContactWorkEnabled();
    assert.throws(() => world.contactWork(3), RangeError);
    assert.equal(world.contactWork(plate).work, 0);
    world.restore(world.checkpoint());
    assert.equal(world.contactWorkEnabled(), true);
    world.setContactWorkEnabled(false);
    assert.deepEqual(world.checkpoint(), initial);
    world.setContactWorkEnabled();
    for (let n = 1; n <= 40; ++n) {
        const speed = n <= 8 ? .5 : n <= 16 ? -.75 : n <= 24 ? .25 : 0;
        const load = n <= 28 ? -96 : 1024;
        world.setMotorSpeed(drive, speed);
        world.applyForce(tip, [0, 0, load]);
        world.step(dt);
        const hits = world.contactReports(), powers = world.contactPowers();
        assert.equal(powers.length, hits.length);
        const m = world.motorWork(drive);
        const actual = [Number(resistance), n, speed, load, hits.length, m.effort, m.speed, m.power, m.work];
        for (const id of [plate, tip]) {
            const { position, velocity, angularVelocity } = world.state(id);
            actual.push(...position, ...velocity, ...angularVelocity, ...world.contactLoad(id).force);
        }
        for (const id of [plate, tip]) {
            const { power, forcePower, couplePower, work, forceWork, coupleWork } = world.contactWork(id);
            actual.push(power, forcePower, couplePower, work, forceWork, coupleWork);
            assert.equal(power, forcePower + couplePower);
            assert.equal(work, forceWork + coupleWork);
        }
        for (const [i, { a, force, torque }] of hits.entries()) {
            const { powerA, powerB, normal, sliding, rolling, spinning } = powers[i];
            const sign = a === plate ? 1 : -1;
            actual.push(...force.map(x => x * sign), ...torque.map(x => x * sign),
                ...(a === plate ? [powerA, powerB] : [powerB, powerA]), normal, sliding, rolling, spinning);
            assert.ok(Math.abs(powerA + powerB - normal - sliding - rolling - spinning) < 1e-10);
        }
        const row = rows[n - 1 + (resistance ? 40 : 0)];
        assert.equal(actual.length, row.length);
        actual.forEach((x, i) => {
            const precise = (i >= 9 && i < 18) || (i >= 21 && i < 30)
                || [6, 8, 36, 37, 38, 42, 43, 44].includes(i);
            const tol = i < 5 ? 0 : precise ? 1e-10 : 1e-8;
            assert.ok(Math.abs(x - row[i]) <= tol, `step ${n} field ${i}: ${x} vs ${row[i]}`);
        });
        if (n === 8 || n === 28) {
            const before = world.contactWork(tip), saved = world.checkpoint();
            world.setContactWorkEnabled();
            world.contacts();
            assert.throws(() => world.step(-dt), RangeError);
            assert.deepEqual(world.contactPowers(), powers);
            assert.deepEqual(world.contactWork(tip), before);
            assert.deepEqual(world.checkpoint(), saved);
            world.restore(saved);
            assert.deepEqual(world.contactPowers(), []);
            assert.deepEqual(world.contactReports(), []);
            assert.deepEqual(world.contactWork(tip), { ...before, power: 0, forcePower: 0, couplePower: 0 });
            assert.deepEqual(world.motorWork(drive), m);
            assert.deepEqual(world.checkpoint(), saved);
        }
    }
}

// Equal and opposite power at two simultaneous penalty contacts.
const trapped = await createSystem(module, [0, 0, 0]);
trapped.setSpringDamper();
trapped.setContactWorkEnabled();
for (const x of [-.875, 0, .875]) {
    const id = addSharp(trapped, { radius: .5, position: [x, 0, 0], fixed: x !== 0 });
    trapped.setMaterial(id, { stiffness: 64, damping: 0 });
}
trapped.setVelocity(1, [.25, 0, 0]);
trapped.step(1 / 1024);
const witnesses = trapped.contactPowers();
assert.equal(witnesses.length, 2);
for (const [i, { a, force }] of trapped.contactReports().entries()) {
    const p = witnesses[i];
    const expected = (a === 1 ? -.25 : .25) * force[0];
    assert.equal(Math.abs(expected), 2);
    assert.equal(a === 1 ? p.powerA : p.powerB, expected);
    assert.equal(p.normal, expected);
}
assert.equal(trapped.contactWork(1).work, 0);

// Finite motion, overflowing power. Preserve both the cumulative and
// instantaneous readings on failure, then retry with metering disabled.
const huge = await createSystem(module, [0, 0, 0]);
huge.setSpringDamper();
for (const x of [0, .875]) addSharp(huge, { radius: .5, position: [x, 0, 0] });
huge.setContactWorkEnabled();
huge.step(1 / 1024);
const last = huge.contactPowers();
for (const id of [0, 1]) huge.setMaterial(id, { stiffness: 1e160 });
const snapshot = huge.checkpoint();
assert.throws(() => huge.step(1 / 1024), RangeError);
assert.deepEqual(huge.contactPowers(), last);
assert.deepEqual(huge.checkpoint(), snapshot);
huge.setContactWorkEnabled(false);
huge.step(1 / 1024);
assert.deepEqual(huge.contactPowers(), []);
assert.equal(huge.contactReports().length, 1);

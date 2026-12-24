// Two spinning tips alternately lose and regain contact with a moving plate.
// The C++ callback reports direct couples separately from GetContactTorque.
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
const csv = await readFile(new URL("mesh-power-group.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(row => row.split(",").map(Number));
assert.equal(rows.length, 80);
const zero = [0, 0, 0];
const empty = { force: zero, torque: zero, couple: zero };
const dot = (x, y) => x.reduce((s, v, i) => s + v * y[i], 0);

for (const allRolling of [false, true]) {
    const world = await createSystem(module, zero);
    world.setNsc({ friction: .125, restitution: 0, recovery: 1, maxRecoverySpeed: .01 });
    world.setMeshContactMode("scalar");
    world.setJointSolver("chrono-psor");
    world.setChronoPsorSettings({ maxIterations: 12, tolerance: 0 });
    const dt = 1 / 1024;
    addSharp(world, { fixed: true });
    const add = (mass, position, vertices) => addSharp(world, {
        mass, position, mesh: { vertices, triangles: [[0, 1, 2]], sweepRadius: 1 / 32 },
    });
    const plate = add(5, zero, [[-2, -2, 0], [2, -2, 0], [0, 2, 0]]);
    const shape = [[.0625, 0, 0], [-.2, .2, .25], [.2, .2, .25]];
    const tip = add(3, [-.0625, -.5, .0625 - 4 * dt], shape);
    const second = add(4, [-.0625, .5, .0625 - 4 * dt], shape);
    const bodies = [plate, tip, second];
    world.setAngularVelocity(tip, [.5, 1, 2]);
    world.setVelocity(tip, [.125, .125, -.125]);
    world.setAngularVelocity(second, [-.5, .75, -1.25]);
    world.setVelocity(second, [-.125, .25, -.25]);
    for (const id of bodies) if (allRolling || id !== tip)
        world.setContactResistance(id, { rolling: 1 / 32, spinning: 1 / 64 });
    world.addPrismatic(0, plate, zero, [1, 0, 0]);
    const drive = world.addLinearMotor(0, plate, zero, [1, 0, 0], 0);
    world.setMotorWorkEnabled(drive);
    world.setContactWorkEnabled();
    assert.deepEqual(world.contactWrench(plate), empty);
    for (const id of [-1, 1.5, 4]) assert.throws(() => world.contactWrench(id), RangeError);
    for (let n = 1; n <= 40; ++n) {
        const speed = n <= 8 ? .5 : n <= 16 ? -.75 : n <= 24 ? .25 : 0;
        const load = n <= 28 ? -96 : 1024;
        world.setMotorSpeed(drive, speed);
        world.applyForce(tip, [0, 0, load]);
        world.applyForce(second, [0, 0, n <= 32 ? -256 : 1024]);
        if (n === 5 || n === 18) world.setCollisionFilter(tip, 0, 0);
        if (n === 8 || n === 19) world.setCollisionFilter(tip, 0, 0x7fff);
        if (n === 27 || n === 30) world.setCollisionFilter(second, 0, n === 27 ? 0 : 0x7fff);
        if (n === 8 || n === 18 || n === 30) {
            const saved = world.checkpoint(), work = world.contactWork(plate).work;
            const prior = world.contactWrench(plate);
            world.contacts();
            assert.throws(() => world.step(-dt), RangeError);
            assert.deepEqual(world.contactWrench(plate), prior);
            assert.deepEqual(world.checkpoint(), saved);
            world.restore(saved);
            assert.equal(world.contactWork(plate).work, work);
            assert.deepEqual(world.contactWrench(plate), empty);
            assert.deepEqual(world.checkpoint(), saved);
        }
        world.step(dt);
        const hits = world.contactReports(), powers = world.contactPowers();
        const m = world.motorWork(drive);
        const actual = [Number(allRolling), n, speed, load, hits.length, m.effort, m.speed, m.power, m.work];
        for (const id of bodies) {
            const { position, velocity, angularVelocity } = world.state(id);
            const { force, torque, couple } = world.contactWrench(id);
            actual.push(...position, ...velocity, ...angularVelocity, ...force, ...torque, ...couple);
            const load = world.contactLoadAt(id, position);
            assert.deepEqual(load.force, force);
            load.torque.forEach((t, i) => assert.ok(Math.abs(t - torque[i] - couple[i]) < 1e-10));
            const work = world.contactWork(id);
            assert.ok(Math.abs(dot(velocity, force) + dot(angularVelocity, torque) - work.forcePower) < 1e-10);
            assert.ok(Math.abs(dot(angularVelocity, couple) - work.couplePower) < 1e-10);
        }
        for (const id of bodies) {
            const { power, forcePower, couplePower, work, forceWork, coupleWork } = world.contactWork(id);
            actual.push(power, forcePower, couplePower, work, forceWork, coupleWork);
        }
        for (const [i, { a, b, force, torque }] of hits.entries()) {
            const { powerA, powerB, normal, sliding, rolling, spinning } = powers[i];
            const sign = a === plate ? 1 : -1;
            actual.push(a === plate ? b : a, ...force.map(x => x * sign), ...torque.map(x => x * sign),
                ...(a === plate ? [powerA, powerB] : [powerB, powerA]), normal, sliding, rolling, spinning);
        }
        const row = rows[n - 1 + (allRolling ? 40 : 0)];
        assert.equal(actual.length, row.length);
        actual.forEach((x, i) => {
            const exact = i < 5 || (i >= 81 && (i - 81) % 13 === 0);
            const motion = i >= 9 && i < 63 && (i - 9) % 18 < 9;
            const work = i >= 63 && i < 81 && (i - 63) % 6 >= 3;
            const tol = exact ? 0 : motion || work || i === 6 || i === 8 ? 1e-10 : 1e-8;
            assert.ok(Math.abs(x - row[i]) <= tol, `step ${n} field ${i}: ${x} vs ${row[i]}`);
        });
    }
}

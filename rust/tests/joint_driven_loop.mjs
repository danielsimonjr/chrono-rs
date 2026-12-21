// Finite-budget PSOR, a prescribed support and a reversed redundant rod.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const text = await readFile(new URL("joint-driven-loop.csv", import.meta.url), "utf8");
const rows = text.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 256);

const limited = await readFile(new URL("joint-limited-loop.csv", import.meta.url), "utf8");
const limitedRows = limited.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(limitedRows.length, 512);
for (const [cap, scene] of [[null, rows], [1/32, limitedRows.slice(0, 256)], [1/512, limitedRows.slice(256)]]) {
    for (const tracked of [false, true]) await compare(tracked, cap, scene);
}

async function compare(tracked, cap, scene) {
    const world = await createSystem(module, [0, 0, 0]);
    world.setNsc();
    assert.equal(world.maxPenetrationRecoverySpeed(), null);
    world.setMaxPenetrationRecoverySpeed(cap);
    assert.throws(() => world.setMaxPenetrationRecoverySpeed(-1), RangeError);
    assert.equal(world.maxPenetrationRecoverySpeed(), cap);
    world.setJointSolver("chrono-psor");
    world.setChronoPsorSettings({ maxIterations: 12, tolerance: 0 });
    world.addBody({ fixed: true });
    const mount = [0, 0, .375], z = [0, 0, 1];
    for (const [i, position] of [mount, [.625, -.125, .125], [1.25, .25, -.375]].entries()) {
        const id = world.addBody({ position, mass: [2, 1, 3][i] });
        world.setInertia(id, [.5, .5, .5]);
    }
    const guide = world.addPrismatic(0, 1, mount, z);
    assert.throws(() => world.addTrackedLinearMotor(0, 1, mount, z, 0, -1), RangeError);
    const motor = tracked ? world.addTrackedLinearMotor(0, 1, mount, z, 0)
        : world.addLinearMotor(0, 1, mount, z, 0);
    if (!tracked) assert.throws(() => world.linearMotorTarget(motor), RangeError);
    const pa = [0, .25, .125], pc = [1, .25, .5], length = Math.hypot(1, .375);
    const rod = world.addDistanceAt(1, 3, pa, pc, length);
    world.addUniversal(1, 2, [.25, .125, 0], [1, 0, 0], [0, 1, 0]);
    world.addUniversal(2, 3, [1, .125, 0], [1, 0, 0], [0, 1, 0]);
    const reversed = world.addDistanceAt(3, 1, pc, pa, length);
    let target = 0;
    for (let n = 1; n <= 128; ++n) {
        const speed = n <= 32 ? .25 : n <= 64 ? -.375 : n <= 96 ? .125 : 0;
        world.setMotorSpeed(motor, speed);
        world.step(1 / 1024);
        target += speed / 1024;
        if (tracked) assert.equal(world.linearMotorTarget(motor), target);
        const pos = world.state(1).position[2] - mount[2];
        const actual = [Number(tracked), n, speed, target, pos, world.driveReaction(motor),
            world.distanceReaction(rod), world.distanceReaction(reversed)];
        for (const id of [1, 2, 3]) {
            const { position, velocity, orientation, angularVelocity } = world.state(id);
            actual.push(...position, ...velocity, ...orientation, ...angularVelocity);
        }
        let row = scene[(tracked ? 128 : 0) + n - 1];
        if (cap !== null) {
            assert.equal(row[0], cap);
            row = row.slice(1);
            const { force, torque } = world.prismaticReactions(guide)[0];
            actual.push(...force, ...torque);
        }
        assert.equal(actual.length, row.length);
        actual.forEach((x, i) => {
            const tol = i < 4 ? 0 : (i >= 5 && i <= 7) || i >= 47 ? 1e-8 : 1e-10;
            assert.ok(Math.abs(x - row[i]) <= tol, `step ${n} field ${i}: ${x} vs ${row[i]}`);
        });
        if (n === 32 || n === 65) {
            const bytes = world.checkpoint();
            world.restore(bytes);
            assert.deepEqual(world.checkpoint(), bytes);
            assert.equal(world.maxPenetrationRecoverySpeed(), cap);
        }
        if (n === 128) assert.ok(tracked ? Math.abs(pos) < 1e-9 : Math.abs(pos) > 1e-7);
    }
}

// Limiting the correction to zero retains the integral and the prescribed rate.
const system = await createSystem(module);
system.addBody({ fixed: true });
system.addBody({});
const index = system.addTrackedLinearMotor(0, 1, [0, 0, 0], [1, 0, 0], 2, 0);
system.step(.125);
assert.equal(system.linearMotorTarget(index), .25);
assert.ok(Math.abs(system.state(1).velocity[0] - 2) < 1e-10);
const before = system.checkpoint();
assert.throws(() => system.step(Number.MAX_VALUE));
assert.deepEqual(system.checkpoint(), before);

for (const [mode, length, incoming, expected] of [
    ["max", 2, 1, 1], ["min", .5, -1, -1], // Slack is not clamped.
    ["max", .5, 0, -.125], ["min", 2, 0, .125],
    ["rod", .5, 0, -.125], ["rod", 2, 0, .125],
]) {
    const world = await createSystem(module, [0, 0, 0]);
    world.addBody({ fixed: true });
    world.addBody({ position: [1, 0, 0] });
    world.setVelocity(1, [incoming, 0, 0]);
    world.addDistance(0, 1, length, mode);
    world.setMaxPenetrationRecoverySpeed(.125);
    world.step(.125);
    assert.ok(Math.abs(world.state(1).velocity[0] - expected) < 1e-10);
}

const pair = await createSystem(module, [0, 0, 0]);
pair.addBody({ radius: .5, fixed: true });
pair.addBody({ radius: .5, position: [.875, 0, 0] });
pair.setJointSolver("chrono-psor");
pair.setNsc({ friction: 0, restitution: .5, recovery: 1, maxRecoverySpeed: .5 });
const saved = pair.checkpoint();
for (const [limit, incoming, expected] of [[.125, 0, .125], [0, 0, 0], [0, -2, 1], [null, 0, .5]]) {
    pair.setMaxPenetrationRecoverySpeed(limit);
    const bytes = pair.checkpoint();
    pair.restore(bytes);
    assert.equal(pair.maxPenetrationRecoverySpeed(), limit);
    if (limit === null) assert.deepEqual(bytes, saved);
    pair.setVelocity(1, [incoming, 0, 0]);
    pair.step(1 / 1024);
    assert.ok(Math.abs(pair.state(1).velocity[0] - expected) < 1e-10);
    pair.restore(bytes);
}

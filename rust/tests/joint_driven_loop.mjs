// Finite-budget PSOR, a prescribed support and a reversed redundant rod.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const text = await readFile(new URL("joint-driven-loop.csv", import.meta.url), "utf8");
const rows = text.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 256);

for (const tracked of [false, true]) {
    const world = await createSystem(module, [0, 0, 0]);
    world.setNsc();
    world.setJointSolver("chrono-psor");
    world.setChronoPsorSettings({ maxIterations: 12, tolerance: 0 });
    world.addBody({ fixed: true });
    const mount = [0, 0, .375], z = [0, 0, 1];
    for (const [i, position] of [mount, [.625, -.125, .125], [1.25, .25, -.375]].entries()) {
        const id = world.addBody({ position, mass: [2, 1, 3][i] });
        world.setInertia(id, [.5, .5, .5]);
    }
    world.addPrismatic(0, 1, mount, z);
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
        const row = rows[(tracked ? 128 : 0) + n - 1];
        assert.equal(actual.length, row.length);
        actual.forEach((x, i) => {
            const tol = i < 4 ? 0 : i >= 5 && i <= 7 ? 1e-8 : 1e-10;
            assert.ok(Math.abs(x - row[i]) <= tol, `step ${n} field ${i}: ${x} vs ${row[i]}`);
        });
        if (n === 32 || n === 65) {
            const bytes = world.checkpoint();
            world.restore(bytes);
            assert.deepEqual(world.checkpoint(), bytes);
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

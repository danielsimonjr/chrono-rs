// ChSystemNSC, signed work of two nested sliding motors and a free spindle.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("joint-power.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(row => row.split(",").map(Number));
assert.equal(rows.length, 256);
const z = [0, 0, 1], dt = 1 / 1024;

for (const tracked of [false, true]) {
    const world = await createSystem(module, [0, 0, 0]);
    world.setNsc();
    world.setJointSolver("chrono-psor");
    world.setChronoPsorSettings({ maxIterations: 12, tolerance: 0 });
    world.addBody({ fixed: true });
    for (const [mass, position] of [
        [1.5, [0, 0, .125]], [2, [0, 0, .375]], [1, [.625, -.125, .125]],
        [3, [1.25, .25, -.375]], [1, [2, 0, 0]], [1, [2, 0, 0]],
    ]) {
        const id = world.addBody({ position, mass });
        world.setInertia(id, [.5, .5, .5]);
    }
    const linear = (a, b) => {
        const mount = world.state(b).position;
        world.addPrismatic(a, b, mount, z);
        return tracked ? world.addTrackedLinearMotor(a, b, mount, z, 0)
            : world.addLinearMotor(a, b, mount, z, 0);
    };
    const support = linear(0, 1), drive = linear(1, 2);
    const pa = [0, .25, .125], pc = [1, .25, .5], length = Math.hypot(1, .375);
    const rod = world.addDistanceAt(2, 4, pa, pc, length);
    world.addUniversal(2, 3, [.25, .125, 0], [1, 0, 0], [0, 1, 0]);
    world.addUniversal(3, 4, [1, .125, 0], [1, 0, 0], [0, 1, 0]);
    const reversed = world.addDistanceAt(4, 2, pc, pa, length);
    for (const id of [5, 6]) world.setAngularVelocity(id, [0, 0, .25]);
    const spindle = world.addRotationMotor(5, 6, z, 0);
    const ids = [support, drive, spindle];
    const original = world.checkpoint();
    for (const bad of [rod, -1, 1.5, 99]) {
        assert.throws(() => world.setMotorWorkEnabled(bad), RangeError);
        assert.throws(() => world.motorWork(bad), RangeError);
    }
    assert.throws(() => world.setMotorWorkEnabled(drive, 1), RangeError);
    assert.throws(() => world.motorWork(drive), RangeError);
    world.setMotorWorkEnabled(drive);
    world.setMotorWorkEnabled(drive, false);
    assert.deepEqual(world.checkpoint(), original);
    for (const id of ids) {
        world.setMotorWorkEnabled(id);
        assert.deepEqual(world.motorWork(id), {
            effort: 0, speed: 0, power: 0, work: 0, powerA: 0, powerB: 0, workA: 0, workB: 0,
        });
    }
    for (let n = 1; n <= 128; ++n) {
        const u = n <= 16 ? .125 : n <= 48 ? -.25 : n <= 80 ? 0 : .125;
        const v = n <= 32 ? .25 : n <= 64 ? -.375 : n <= 96 ? .125 : 0;
        world.setMotorSpeed(support, u);
        world.setMotorSpeed(drive, v);
        world.setMotorSpeed(spindle, 4 * v);
        world.step(dt);
        const base = world.state(1), slider = world.state(2);
        const actual = [Number(tracked), n, u, v, base.position[2], slider.position[2],
            base.velocity[2], slider.velocity[2], world.state(5).angularVelocity[2],
            world.state(6).angularVelocity[2], world.distanceReaction(rod), world.distanceReaction(reversed)];
        for (const id of ids) {
            const { effort, speed, power, work, powerA, powerB, workA, workB } = world.motorWork(id);
            assert.equal(effort, world.driveReaction(id));
            assert.equal(power, effort * speed);
            assert.ok(Math.abs(powerA + powerB - power) < 1e-10);
            assert.ok(Math.abs(workA + workB - work) < 1e-12);
            actual.push(effort, speed, power, work, powerA, powerB, workA, workB);
        }
        const row = rows[(tracked ? 128 : 0) + n - 1];
        assert.equal(actual.length, row.length);
        actual.forEach((x, i) => {
            const tol = i < 4 ? 0 : i < 10 || [1, 3, 6, 7].includes((i - 12) % 8) ? 1e-10 : 1e-8;
            assert.ok(Math.abs(x - row[i]) <= tol, `step ${n} field ${i}: ${x} vs ${row[i]}`);
        });
        if (n === 32 || n === 97) {
            const prior = world.motorWork(drive);
            const saved = world.checkpoint();
            world.setMotorWorkEnabled(drive);
            assert.throws(() => world.step(-dt), RangeError);
            assert.deepEqual(world.checkpoint(), saved);
            world.setMotorWorkEnabled(drive, false);
            assert.throws(() => world.motorWork(drive), RangeError);
            world.restore(saved);
            assert.deepEqual(world.motorWork(drive), prior);
            assert.deepEqual(world.checkpoint(), saved);
        }
    }
}

// A force cap and offset marker let the actual rate oppose the command.
const capped = await createSystem(module, [0, 0, 0]);
for (const spin of [.75, -.5]) {
    const body = capped.addBody();
    capped.setAngularVelocity(body, [spin, 0, 0]);
}
const marker = [0, 1, 0];
const actuator = capped.addLinearMotor(0, 1, marker, z, 10, .5);
capped.setMotorWorkEnabled(actuator);
for (let n = 0; n < 8; ++n) {
    capped.step(1 / 32);
    const { effort, speed, power } = capped.motorWork(actuator);
    const relative = capped.velocityToLocal(0, capped.pointToWorld(1, marker), capped.pointVelocity(1, marker));
    assert.equal(effort, .5);
    assert.ok(Math.abs(speed - relative[2]) < 1e-14);
    assert.ok(power < 0);
}

// A finite solve with an unrepresentable power at the second motor must
// leave both meters untouched. Disabling that meter makes the retry legal.
const huge = await createSystem(module, [0, 0, 0]);
huge.setJointSolver("chrono-psor");
huge.setNsc();
huge.addBody({ fixed: true });
for (const command of [1, 1e153]) {
    const id = huge.addBody();
    huge.setMotorWorkEnabled(huge.addLinearMotor(0, id, [0, 0, 0], z, command));
}
const before = huge.checkpoint();
assert.throws(() => huge.step(dt), RangeError);
assert.deepEqual(huge.checkpoint(), before);
huge.setMotorWorkEnabled(1, false);
huge.step(dt);
assert.equal(huge.motorWork(0).work, 1);
assert.equal(huge.state(2).velocity[2], 1e153);

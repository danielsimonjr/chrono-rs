// ChShaftsMotorSpeed auxiliary state on an angled gearbox, see shaft-speed-reference.sh.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShaftCoupledSystem, createShaftSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(process.argv[2] ??
    "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("shaft-speed-reference.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(row => row.split(",").map(Number));
assert.equal(rows.length, 48);
const system = await createShaftCoupledSystem(module);
const { train, world } = system;
world.setJointSolver("chrono-psor");
world.setChronoPsorSettings({ maxIterations: 6, omega: 0.75 });
const body = world.addBody({ mass: 3, inertia: [2, 3, 4] });
world.setOrientation(body, [0.8, 0, 0.6, 0]);
const a = train.addShaft({ inertia: 2, angle: 0.25 });
const b = train.addShaft({ inertia: 0.5, angle: -0.125 });
const drive = train.addDrivenMotor(a, b, "speed", { kind: "ramp", intercept: 2, slope: -16 });
const gear = system.addGearbox(a, b, body, -0.75, [0, 0, 1], [1, 0, 0]);
let maxError = 0;
for (let n = 1; n <= rows.length; ++n) {
    const row = rows[n - 1];
    assert.equal(row.length, 37);
    assert.equal(row[0], n);
    const dt = row[1];
    train.setTorque(a, row[4]);
    train.setTorque(b, row[5]);
    train.setMotorAvoidDrift(drive, !!row[2]);
    train.setMotorOffset(drive, row[3]);
    if (n === 33) train.setMotorFunction(drive, 1.25);
    if (n === 9) train.setMotorReference(drive, 0.0625, -3);
    if (n === 36) train.setMotorReference(drive, -0.125, 1.5);
    const bytes = system.checkpoint();
    const r = train.motorReference(drive, dt);
    assert.deepEqual(system.checkpoint(), bytes);
    system.restore(bytes);
    assert.deepEqual(train.motorReference(drive, dt), r);
    const old = [train.state(a), train.state(b)];
    system.step(dt, { warmStart: true });
    const next = train.motorReference(drive, dt);
    const m = train.drivenMotorState(drive);
    const truss = world.state(body);
    const torque = system.gearboxReactions(gear);
    const sa = train.state(a), sb = train.state(b);
    const got = [r.phase, r.rate, r.command, r.mass, r.increment, r.nextPhase, r.correction, -r.command,
        m.time, next.phase, next.rate, m.integrated, m.angle, m.speed, m.load, sa.angle, sa.speed, sb.angle, sb.speed,
        ...truss.orientation, ...truss.angularVelocity, torque.input, torque.output, ...torque.housing];
    assert.equal(got.length, 31);
    got.forEach((value, i) => {
        const error = Math.abs(value - row[i + 6]);
        maxError = Math.max(maxError, error);
        assert.ok(error < 1e-10, `step ${n}, col ${i + 6}: ${value} vs ${row[i + 6]}`);
    });
    assert.equal(next.phase, r.nextPhase);
    assert.equal(next.rate, r.nextRate);
    assert.ok(Math.abs(r.target + row[12] + row[13]) < 1e-10);
    assert.ok(Math.abs(2 * (sa.speed - old[0].speed) - dt * (row[4] + torque.input + m.load)) < 1e-10);
    assert.ok(Math.abs(0.5 * (sb.speed - old[1].speed) - dt * (row[5] + torque.output - m.load)) < 1e-10);
}
const free = await createShaftSystem(module);
free.addShaft();
free.addShaft();
const speed = free.addDrivenMotor(0, 1, "speed");
const position = free.addDrivenMotor(0, 1, "position");
const previous = free.checkpoint();
free.setMotorReference(speed, 0, -1);
assert.equal(free.checkpoint().length, previous.length + 8);
free.restore(previous);
assert.equal(free.motorReference(speed, 0.125).rate, 0);
assert.throws(() => free.motorReference(position, 0.125));
assert.throws(() => free.motorReference(speed, 0));
assert.throws(() => free.motorReference(speed, NaN));
assert.throws(() => free.setMotorReference(position, 1, 2));
assert.throws(() => free.setMotorReference(speed, NaN, 0));
assert.throws(() => free.setMotorReference(speed, 0, Infinity));
assert.deepEqual(free.checkpoint(), previous);
free.setMotorFunction(speed, 2);
free.setMotorReference(speed, 2 ** 54, 7);
const rounded = free.motorReference(speed, 1 / 128);
assert.equal(rounded.nextPhase, 2 ** 54);
assert.equal(rounded.nextRate, 0);
assert.equal(rounded.correction, -0.6);
console.log({ steps: rows.length, maxError });

// Two ChBrakeSimple lock cycles on a free TMeasy carrier crossing friction boundaries.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const read = file => readFile(new URL("../../data/vehicle/hmmwv/" + file, import.meta.url), "utf8");
const rim = await read("wheel/HMMWV_Wheel.json");
const tire = await read("tire/HMMWV_TMeasyTire.json");
const front = await read("brake/HMMWV_BrakeSimple_Front.json");
const rows = (await readFile(new URL("tire-locking.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 89);
const world = await createSystem(module, [0, 0, -9.81]);
world.setJointSolver("bb");
world.resetWheelTerrain(0, .375);
world.addWheelPatch([.75, 0, 0], 1, 3, .875);
world.addWheelPatch([-.0625, 0, 0], .625, 3, .25);
world.addWheelPatch([-1.375, 0, 0], 2, 3, .75);
const position = [-.82, 0, .455];
const carrier = world.addBody({ mass: 325, position, inertia: [200, 200, 200] });
const spindle = world.addBody({ mass: 10, position, inertia: [1.5, 1.5, 1.5] });
for (const id of [carrier, spindle]) world.setVelocity(id, [4.75, .2, 0]);
world.setAngularVelocity(spindle, [0, 14, 0]);
const wheel = world.addWheel(spindle, rim, tire);
const hub = world.addLockRevolute(spindle, carrier, position, [Math.SQRT1_2, Math.SQRT1_2, 0, 0]);
const brake = world.addSimpleBrake(hub, front, true);
assert.throws(() => world.brakeSpeed(hub), RangeError);
assert.equal(world.brakeSpeed(brake), 14);
const peaks = [0, 0, 0];
const switches = [];
const dt = .001;
let row = 0, mu = .75;
for (let step = 1; step <= 800; step++) {
    const snapshot = [51, 221, 331, 431].includes(step) && world.checkpoint();
    const pedal = step <= 30 ? 0 : step < 50 ? .12 : step === 50 ? .99 : step <= 220 ? 1 :
        step <= 330 ? 0 : step <= 430 ? .995 : step <= 500 ? 0 : .05;
    world.setBraking(brake, pedal);
    const state = world.wheelState(wheel);
    const k = world.tmeasyKinematics(wheel);
    const b = world.brakeState(brake);
    assert.equal(b.locked, pedal > .99);
    const incoming = world.wheelTerrain(...state.position).friction;
    const crossed = incoming !== mu;
    if (crossed) {
        switches.push(step);
        mu = incoming;
    }
    const moment = world.directionToLocal(spindle, state.moment)[1];
    world.step(dt);
    if (snapshot) {
        const saved = world.checkpoint();
        world.restore(snapshot);
        world.setBraking(brake, pedal);
        world.step(dt);
        assert.deepEqual(world.checkpoint(), saved);
    }
    const speed = world.brakeSpeed(brake);
    if (b.locked) assert.ok(speed < 1e-9, `step ${step} slip ${speed}`);
    if (!crossed && step % 10 && ![1, 31, 51, 221, 331, 431, 501].includes(step)) continue;
    const body = world.state(spindle);
    // Spindle, HMMWV wheel, and TMeasy tire axial inertias in kg·m².
    const net = (1.5 + .6243 + 6.69) * (world.wheelState(wheel).omega - state.omega) / dt - moment;
    if (step === 51 || step === 331) {
        assert.ok(Math.abs(net) > 10 * b.capacity);
        assert.ok(Math.abs(net - world.driveReaction(brake)) < 1e-5);
    }
    const values = [0, step, b.capacity, +k.inContact, k.depth, k.effectiveRadius, k.omega,
        k.internalSlip, k.internalAngle, k.slipAngle, k.camber, ...state.force, ...state.moment,
        ...world.tmeasyBristles(wheel), ...body.position, ...body.velocity, ...body.angularVelocity,
        ...world.state(carrier).angularVelocity, b.modulation, +b.locked, mu, speed, net];
    const expected = rows[row++];
    assert.equal(expected.length, 36);
    assert.equal(values.length, expected.length);
    values.forEach((v, i) => {
        const error = Math.abs(v - expected[i]);
        const group = i >= 11 && i <= 16 ? 1 : i === 35 ? 2 : 0;
        peaks[group] = Math.max(peaks[group], error);
        assert.ok(error < [1e-9, 1e-6, 1e-6][group], `step ${step} column ${i}: ${v} vs ${expected[i]}`);
    });
}
assert.equal(row, rows.length);
assert.deepEqual(switches, [94, 230, 486]);
console.log("TMeasy locking peak errors (state, wrench, hub torque)", peaks);

// Coupled carrier, TMeasy wheel and hub brake over a ramp and step down.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const read = file => readFile(new URL("../../data/vehicle/hmmwv/" + file, import.meta.url), "utf8");
const rim = await read("wheel/HMMWV_Wheel.json");
const tire = await read("tire/HMMWV_TMeasyTire.json");
const front = await read("brake/HMMWV_BrakeSimple_Front.json");
const rows = (await readFile(new URL("tire-braking.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 258);
const peaks = [0, 0, 0];
const transitions = [[187, 588, 738], [189, 601, 753], [182, 614, 763]];
let row = 0;
for (const [kind, method] of ["single", "four-points", "envelope"].entries()) {
    const world = await createSystem(module, [0, 0, -9.81]);
    world.setJointSolver("bb");
    world.resetWheelTerrain(0, .75);
    world.addWheelHeightfield([0, 0, 0], 1, 2, .375, 3, [0, .125, .125, 0, .125, .125]);
    const position = [-.82, 0, .455];
    const carrier = world.addBody({ mass: 325, position, inertia: [200, 200, 200] });
    const spindle = world.addBody({ mass: 10, position, inertia: [1.5, 1.5, 1.5] });
    for (const id of [carrier, spindle]) world.setVelocity(id, [4.75, .2, 0]);
    world.setAngularVelocity(spindle, [0, 14, 0]);
    const wheel = world.addWheel(spindle, rim, tire);
    world.setWheelDiscMethod(wheel, method);
    // The solver builds the transverse rows from the first body's free axis.
    const hub = world.addRevolute(carrier, spindle, position, [0, -1, 0]);
    const brake = world.addSimpleBrake(hub, front);
    const changes = [];
    let touching = true, unloaded = 0;
    for (let step = 1; step <= 800; step++) {
        world.setBraking(brake, step > 50 && step <= 220 ? .1 : 0);
        const before = world.tmeasyBristles(wheel);
        const state = world.wheelState(wheel);
        const k = world.tmeasyKinematics(wheel);
        assert.deepEqual(world.tmeasyBristles(wheel), before);
        if (k.inContact !== touching) {
            changes.push(step);
            touching = k.inContact;
        }
        const restart = [100, 250, 610].includes(step) && world.checkpoint();
        world.step(.001);
        if (restart) {
            const after = world.checkpoint();
            world.restore(restart);
            assert.deepEqual(world.tmeasyKinematics(wheel), k);
            world.step(.001);
            assert.deepEqual(world.checkpoint(), after);
        }
        const bristles = world.tmeasyBristles(wheel);
        if (!touching) {
            assert.deepEqual(bristles, [0, 0]);
            assert.equal(k.effectiveRadius, .4699);
            assert.equal(k.omega, 0);
        } else if (state.depth === 0) {
            assert.ok(k.depth > 0);
            assert.deepEqual(state.force, [0, 0, 0]);
            assert.deepEqual(bristles, before);
            unloaded++;
        }
        if (step % 10 && ![1, 51, 221].includes(step) && !transitions[kind].includes(step)) continue;
        const body = world.state(spindle);
        const values = [kind, step, Math.abs(world.driveReaction(brake)), +touching, k.depth,
            k.effectiveRadius, k.omega, k.internalSlip, k.internalAngle, k.slipAngle, k.camber,
            ...state.force, ...state.moment, ...bristles, ...body.position, ...body.velocity,
            ...body.angularVelocity, ...world.state(carrier).angularVelocity];
        const expected = rows[row++];
        assert.equal(expected.length, 31);
        assert.equal(values.length, expected.length);
        values.forEach((v, i) => {
            const group = i < 11 ? 0 : i < 17 ? 1 : 2;
            const error = Math.abs(v - expected[i]);
            peaks[group] = Math.max(peaks[group], error);
            assert.ok(error < [1e-9, 2e-6, 1e-9][group],
                `${method} step ${step} column ${i}: ${v} vs ${expected[i]}`);
        });
    }
    assert.deepEqual(changes, transitions[kind]);
    assert.ok(unloaded > 0);
    const bare = world.addWheel(spindle, rim);
    for (const id of [bare, bare + 1]) assert.throws(() => world.tmeasyKinematics(id), RangeError);
}
assert.equal(row, rows.length);
console.log("TMeasy peak errors for kinematics, wrench and dynamics", peaks);

// ArchiveOut and ArchiveIn of the shaft items through WebAssembly: the train of shaft_archive.rs is saved with
// train.checkpoint() and read back with train.restore(bytes) in a second instance, which must then step bit for bit
// with the original. A truncated record is rejected and leaves the instance unchanged.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShaftSystem, createShaftCoupledSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const DT = 1e-3;

async function train() {
    const t = await createShaftSystem(module);
    for (let i = 0; i < 12; i++) {
        t.addShaft({ inertia: 0.5 + 0.1 * i, speed: 0.3 * i - 1, angle: 0.05 * i, fixed: i === 11 });
    }
    t.addGear(0, 1, -2);
    t.addPhasedGear(1, 2, 0.5);
    t.addPhasedPlanetary(2, 3, 4, [1, -0.4, -0.6]);
    t.setClutchTorqueLimit(t.addControlledClutch(4, 5), 3);
    t.addFreewheel(5, 6, { phase: 0.01 });
    const law = { kind: "ramp", intercept: 0.2, slope: 1.5 };
    for (const [a, mode] of [[6, "position"], [7, "speed"], [8, "torque"]]) t.addDrivenMotor(a, 11, mode, law);
    t.addMotor(9, 11, "torque", 0.7);
    t.addTorsionLoad(8, 9, 40, 0.3);
    t.addTorsion(2, 7, 25, 0.2, 0.1);
    t.addElasticGear(3, 7, 2e4, 5, 0.05, -1.5, 0.02);
    // The compiled variants have records of their own.
    t.addElasticGear(4, 8, 2e4, 5, 0.05, -1.5, 0.02, { compiledQuirks: true });
    t.addFreewheel(6, 5, { forward: false, pitch: 0.3, phase: 0.02, compiledQuirks: true });
    t.setThrottle(t.addEngine(10, 11, [[-10, 2], [0, 6], [10, 4]]), 0.6);
    t.addTorqueConverter(9, 10, 11, [[0, 4], [1, 8]]);
    return t;
}
const states = t => Array.from({ length: 12 }, (_, i) => t.state(i));

const t = await train();
for (let i = 0; i < 40; i++) t.step(DT);
const bytes = t.checkpoint();
const copy = await createShaftSystem(module);
copy.restore(bytes);
assert.deepEqual(states(copy), states(t));
for (let i = 0; i < 60; i++) {
    t.step(DT);
    copy.step(DT);
}
assert.deepEqual(states(copy), states(t));
assert.deepEqual(copy.checkpoint(), t.checkpoint());
assert.notDeepEqual(t.checkpoint(), bytes);
const before = copy.checkpoint();
assert.throws(() => copy.restore(bytes.slice(0, bytes.length - 1)));
assert.deepEqual(copy.checkpoint(), before);

// #922. Save after retreating from an established record, including a real zero.
// Check the same tooth, violation and 1 ms recovery as the C++ Setup control.
for (const forward of [true, false]) {
    const sign = forward ? 1 : -1;
    for (const compiledQuirks of [false, true]) {
        for (const [record, angle, tooth, gap] of [
            [2.375, 2.375, 2, 0], [2.375, 2.125, 2, 0],
            [2.375, 1.875, 2, -0.125], [0, -0.125, 0, -0.125]
        ]) {
            const live = await createShaftSystem(module);
            const a = live.addShaft({ inertia: 1, angle: sign * record });
            const b = live.addShaft({ inertia: 1 });
            const id = live.addFreewheel(a, b, { forward, pitch: 1, compiledQuirks });
            live.setShaftMotion(a, { angle: sign * angle });
            const restored = await createShaftSystem(module);
            restored.restore(live.checkpoint());
            for (const wheel of [live, restored]) {
                const q = wheel.freewheelQuery(id);
                assert.equal(q.maxReached + 0, sign * record + 0);
                assert.equal(q.teethVane, sign * tooth + 0);
                assert.equal(q.violation, sign * gap + 0);
                wheel.step(DT);
                const speed = gap < 0 ? sign * 0.6 : 0;
                const sa = wheel.state(a), sb = wheel.state(b);
                assert.ok(Math.abs(sa.speed - sb.speed - speed) < 1e-10);
                assert.ok(Math.abs(sa.angle - sb.angle - (sign * angle + DT * speed)) < 1e-10);
            }
            assert.deepEqual(restored.checkpoint(), live.checkpoint());
        }
    }
}

// Shaft-body rotation and translation and both gearboxes, through system.checkpoint() and system.restore(bytes).
async function coupled() {
    const s = await createShaftCoupledSystem(module, [0, 0, -9.81]), { world, train: tr } = s;
    const housing = world.addBody({ mass: 3, position: [0, 0, 1] });
    world.setAngularVelocity(housing, [0.2, -0.1, 0.4]);
    const slider = world.addBody({ mass: 1, position: [1, 0, 1] });
    world.setVelocity(slider, [0.3, 0, 0]);
    for (const [inertia, speed] of [[0.4, 1], [0.6, -2], [0.5, 0.5], [0.2, 0]]) tr.addShaft({ inertia, speed });
    s.coupleRotation(0, housing, [0, 0, 1]);
    s.coupleTranslation(3, slider, [1, 0, 0], [0, 0, 0]);
    s.addGearbox(0, 1, housing, -3, [1, 0, 0]);
    s.addGearbox(1, 2, housing, 2, [1, 0, 0], [0, 1, 0]);
    return s;
}
const a = await coupled();
for (let i = 0; i < 30; i++) a.step(DT);
const saved = a.checkpoint();
const b = await createShaftCoupledSystem(module);
b.restore(saved);
for (let i = 0; i < 30; i++) {
    a.step(DT);
    b.step(DT);
}
assert.deepEqual(b.checkpoint(), a.checkpoint());
console.log(`shaft archive: ${bytes.length} and ${saved.length} bytes, restarts bit for bit`);

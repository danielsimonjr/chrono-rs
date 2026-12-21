// Original ChShaftsGear and ChShaftsPlanetary, see src/tests/rust/shaft-phase.sh.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShaftSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(process.argv[2] ??
    "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("shaft-phase.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(row => row.split(",").map(Number));
const dt = 1 / 128;
const inertia = [2, 0.5, 1.25];
async function scene() {
    const t = await createShaftSystem(module);
    t.addShaft({ inertia: inertia[0], angle: 0.375, speed: 0.25 });
    t.addShaft({ inertia: inertia[1], angle: -0.125, speed: -0.125 });
    t.addShaft({ inertia: inertia[2], angle: 0.5, speed: -0.5 });
    return t;
}

function edit(t, kind, n) {
    if (kind === 2) {
        if (n === 5) t.setPlanetaryRatios(0, -0.5);
        if (n === 9 || n === 29) t.setPhaseCorrection(0, n === 29);
        if (n === 12) t.setPlanetaryRatios(0, [-2, 1, 1]);
        if (n === 17 || n === 25) t.setPlanetaryDisabled(0, n === 17);
        if (n === 37) t.setPlanetaryRatios(0, [3, -2, 0.5]);
        if (n === 49) t.setPlanetaryRatios(0, 0.75);
        return;
    }
    if (n === 5) t.setGearRatio(0, -0.5);
    if (n === 9 || n === 20) t.setPhaseCorrection(0, n === 20);
    if (n === 12) t.setGearRatio(0, 1.5);
    if (n === 33) t.setGearRatio(0, -0.75);
    if (n === 53) t.setGearRatio(0, 0.25);
    if (kind === 3 && n === 1) t.setGearCompliant(0, true, 64, 1);
    if (kind === 1) {
        if (n === 25) t.setGearCompliant(0, true, 128, 2);
        if (n === 29) t.setGearStiffness(0, 256);
        if (n === 37) t.setGearTeethStiffness(0, 1024, 0.25);
        if (n === 41) t.setGearDamping(0, 1);
        if (n === 49) t.setGearRigid(0);
        if (n === 57) t.setGearCompliant(0, false, 512, 0.5);
    }
}

let index = 0, maxError = 0;
for (let kind = 0; kind < 4; ++kind) {
    const t = await scene();
    const id = kind === 2 ? t.addPhasedPlanetary(0, 1, 2) : t.addPhasedGear(0, 1);
    assert.equal(id, 0);
    for (let n = 1; n <= 64; ++n) {
        const row = rows[index++];
        assert.equal(row.length, 25);
        assert.deepEqual(row.slice(0, 3), [kind, n, n * dt]);
        edit(t, kind, n);
        const old = inertia.map((_, i) => t.state(i).speed);
        inertia.forEach((_, i) => t.setTorque(i, row[3 + i]));
        t.step(dt);
        const values = inertia.flatMap((_, i) => {
            const { angle, speed } = t.state(i);
            return [angle, speed];
        });
        let transmitted;
        if (kind === 2) {
            const s = t.phasedPlanetaryState(id);
            assert.deepEqual(s.shafts, [0, 1, 2]);
            assert.deepEqual(s.speeds, s.shafts.map(i => t.state(i).speed));
            assert.equal(s.disabled, n >= 17 && n < 25);
            assert.equal(s.avoidPhaseDrift, n < 9 || n >= 29);
            values.push(...s.ratios, s.ordinary, ...s.reactions, s.violation, s.rate, 0, 0, 0, 0);
            transmitted = t.planetaryTorques(id);
            if (s.disabled) {
                assert.ok(s.reactions.some(x => x !== 0));
                assert.ok(transmitted.every(x => x === 0));
            }
        } else {
            const s = t.phasedGearState(id);
            assert.deepEqual(s.shafts, [0, 1]);
            assert.equal(s.bilateralConstraints, 1);
            assert.equal(s.avoidPhaseDrift, n < 9 || n >= 20);
            values.push(s.ratio, -1, 0, s.ratio, ...s.reactions, 0, s.violation, s.rate,
                t.gearTangentialForce(id, 0.25), s.stiffness, s.damping, +s.compliant);
            transmitted = [...s.reactions.map((x, i) => x + s.loads[i]), 0];
        }
        values.forEach((x, i) => {
            const error = Math.abs(x - row[i + 6]);
            assert.ok(error < 1e-9, `row ${index} field ${i + 6}: ${x} vs ${row[i + 6]}`);
            maxError = Math.max(maxError, error);
        });
        inertia.forEach((moment, i) => {
            const change = moment * (t.state(i).speed - old[i]);
            assert.ok(Math.abs(change - (row[i + 3] + transmitted[i]) * dt) < 1e-10);
        });
        const bytes = t.checkpoint();
        t.restore(bytes);
        assert.deepEqual(t.checkpoint(), bytes);
    }
}
assert.equal(index, rows.length);
const t = await scene();
const g = t.addPhasedGear(0, 1), p = t.addPhasedPlanetary(2, 1, 0, [1, 2, 0]);
assert.equal(t.phasedPlanetaryState(p).ordinary, null);
const before = t.checkpoint();
assert.throws(() => t.setGearRatio(g, 0), RangeError);
assert.throws(() => t.setGearRatio(p, 2), RangeError);
assert.throws(() => t.setPlanetaryRatios(p, [1, 0, 0]), RangeError);
assert.throws(() => t.setPlanetaryRatios(p, NaN), RangeError);
assert.throws(() => t.setGearTeethStiffness(g, 1, 0), RangeError);
assert.throws(() => t.setGearDamping(g, -1), RangeError);
assert.throws(() => t.setPlanetaryDisabled(g, true), RangeError);
assert.throws(() => t.setGearCompliant(g, 1), RangeError);
assert.throws(() => t.gearTangentialForce(g, 0), RangeError);
assert.deepEqual(t.checkpoint(), before);
console.log(`Phase-aware gears: ${index} Chrono steps, max absolute error ${maxError}`);

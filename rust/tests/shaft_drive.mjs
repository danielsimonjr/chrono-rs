// Original ChShaftsMotorSpeed, Position and Load, see src/tests/rust/shaft-drive.sh.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShaftSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(process.argv[2] ??
    "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("shaft-drive.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(row => row.split(",").map(Number));
const dt = 1 / 128;
async function scene() {
    const t = await createShaftSystem(module);
    t.addShaft({ inertia: 2, angle: -7, speed: 0.25 });
    t.addShaft({ inertia: 0.5, angle: 0.125, speed: -0.125 });
    return t;
}

let row = 0;
for (const [kind, mode] of ["speed", "position", "torque"].entries()) {
    const t = await scene();
    t.setShaftMotion(0);
    t.setShaftMotion(1);
    const speed = mode === "speed", position = mode === "position";
    let law = { kind: "sine", amplitude: position ? 0.5 : 4, frequency: 1, phase: 0.25, shift: speed ? 11 : 0 };
    const id = t.addDrivenMotor(0, 1, mode, law);
    let phase = 0;
    for (let n = 1; n <= 96; ++n) {
        if (n === 41 || n === 65) {
            law = n === 65 ? (position ? 0.75 : -8) :
                { kind: "ramp", intercept: position ? -1 : 4, slope: position ? 4 : -12 };
            t.setMotorFunction(id, law);
        }
        if (speed && (n === 9 || n === 25)) t.setMotorAvoidDrift(id, n === 25);
        if (kind < 2 && (n === 1 || n === 17)) t.setMotorOffset(id, n === 1 ? -7.125 : -7.0625);
        t.setTorque(0, n <= 48 ? 1.25 : -2);
        t.setTorque(1, n <= 48 ? -2 : 3);
        const input = t.drivenMotorState(id).command[0];
        phase += dt * input;
        const prior = [t.shaftMotion(0).speed, t.shaftMotion(1).speed];
        t.step(dt);
        const m = t.drivenMotorState(id);
        assert.deepEqual(m.shafts, [0, 1]);
        assert.equal(m.mode, mode);
        assert.deepEqual(m.law, law);
        assert.equal(m.avoidDrift, position || (speed && (n < 9 || n >= 25)));
        assert.equal(m.integrated, speed ? phase : null);
        // The documented range by default, the compiled fmod of column 15 with compiledQuirks.
        const compiled = t.drivenMotorState(id, { compiledQuirks: true }).wrapped;
        const turns = (m.angle - m.wrapped) / (2 * Math.PI);
        assert.ok(Math.abs(m.wrapped) <= Math.PI && Math.abs(turns - Math.round(turns)) < 1e-12);
        const applied = mode === "torque" ? input : m.load;
        assert.equal(t.reaction(id), applied);
        const a = t.shaftMotion(0), b = t.shaftMotion(1);
        for (const [i, shaft] of [a, b].entries()) {
            const expected = dt * (shaft.torque + (i === 0 ? applied : -applied));
            assert.ok(Math.abs(shaft.inertia * (shaft.speed - prior[i]) - expected) < 1e-10);
        }
        const values = [kind, n, m.time, a.torque, b.torque, a.angle, a.speed, a.acceleration, b.angle, b.speed,
            b.acceleration, m.angle, m.speed, m.acceleration, m.turns, compiled, m.load, ...m.reactions, m.offset,
            ...m.command, m.violation ?? 0];
        const reference = rows[row++];
        assert.equal(values.length, reference.length);
        values.forEach((x, i) => assert.ok(Math.abs(x - reference[i]) < 1e-9, [mode, n, i, x, reference[i]].join(" ")));
        t.restore(t.checkpoint());
        assert.deepEqual(t.drivenMotorState(id), m);
    }
}
assert.equal(row, rows.length);

const t = await scene();
for (const bad of [NaN, null, { kind: "sine", amplitude: 1 }, { kind: "other" }])
    assert.throws(() => t.addDrivenMotor(0, 1, "position", bad));
const id = t.addDrivenMotor(0, 1, "torque", { kind: "ramp", intercept: 0, slope: Number.MAX_VALUE });
assert.equal(t.drivenMotorState(id).acceleration, null);
const bytes = t.checkpoint();
assert.throws(() => t.setMotorFunction(id, Infinity));
assert.throws(() => t.setMotorAvoidDrift(id, false));
assert.throws(() => t.setMotorOffset(id, 1));
assert.throws(() => t.step(2));
assert.deepEqual(t.checkpoint(), bytes);
console.log("Shaft motor laws matched 288 C++ steps with restarts.");

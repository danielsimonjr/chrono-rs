// ChLinkForce and the ChLinkLimit force terms, replayed from the same CSV as link_force.rs.
// Tolerance: 1e-11 absolute.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createLinkForce, createLinkLimit } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("link-force.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const TOL = 1e-11;
let worst = 0;
function close(label, actual, expected) {
    worst = Math.max(worst, Math.abs(actual - expected));
    assert.ok(Math.abs(actual - expected) <= TOL, `${label}: ${actual} vs ${expected}`);
}

const ramp = (intercept, slope) => ({ kind: "ramp", intercept, slope });
const sine = (amplitude, frequencyHz, phase, shift) => ({ kind: "sine", amplitude, frequencyHz, phase, shift });
const step = (start, from, end, to) => ({ kind: "sineStep", start, end, from, to });

async function force(config) {
    const f = await createLinkForce(module, { active: config !== 3, actuator: 3, stiffness: 10, damping: 2 });
    if (config === 1) {
        f.setActuatorModulation(ramp(0.25, 0.5));
        f.setSpringModulation(ramp(1, 2));
        f.setDamperModulation(sine(0.5, 0.75, 0.1, 1.5));
    }
    if (config === 2) {
        f.setActuatorModulation(step(0.5, -1, 2, 2));
        f.setSpringModulation(step(-1, 0.5, 1, 3));
        f.setDamperModulation({ kind: "constant", value: 0.25 });
    }
    return f;
}

async function limit(setup) {
    const l = await createLinkLimit(module);
    const sequences = {
        0: () => l.setFlag("active", true),
        1: () => {
            l.set("maxCushion", 0.5); l.set("minCushion", 0.25);
            l.set("springMax", 800); l.set("dampingMax", 40); l.set("springMin", 1200); l.set("dampingMin", 60);
            l.setFlag("active", true);
        },
        2: () => {
            l.setFlag("penalty", true);
            l.set("max", 2); l.set("min", -2); l.set("maxCushion", 5); l.set("minCushion", 1.5);
            l.setModulation("springMax", ramp(1, 0.5));
            l.setModulation("damperMin", sine(0.5, 1, 0, 1));
            l.setModulation("springMin", step(0, 0.5, 1, 2));
            l.setFlag("active", true);
        },
        3: () => {
            l.set("maxCushion", 0.3); l.set("minCushion", 0.2);
            l.set("max", -3); l.set("min", 4);
            l.set("maxCushion", 0.3); l.set("minCushion", 0.2);
            l.setFlag("active", true);
        },
        4: () => { l.set("maxCushion", 0.5); l.set("minCushion", 0.5); l.setFlag("upperRow", false); },
        5: () => {
            l.set("maxCushion", 5e-8); l.set("minCushion", 5e-8); l.set("max", 1); l.set("min", -1);
            l.setFlag("active", true); l.setFlag("lowerRow", false);
        },
        6: () => {
            l.set("max", 1.2); l.set("maxCushion", 0.3);
            l.setModulation("polarMax", sine(0.2, 0.5, 0.1, 1));
            l.setModulation("springMax", ramp(1, 0.5));
            l.setFlag("active", true);
        },
        7: () => {
            l.set("max", 1.5); l.set("maxCushion", 1.4);
            l.setModulation("polarMax", sine(0.2, 0.5, 0.1, 0.5));
            l.set("dampingMax", 10);
            l.setFlag("active", true);
        },
    };
    sequences[setup]();
    return l;
}

const forces = await Promise.all([0, 1, 2, 3].map(force));
const limits = await Promise.all([0, 1, 2, 3, 4, 5, 6, 7].map(limit));
let forceRows = 0, limitRows = 0;
rows.forEach((row, n) => {
    if (row[0] === 0) {
        assert.equal(row.length, 9);
        const out = forces[row[1]].evaluate(row[2], row[3], row[4]);
        close(`row ${n} actuator`, out.actuator, row[5]);
        close(`row ${n} spring`, out.spring, row[6]);
        close(`row ${n} damper`, out.damper, row[7]);
        close(`row ${n} total`, out.total, row[8]);
        forceRows++;
    } else {
        assert.equal(row.length, 18);
        const l = limits[row[1]];
        const s = l.state();
        [s.min, s.max, s.minCushion, s.maxCushion].forEach((v, i) => close(`row ${n} state ${i}`, v, row[4 + i]));
        assert.deepEqual([s.active, s.penalty, s.lowerRow, s.upperRow].map(Number), row.slice(8, 12));
        const a = l.evaluate(row[2], row[3], 0), b = l.evaluate(row[2], row[3], 0.7);
        close(`row ${n} violation`, a.violation, row[12]);
        close(`row ${n} force`, a.force, row[13]);
        close(`row ${n} polar max 0`, a.polarMax, row[14]);
        close(`row ${n} polar max 0.7`, b.polarMax, row[15]);
        close(`row ${n} polar force 0`, a.polarForce, row[16]);
        close(`row ${n} polar force 0.7`, b.polarForce, row[17]);
        limitRows++;
    }
});
assert.equal(forceRows, 4 * 5 * 3 * 3);
assert.equal(limitRows, 8 * 3 * (65 + 4));

// Analytic cushion: depth 0.25 into the upper cushion with K = 1000 and R = 100.
{
    const l = await createLinkLimit(module);
    l.setFlag("active", true);
    l.set("maxCushion", 0.5);
    assert.equal(l.evaluate(0.75, 0).force, -250);
    assert.equal(l.evaluate(0.75, 1).force, -350);
    assert.equal(l.evaluate(0.75, -10).force, 0);
    assert.equal(l.evaluate(1.2, 0).force, 0);
}

// Rejected input leaves the object unchanged.
{
    const f = await createLinkForce(module, { active: true, stiffness: 10 });
    const before = f.evaluate(1, 0, 0);
    assert.throws(() => f.setSpringCoefficient(NaN), RangeError);
    assert.throws(() => f.setDamperModulation({ kind: "constant", value: Infinity }), RangeError);
    assert.throws(() => f.setActuatorModulation({ kind: "sineStep", start: 1, end: 1, from: 0, to: 1 }), RangeError);
    assert.throws(() => f.setActuatorModulation({ kind: "noise", value: 1 }), RangeError);
    assert.throws(() => f.setActuatorModulation({ kind: "ramp", intercept: 1 }), RangeError);
    assert.throws(() => f.evaluate(NaN, 0, 0), RangeError);
    assert.deepEqual(f.evaluate(1, 0, 0), before);
    await assert.rejects(createLinkForce(module, { active: 1 }), RangeError);
    const l = await createLinkLimit(module);
    const state = l.state();
    assert.throws(() => l.set("max", NaN), RangeError);
    assert.throws(() => l.set("elevation", 1), RangeError);
    assert.throws(() => l.setFlag("active", 1), RangeError);
    assert.throws(() => l.setModulation("polarMax", { kind: "sine", amplitude: 1 }), RangeError);
    assert.throws(() => l.evaluate(0, Infinity), RangeError);
    assert.deepEqual(l.state(), state);
}

// Getters read back the settings (ChLinkForce and ChLinkLimit Get* members).
{
    const f = await force(1);
    assert.equal(f.isActive(), true);
    assert.equal((await force(3)).isActive(), false);
    assert.equal(f.getActuatorForceTorque(), 3);
    assert.equal(f.getSpringCoefficient(), 10);
    assert.equal(f.getDampingCoefficient(), 2);
    assert.deepEqual(f.getActuatorModulation(), ramp(0.25, 0.5));
    assert.deepEqual(f.getSpringModulation(), ramp(1, 2));
    assert.deepEqual(f.getDamperModulation(), sine(0.5, 0.75, 0.1, 1.5));
    assert.deepEqual((await force(0)).getSpringModulation(), { kind: "constant", value: 1 });
    const l1 = await limit(1);
    assert.deepEqual([l1.getSpringCoefficientMax(), l1.getSpringCoefficientMin(), l1.getDampingCoefficientMax(),
        l1.getDampingCoefficientMin()], [800, 1200, 40, 60]);
    const l2 = await limit(2);
    assert.deepEqual(l2.getSpringModulationMax(), ramp(1, 0.5));
    assert.deepEqual(l2.getSpringModulationMin(), step(0, 0.5, 1, 2));
    assert.deepEqual(l2.getDamperModulationMax(), { kind: "constant", value: 1 });
    assert.deepEqual(l2.getDamperModulationMin(), sine(0.5, 1, 0, 1));
    assert.deepEqual((await limit(6)).getPolarAngleModulationMax(), sine(0.2, 0.5, 0.1, 1));
}

if (process.env.REPORT_ERRORS) console.log("link-force wasm worst error", worst);

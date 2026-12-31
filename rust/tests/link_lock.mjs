// ChLinkLock, ChLinkMarkers and ChLinkLockLock replayed through Wasm from the same CSV as link_lock.rs
// (src/tests/rust/link-lock.sh). Tolerance: 1e-11 absolute, as in the native replay.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createLinkLock } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const table = (await readFile(new URL("link-lock.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const TOL = 1e-11;
let worst = 0;

const norm = v => { const n = Math.sqrt(v[0] ** 2 + v[1] ** 2 + v[2] ** 2); return v.map(x => x / n); };
const quat = (angle, axis) => { const a = norm(axis), s = Math.sin(angle / 2); return [Math.cos(angle / 2), ...a.map(x => x * s)]; };
const mul = (p, q) => [
    p[0] * q[0] - p[1] * q[1] - p[2] * q[2] - p[3] * q[3],
    p[0] * q[1] + p[1] * q[0] + p[2] * q[3] - p[3] * q[2],
    p[0] * q[2] - p[1] * q[3] + p[2] * q[0] + p[3] * q[1],
    p[0] * q[3] + p[1] * q[2] - p[2] * q[1] + p[3] * q[0]];

function bodies(rest) {
    if (rest) {
        const b = { position: [0.5, 0, 0], rotation: [1, 0, 0, 0] };
        return [b, { ...b }];
    }
    return [
        { position: [0.3, -0.2, 0.5], rotation: quat(0.7, [1, 2, 3]), velocity: [0.4, -0.1, 0.25],
            angularVelocity: [0.3, -0.5, 0.8], acceleration: [0.2, 0.1, -0.3], angularAcceleration: [-0.4, 0.6, 0.2] },
        { position: [1.1, 0.4, -0.3], rotation: quat(1.1, [-2, 1, 0.5]), velocity: [-0.2, 0.3, 0.1],
            angularVelocity: [-0.6, 0.2, 0.4], acceleration: [0.05, -0.2, 0.15], angularAcceleration: [0.3, -0.1, 0.5] },
    ];
}

const TYPES = ["lock", "spherical", "pointPlane", "pointLine", "cylindrical", "prismatic", "planePlane", "oldham",
    "revolute", "free", "align", "parallel", "perpend", "revolutePrismatic"];
const sine = (amplitude, frequencyHz, phase) => ({ kind: "sine", amplitude, frequencyHz, phase, shift: 0 });

// place_limits of the generator: the eight limits around the present relative coordinates.
function placeLimits(link, side) {
    const s = link.state(), low = [0.05, -0.04, -0.3, -0.35][side], high = [0.35, 0.3, 0.04, -0.05][side];
    const at = [...s.relM.pos, ...s.relAngleAxis, s.distance];
    ["x", "y", "z", "rx", "ry", "rz", "d"].forEach((dof, i) => {
        const set = Object.entries({ active: true, penalty: [0, 4, 6].includes(i), max: at[i] + high, min: at[i] + low,
            maxCushion: 0.1, minCushion: 0.1, springMax: 1000 + 100 * i, springMin: 900 + 100 * i,
            dampingMax: i === 5 ? 500 : 5 + i, dampingMin: i === 5 ? 500 : 4 + i });
        for (const [name, value] of set) link.setLimit(dof, name, value);
    });
    const ramp = (intercept, slope) => ({ kind: "ramp", intercept, slope });
    link.setLimitModulation("x", "springMax", ramp(0.5, 1));
    link.setLimitModulation("x", "springMin", ramp(0.4, 1));
    link.setLimitModulation("y", "damperMax", ramp(0.3, 1));
    link.setLimitModulation("y", "damperMin", ramp(0.2, 1));
    const [w, x, y, z] = s.relM.rot;
    const arm = [2 * (w * w + x * x) - 1, 2 * (x * y + w * z), 2 * (x * z - w * y)];
    const polar = Math.acos(arm[1] / Math.hypot(arm[1], arm[2]));
    for (const [name, value] of [["active", true], ["max", 3], ["maxCushion", 0.1], ["dampingMax", 7]]) {
        link.setLimit("rp", name, value);
    }
    link.setLimitModulation("rp", "polarMax", ramp(Math.acos(arm[0]) + [0.5, 0.05, 0.04, -0.05][side] - 0.1 * polar, 0.1));
}

const ANGLE_SETS = ["eulerAnglesZxz", "cardanAnglesZxy", "cardanAnglesZyx", "cardanAnglesXyz"];
function imposeAngleSet(link, name) {
    link.setRotationRepresentation(name);
    link.setMotion("ang1", sine(0.6, 0.8, 0.2));
    link.setMotion("ang2", { kind: "ramp", intercept: 0.1, slope: 0.5 });
    link.setMotion("ang3", { kind: "sineStep", start: 0.1, end: 0.6, from: -0.05, to: 0.15 });
}

async function makeCase(c) {
    const rest = c === 21 || c === 35;
    let [b1, b2] = bodies(rest);
    if (c === 34) [b1, b2] = [b1, b2].map(b => ({ ...b, position: [0.5, 0, 0], rotation: [1, 0, 0, 0] }));
    const code = c <= 13 ? c : [16, 18, 19, 20].includes(c) ? 8 : [22, 34, 35].includes(c) ? 1
        : c >= 23 && c <= 26 ? 2 : c === 29 ? 9 : 0;
    const link = await createLinkLock(module, code === 0 ? { motion: true } : { type: TYPES[code] });
    link.setBodies(b1, b2);
    let f1 = { position: [0.7, 0.1, 0.2], rotation: quat(0.4, [0, 0.6, 0.8]) };
    let f2 = { position: [0.75, 0.05, 0.1], rotation: quat(-0.3, [0.8, 0, 0.6]) };
    if (rest || c === 34) f1 = f2 = { position: [0.5, 0, 0], rotation: [1, 0, 0, 0] };
    link.initialize(f1, f2);
    if (c === 14 || c === 17) {
        link.setMotion("x", { kind: "ramp", intercept: 0.1, slope: 0.5 });
        link.setMotion("y", sine(0.2, 1.5, 0.3));
        link.setMotion("z", { kind: "sineStep", start: 0.1, end: 0.6, from: -0.05, to: 0.15 });
        link.setMotion("ang1", sine(0.6, 0.8, 0.2));
        link.setMotionAxis([0.48, 0.6, 0.64]);
    }
    if (c === 15) {
        const set = (dof, stiffness, damping, actuator) => link.setForce(dof, { active: true, stiffness, damping, actuator });
        set("x", 100, 3, 0.5); set("y", 200, 4, -0.25); set("z", 300, 5, 0.75);
        set("rx", 10, 0.3, 0.05); set("ry", 20, 0.4, -0.02); set("rz", 30, 0.5, 0.01);
        set("d", 50, 2, 0.1); set("rp", 15, 0.6, 0.03);
        link.setRestLength(0.2);
    }
    if (c === 16 || c === 17) {
        const L = (dof, pairs) => pairs.forEach(([n, v]) => link.setLimit(dof, n, v));
        L("z", [["active", true], ["min", -0.4], ["max", -0.05], ["maxCushion", 0.1]]);
        L("x", [["active", true], ["min", -0.3], ["max", 0.6], ["minCushion", 0.2], ["maxCushion", 0.5]]);
        L("rz", [["active", true], ["min", -0.2], ["max", 0.3], ["upperRow", false]]);
        L("ry", [["active", true], ["min", -1.5], ["max", 1.0], ["minCushion", 0.4]]);
        L("d", [["active", true], ["penalty", true], ["min", 0.1], ["max", 0.12], ["maxCushion", 0.05]]);
        L("rp", [["active", true], ["maxCushion", 0.3]]);
        link.setLimitModulation("rp", "polarMax", { kind: "constant", value: 0.4 });
    }
    if (c === 17) {
        for (const dof of ["z", "x", "rz", "ry"]) link.setLimit(dof, "active", false);
        link.update(0.1);
        link.setLimit("z", "active", true);
    }
    if (c === 18 || c === 22) {
        link.lock(true);
        b2 = { ...b2, position: b2.position.map((x, i) => x + [0.05, -0.02, 0.03][i]),
            rotation: mul(quat(0.1, [0, 0, 1]), b2.rotation) };
        link.setBodies(b1, b2);
    }
    if (c === 19) link.setDisabled(true);
    if (c === 20) { link.setLimit("x", "active", true); link.changeType("prismatic"); }
    if (c >= 27 && c <= 33) link.setCompiledQuirks(true);
    if (c >= 30 && c <= 33) imposeAngleSet(link, ANGLE_SETS[c - 30]);
    if (c === 27 || c === 28) link.buildLinkMask(new Array(7).fill(true));
    if (c >= 23 && c <= 29 && c !== 27) {
        link.update(0.37);
        placeLimits(link, c <= 26 ? c - 23 : 1);
    }
    if (c === 34 || c === 35) {
        for (const dof of ["d", "rp"]) {
            link.setForce(dof, { active: true, stiffness: 50, damping: 2, actuator: 0.1 });
            for (const [name, value] of [["active", true], ["max", 0.05], ["min", -0.1], ["maxCushion", 0.08]]) {
                link.setLimit(dof, name, value);
            }
        }
        link.setLimitModulation("rp", "polarMax", { kind: "constant", value: 0.05 });
    }
    link.update(0.37);
    return link;
}

const multipliers = m => Array.from({ length: m }, (_, j) => 0.3 + 0.7 * j - 0.15 * j * j);
const flat = c => [...c.pos, ...c.rot];

let at = 0;
for (let c = 0; c <= 35; c++) {
    const link = await makeCase(c);
    // Only the four angle-set cases still use the historical finite differences.
    link.setCompiledQuirks(c >= 30 && c <= 33);
    const s = link.state();
    const rows = [[0, [s.constraints, s.bilateral, s.unilateral, ...flat(s.relM), ...flat(s.relMDt), ...flat(s.relMDt2),
        s.relAngle, ...s.relAxis, ...s.relAngleAxis, ...s.relativeAngVel, ...s.relativeAngAcc, s.distance,
        s.distanceDt, ...s.accumulatedForce, ...s.accumulatedTorque, ...flat(s.marker2)]]];
    link.rows().forEach((r, k) => rows.push([1, [k, r.c, r.cDt, r.cDt2, r.ct, r.qc, ...r.cq1, ...r.cq2, ...r.cqw1,
        ...r.cqw2]]));
    const l = multipliers(s.constraints);
    const loads = link.loads(l, { c: 2, cClamp: 30, recoveryClamp: 0.1, cCt: 3, cCqL: 0.5, cF: 1.5 });
    assert.deepEqual(loads.multipliers, s.compiledQuirks ? l.slice(0, s.bilateral) : l);
    l.forEach((v, j) => rows.push([2, [j, v, loads.constraintC[j], loads.constraintCClamped[j], loads.constraintCt[j]]]));
    rows.push([3, [...loads.reactionForce, ...loads.reactionTorque, ...loads.residualCqL, ...loads.residualF]]);
    if (s.rotationRepresentation !== null) {
        rows.push([4, [...flat(s.relCoordsysViolation), ...flat(s.relCoordsysViolationDt),
            ...flat(s.relCoordsysViolationDt2)]]);
    }
    for (const [kind, values] of rows) {
        const row = table[at];
        assert.deepEqual([row[0], row[1]], [kind, c], `row ${at}`);
        assert.equal(row.length - 2, values.length, `row ${at}`);
        values.forEach((v, i) => {
            worst = Math.max(worst, Math.abs(v - row[2 + i]));
            assert.ok(Math.abs(v - row[2 + i]) <= TOL, `case ${c} kind ${kind} column ${i}: ${v} vs ${row[2 + i]}`);
        });
        at++;
    }
}
// Lock(false) and Lock(true) of the 13 subclasses: the active rows, and marker 2 at the pose of marker 1.
assert.equal(table.length - at, 26);
for (; at < table.length; at++) {
    const [kind, type, flag, ...values] = table[at];
    assert.equal(kind, 5);
    const link = await createLinkLock(module, { type: TYPES[type] });
    link.setBodies(...bodies(false));
    link.initialize({ position: [0.7, 0.1, 0.2], rotation: quat(0.4, [0, 0.6, 0.8]) },
        { position: [0.75, 0.05, 0.1], rotation: quat(-0.3, [0.8, 0, 0.6]) });
    link.lock(flag === 1);
    const s = link.state();
    [...s.mask.map(Number), ...flat(s.marker2)].forEach((v, i) =>
        assert.ok(Math.abs(v - values[i]) <= TOL, `type ${type} column ${i}: ${v} vs ${values[i]}`));
}

// Rejected input leaves the joint unchanged; every compiled SetRotationRepresentation throws.
{
    const link = await createLinkLock(module, { motion: true });
    const [b1, b2] = bodies(false);
    link.setBodies(b1, b2);
    link.initialize({ position: [0.7, 0.1, 0.2], rotation: [1, 0, 0, 0] });
    link.update(0.2);
    const before = link.state();
    assert.throws(() => link.setBodies({ ...b1, rotation: [2, 0, 0, 0] }, b2), RangeError);
    assert.throws(() => link.update(NaN), RangeError);
    assert.throws(() => link.setMotionAxis([1, 1, 0]), RangeError);
    assert.throws(() => link.setMotion("x", { kind: "constant", value: Infinity }), RangeError);
    assert.throws(() => link.setRotationRepresentation("cardanAnglesXyz", { compiledQuirks: true }), RangeError);
    assert.throws(() => link.setRotationRepresentation("rodrigues"), RangeError);
    assert.throws(() => link.loads([1, 2, 3]), RangeError);
    assert.throws(() => link.loads(new Array(14).fill(0)), RangeError);
    assert.throws(() => link.changeType("hinge"), RangeError);
    assert.throws(() => link.lock(true), RangeError);
    assert.deepEqual(link.state(), before);
    link.setRotationRepresentation("cardanAnglesXyz");
    assert.equal(link.state().rotationRepresentation, "cardanAnglesXyz");
    await assert.rejects(createLinkLock(module, { type: "revolute", motion: true }), RangeError);
    const revolute = await createLinkLock(module, { type: "revolute" });
    assert.throws(() => revolute.setMotion("x", { kind: "constant", value: 1 }), RangeError);
    assert.deepEqual(revolute.state().mask, [true, true, true, false, true, true, false]);
    revolute.buildLinkMask([false, true, false, false, false, false, true]);
    assert.deepEqual(revolute.state().mask, [false, true, false, false, false, false, true]);
}

// The getters of the motion functions, and the visual frame (marker 2 in world axes).
{
    const link = await makeCase(14);
    assert.deepEqual(link.motion(), {
        x: { kind: "ramp", intercept: 0.1, slope: 0.5 }, y: sine(0.2, 1.5, 0.3),
        z: { kind: "sineStep", start: 0.1, end: 0.6, from: -0.05, to: 0.15 }, ang1: sine(0.6, 0.8, 0.2),
        ang2: { kind: "constant", value: 0 }, ang3: { kind: "constant", value: 0 }, axis: [0.48, 0.6, 0.64],
    });
    const revolute = await makeCase(8);
    assert.equal(revolute.motion(), null);
    const frame = revolute.state().visualModelFrame, q = quat(-0.3, [0.8, 0, 0.6]);
    [0.75, 0.05, 0.1].forEach((x, i) => assert.ok(Math.abs(frame.pos[i] - x) < 1e-14));
    const sign = Math.sign(frame.rot[0] * q[0]);
    q.forEach((x, i) => assert.ok(Math.abs(sign * frame.rot[i] - x) < 1e-14));
    // A refused field leaves the whole force term as it was.
    const term = { active: true, stiffness: 5, springModulation: { kind: "sineStep", start: 1, end: 1, from: 0, to: 1 } };
    const saved = revolute.checkpoint();
    assert.throws(() => revolute.setForce("x", term), RangeError);
    assert.throws(() => revolute.setForce("x", { active: true, damping: NaN }), RangeError);
    assert.throws(() => revolute.setForce("x", { active: true, damperModulation: null }), RangeError);
    assert.throws(() => revolute.setBodies({ position: [0, 0, 0] }, { position: [0, 0, 0] }), RangeError);
    assert.deepEqual(revolute.checkpoint(), saved);
}

// Angle sets: the imposed rates are the time derivatives of the imposed rotation, by central differences.
for (const name of ANGLE_SETS) {
    const link = await createLinkLock(module, { motion: true });
    const rest = { position: [0, 0, 0], rotation: [1, 0, 0, 0] };
    link.setBodies(rest, rest);
    link.initialize(rest);
    imposeAngleSet(link, name);
    // With both bodies at rest the violation is the conjugate of the imposed rotation, so its rates are too.
    const at = t => { link.update(t); return link.state(); };
    const h = 1e-4, [a, b, c] = [at(0.37 - h), at(0.37), at(0.37 + h)];
    b.relCoordsysViolationDt2.rot.forEach((v, i) => {
        const second = (c.relCoordsysViolationDt.rot[i] - a.relCoordsysViolationDt.rot[i]) / (2 * h);
        assert.ok(Math.abs(v - second) < 1e-4, `${name} ${i}: ${v} vs ${second}`);
    });
    assert.ok(Math.hypot(...b.relCoordsysViolationDt2.rot) > 0.5);
    link.setCompiledQuirks(true);
    assert.ok(Math.hypot(...at(0.37).relCoordsysViolationDt2.rot) < 0.05);
}

// The compiled quirks: the limits of a FREE joint have no effect, and the limits after a locked E0 row read the
// multiplier before their own. The documented joint, the default, applies each row.
{
    const free = await makeCase(29);
    const l = multipliers(12);
    assert.deepEqual(free.loads(l).residualCqL, new Array(12).fill(0));
    free.setCompiledQuirks(false);
    assert.ok(free.loads(l).residualCqL.some(v => Math.abs(v) > 0.1));
    const full = await makeCase(28);
    const one = Array.from({ length: 19 }, (_, k) => Number(k === 7));
    assert.deepEqual(full.loads(one).reactionForce, [1, 0, 0]);
    full.setCompiledQuirks(false);
    assert.deepEqual(full.loads(one).reactionForce, [-1, 0, 0]);
    assert.throws(() => full.setCompiledQuirks(1), RangeError);
}

// The previous C++ output for the nine reactions changed by #792, #793 and #794.
{
    const old = (await readFile(new URL("link-lock-archive.csv", import.meta.url), "utf8"))
        .trim().split("\n").map(line => line.split(",").map(Number));
    assert.deepEqual(old.map(row => row[1]), [16, 17, 23, 24, 25, 26, 27, 28, 29]);
    for (const [kind, c, ...reference] of old) {
        assert.equal(kind, 3);
        const link = await makeCase(c);
        link.setCompiledQuirks(true);
        const loads = link.loads(multipliers(link.state().constraints), { cCqL: 0.5, cF: 1.5 });
        const actual = [...loads.reactionForce, ...loads.reactionTorque, ...loads.residualCqL, ...loads.residualF];
        assert.equal(actual.length, reference.length);
        actual.forEach((v, i) => assert.ok(Math.abs(v - reference[i]) <= TOL, `historical case ${c} column ${i}`));
    }
}

// Free-joint stop rows act through marker 1, even when no mask row is active.
for (const [axis, name] of ["x", "y", "z"].entries()) {
    for (const sign of [-1, 1]) {
        const link = await createLinkLock(module, { type: "free" });
        const rest = { position: [0, 0, 0], rotation: [1, 0, 0, 0] };
        link.setBodies(rest, rest);
        link.initialize(rest);
        link.setLimit(name, "active", true);
        link.setLimit(name, "min", -0.125);
        link.setLimit(name, "max", 0.125);
        const p = [0.25, 0.375, 0.5];
        p[axis] = sign * 0.125;
        link.setBodies({ ...rest, position: p }, rest);
        link.update(0);
        const l = sign > 0 ? [0, 8] : [8, 0];
        const loads = link.loads(l, { cCqL: 1 });
        assert.deepEqual(loads.multipliers, l);
        const f = [0, 0, 0];
        f[axis] = sign * 8;
        const t = [p[1]*f[2] - p[2]*f[1], p[2]*f[0] - p[0]*f[2], p[0]*f[1] - p[1]*f[0]];
        const expected = [...f, ...t];
        const actual = [...loads.reactionForce, ...loads.reactionTorque];
        for (let i = 0; i < 6; ++i) {
            assert.ok(Math.abs(actual[i] - expected[i]) <= 1e-12);
            assert.ok(Math.abs(loads.residualCqL[6 + i] - expected[i]) <= 1e-12);
        }
    }
}

// The most rows of one joint: seven lock rows and a lower and an upper row for each of six limits.
{
    const link = await createLinkLock(module, { motion: true });
    const [b1, b2] = bodies(false);
    link.setBodies(b1, b2);
    link.initialize({ position: [0.7, 0.1, 0.2], rotation: [1, 0, 0, 0] });
    link.buildLinkMask([true, true, true, true, true, true, true]);
    for (const dof of ["x", "y", "z", "rx", "ry", "rz"]) {
        for (const name of ["active", "lowerRow", "upperRow"]) link.setLimit(dof, name, true);
    }
    link.update(0.2);
    assert.equal(link.state().constraints, 19);
    const before = link.loads(multipliers(19));
    assert.equal(before.constraintC.length, 19);
    assert.deepEqual(before.multipliers, multipliers(19));
    for (const n of [0, 13, 14, 18, 20, 1000]) assert.throws(() => link.loads(multipliers(n)), RangeError);
    // A factor that overflows the generalized forces is refused before the multipliers are taken.
    const saved = link.checkpoint();
    assert.throws(() => link.loads(new Array(19).fill(10), { cCqL: 1.7e308 }), RangeError);
    assert.throws(() => link.loads(new Array(19).fill(1.7e308)), RangeError);
    assert.deepEqual(link.checkpoint(), saved);
    assert.deepEqual(link.loads(multipliers(19)), before);
}

// ArchiveOut and ArchiveIn round trip; SupportsCheckpoint is false while a limit is active.
{
    const limited = await makeCase(17);
    assert.equal(limited.supportsCheckpoint(), false);
    const forced = await makeCase(15);
    assert.equal(forced.supportsCheckpoint(), true);
    const bytes = forced.checkpoint();
    const copy = await createLinkLock(module, { type: "free" });
    const [b1, b2] = bodies(false);
    copy.setBodies(b1, b2);
    copy.restore(bytes);
    copy.update(0.37);
    forced.update(0.37);
    assert.deepEqual(copy.state(), forced.state());
    // A joint with motion functions, limits and multipliers restarts bit for bit: the active limit holds the imposed
    // coordinates of the update before it.
    const l = multipliers(limited.state().constraints);
    limited.loads(l);
    const saved = limited.checkpoint();
    copy.restore(saved);
    assert.deepEqual(copy.checkpoint(), saved);
    for (const time of [0.37, 0.9]) {
        limited.update(time);
        copy.update(time);
        assert.deepEqual(copy.state(), limited.state());
        assert.deepEqual(copy.rows(), limited.rows());
        assert.deepEqual(copy.loads(l), limited.loads(l));
    }
    copy.restore(bytes);
    copy.update(0.37);
    const bad = Uint8Array.from(bytes);
    bad[20] ^= 1;
    assert.throws(() => copy.restore(bad), RangeError);
    assert.throws(() => copy.restore(new Uint8Array(4097)), RangeError);
    assert.deepEqual(copy.state(), forced.state());
}

// The largest archive: every force and limit term with every modulation, motion functions and all 19 multipliers. It
// stays below the limit of restore and comes back.
{
    const step = { kind: "sineStep", start: 0.1, end: 0.9, from: 0.2, to: 1.3 };
    const full = await createLinkLock(module, { type: "lock", motion: true });
    for (const dof of ["x", "y", "z", "rx", "ry", "rz", "d", "rp"]) {
        full.setForce(dof, { active: true, actuator: 0.1, stiffness: 2, damping: 0.3, actuatorModulation: step,
            springModulation: step, damperModulation: step });
        full.setLimit(dof, "active", true);
        for (const name of ["springMax", "springMin", "damperMax", "damperMin", "polarMax"])
            full.setLimitModulation(dof, name, step);
    }
    for (const which of ["x", "y", "z", "ang1", "ang2", "ang3"]) full.setMotion(which, step);
    const [b1, b2] = bodies(false);
    full.setBodies(b1, b2);
    full.initialize({ position: [0, 0, 0], rotation: [1, 0, 0, 0] });
    full.update(0.37);
    full.loads(multipliers(full.state().constraints));
    const bytes = full.checkpoint();
    if (process.env.REPORT_ERRORS) console.log('largest archive', bytes.length);
    assert.ok(bytes.length > 2000 && bytes.length <= 4096, `${bytes.length} bytes`);
    const copy = await createLinkLock(module);
    copy.restore(bytes);
    assert.deepEqual(copy.checkpoint(), bytes);
}

// The raw exports: restore at its limit of 4096 bytes and one above, a wrong length and values that are not bytes.
// Each is refused without a trap, the state stays and the memory does not grow with the calls.
{
    const { exports: raw } = await WebAssembly.instantiate(module, {});
    const fill = (n, value) => {
        const offset = raw.mesh_values(n) >>> 0;
        assert.notEqual(offset, 0);
        new Float64Array(raw.memory.buffer, offset, n).fill(value);
    };
    const read = n => Array.from(new Float64Array(raw.memory.buffer, raw.output_buffer() >>> 0, n));
    for (const kind of ["lock", "bushing"]) {
        const [restore, checkpoint] = [raw[`link_${kind}_restore`], raw[`link_${kind}_checkpoint`]];
        const before = read(checkpoint());
        let size = 0;
        for (let round = 0; round < 200; round++) {
            for (const n of [0, 1, 4096, 4097]) {
                for (const value of [0, 255, 256, -1, 0.5, NaN, Infinity]) {
                    fill(n, value);
                    assert.equal(restore(n), 0);
                }
            }
            fill(4096, 0);
            assert.equal(restore(4095), 0);
            assert.equal(restore(-1), 0);
            if (round === 0) size = raw.memory.buffer.byteLength;
        }
        assert.equal(raw.memory.buffer.byteLength, size);
        assert.deepEqual(read(checkpoint()), before);
    }
}

if (process.env.REPORT_ERRORS) console.log("link-lock wasm worst error", worst, "over", at, "rows");

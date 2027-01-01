// ChLinkLockPulley, ChLinkLockGear, ChLinkLockClearance and ChLinkLockBrake through Wasm: the replay of link_lock_law.rs
// on the same compiled rows (link-lock-law.csv), the documented defaults, rejection of bad input with the state
// unchanged, the archive and the memory. Tolerance as link_lock_law.rs.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createLinkLock, createLinkLockBrake, createLinkLockClearance, createLinkLockGear,
    createLinkLockPulley } from "../web/chrono.mjs";

const source = await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm");
const TOL = 9e-12, TAU = 2 * Math.PI;
const cases = [];
for (const line of (await readFile(new URL("link-lock-law.csv", import.meta.url), "utf8")).trim().split("\n")) {
    const v = line.split(",").map(Number), row = v.slice(2);
    if (v[0] === 0) cases.push({ input: row, rows: [] }); else cases.at(-1).rows.push(row);
}
assert.ok(cases.length === 13 && cases.every(c => c.rows.length === 20));
const frame = v => ({ position: v.slice(0, 3), rotation: v.slice(3, 7) });
const body = v => ({ ...frame(v), velocity: v.slice(7, 10), angularVelocity: v.slice(10, 13),
    acceleration: v.slice(13, 16), angularAcceleration: v.slice(16, 19) });
const identity = { position: [0, 0, 0], rotation: [1, 0, 0, 0] };
const at = (position, velocity = [0, 0, 0]) => ({ ...identity, position, velocity });
const spin = (angle, w) => ({ position: [0, 0, 0], rotation: [Math.cos(angle / 2), 0, 0, Math.sin(angle / 2)],
    angularVelocity: [0, 0, w] });

async function make(v, start, compiled) {
    const s = v.slice(2, 10), f1 = frame(v.slice(10, 17)), f2 = frame(v.slice(17, 24));
    let link;
    if (v[0] === 0) {
        link = await createLinkLockPulley(source, { radius1: s[0], radius2: s[1], phase: s[2], enforcePhase: s[3] === 1 });
        if (s[4] === 1) for (const [name, value] of [["active", true], ["max", 0.4], ["min", -0.3]])
            link.setLimit("y", name, value);
    } else if (v[0] === 1) {
        link = await createLinkLockGear(source, { pressureAngle: s[1], pitchAngle: s[2], epicyclic: s[3] === 1,
            enforcePhase: s[4] !== 0, phase: s[5] });
        if (s[0] === 1.5) link.setTransmissionRatio(30, 20); else link.setTransmissionRatio(s[0]);
        if (s[4] === 2) link.setPhaseAutomatically();
        if (s[6] === 1) link.setTeethCompliant(true, s[7], 30);
        if (s[6] === 2) { link.setTeethDamping(30); link.setTeethStiffnessTangential(s[7]); }
    } else if (v[0] === 2) {
        link = await createLinkLockClearance(source, { clearance: s[0], friction: s[1], restitution: s[2], diameter: s[3] });
        if (s[4] === 1) link.buildLinkMask([true, false, false, false, true, true, false]);
    } else {
        link = await createLinkLockBrake(source, { torque: s[0], stickingCoeff: s[1],
            mode: s[2] === 1 ? "translateX" : "rotation" });
        if (s[3] !== 0) link.setForce(s[2] === 1 ? "x" : "rz", { active: true, stiffness: s[3] });
    }
    link.setCompiledQuirks(compiled);
    link.setBodies(body(start.slice(4)), body(start.slice(23)));
    if (v[0] < 2) {
        link.setFrameShaft1(f1);
        link.setFrameShaft2(f2);
        link.initialize(identity);
    } else {
        link.initialize(f1, f2);
    }
    return link;
}

const read = {
    0: l => [l.getTransmissionRatio(), l.getShaftsDistance(), ...l.getBeltUpPos1(), ...l.getBeltUpPos2(),
        ...l.getBeltBottomPos1(), ...l.getBeltBottomPos2(), ...l.getDirShaft1(), ...l.getDirShaft2(),
        ...l.getPosShaft1(), ...l.getPosShaft2(), ...l.saveInternalState()],
    1: l => [l.getTransmissionRatio(), l.getContactForce(), l.loadKRM(0.7, 0.3), l.getTeethStiffness(),
        l.getTeethDamping(), ...l.getDirShaft1(), ...l.getDirShaft2(), ...l.getPosShaft1(), ...l.getPosShaft2(),
        ...l.saveInternalState()],
    2: l => [l.getEccentricity(), l.getAxisAngularLocation(), l.getRotationAngle(), ...l.getContactPosAbs(),
        ...l.getContactNormalAbs(), ...l.getContactForceAbs(), l.getContactForceNormal(), l.getContactForceTangential(),
        l.getContactSpeedTangential()],
    3: l => [l.getLastDirection(), Number(l.mustStick())],
};

// The result columns of the generator that createLinkLock and the class give (marker 1, the imposed position and its
// derivatives are read by the native replay), each with its first column.
function step(link, kind, row) {
    const [k, time, visual, off] = row;
    link.setBodies(body(row.slice(4)), body(row.slice(23)));
    if (kind === 3 && (off === 1) !== link.state().disabled) link.setDisabled(off === 1);
    link.update(time, { visualAssets: visual === 1 });
    const s = link.state(), rows = link.rows();
    const sign = k % 3 === 0 ? -1 : 1;
    const l = Array.from({ length: s.constraints }, (_, j) => 20 * (j + 0.5) * sign);
    const load = link.loads(l, { c: 2, cCqL: 0.5, cF: 1.5 });
    return [
        [0, [s.constraints, ...s.relM.pos, ...s.relMDt.pos]],
        [7, rows.length ? [rows[0].c, rows[0].cDt, ...rows[0].cqw1, ...rows[0].cqw2] : Array(14).fill(0)],
        [21, [...s.accumulatedForce, ...s.accumulatedTorque]],
        [34, [...s.marker2.pos, ...s.marker2.rot]],
        [45, [...load.residualF, ...load.residualCqL, load.constraintC[0] ?? 0, ...load.reactionForce,
            ...load.reactionTorque, ...read[kind](link)]],
    ];
}
function compare(got, row, what) {
    let worst = 0;
    const want = row.slice(42);
    const [start, last] = got.at(-1);
    assert.equal(start + last.length, want.length, what);
    for (const [first, values] of got) values.forEach((g, i) => {
        const w = want[first + i], e = Math.abs(g - w) / Math.max(1, Math.abs(w));
        assert.ok(e <= TOL, `${what} column ${first + i}: ${g} against ${w}`);
        worst = Math.max(worst, e);
    });
    return worst;
}

let worst = 0;
for (const [c, { input, rows }] of cases.entries()) {
    // The HeldPulley control refreshes the physical belt on every step.
    // The input still requests five updates without visual assets.
    if (c === 2) {
        assert.equal(rows.filter(row => row[2] === 0).length, 5);
        assert.equal(input[1], 1);
    }
    const link = await make(input, rows[0], input[1] === 0);
    for (const [k, row] of rows.entries())
        worst = Math.max(worst, compare(step(link, input[0], row), row, `case ${c} step ${k}`));
}

// By default the pulley holds the belt length: no residual without a phase, where the old compiled residual was the full length.
{
    const { input, rows } = cases[0], link = await make(input, rows[0], false);
    for (const row of rows.filter(r => r[2] === 1)) {
        step(link, 0, row);
        assert.ok(Math.abs(link.rows()[0].c) < 1e-14 && row[42 + 7] < -0.5);
    }
}

// Setters, getters and the reset of the rotations.
{
    const p = await createLinkLockPulley(source);
    assert.deepEqual([p.getRadius1(), p.getRadius2(), p.getPhase(), p.getEnforcePhase()], [1, 1, 0, false]);
    p.setRadius1(0.3); p.setRadius2(0.6); p.setPhase(-0.2); p.setEnforcePhase(true);
    assert.deepEqual([p.getRadius1(), p.getRadius2(), p.getTransmissionRatio(), p.getPhase(), p.getEnforcePhase()],
        [0.3, 0.6, 0.5, -0.2, true]);
    const shaft = { position: [1, 0, 0], rotation: [0.8, 0, 0.6, 0] };
    p.setFrameShaft2(shaft);
    assert.deepEqual([p.getFrameShaft1(), p.getFrameShaft2()], [identity, shaft]);
    const g = await createLinkLockGear(source);
    g.setTransmissionRatio(-0.25); g.setPressureAngle(0.3); g.setPitchAngle(0.1); g.setEpicyclic(true); g.setPhase(0.5);
    assert.deepEqual([g.getTransmissionRatio(), g.getPressureAngle(), g.getPitchAngle(), g.getEpicyclic(), g.getPhase(),
        g.getEnforcePhase(), g.isTeethCompliant()], [0.25, 0.3, 0.1, true, 0.5, false, false]);
    g.setTeethCompliant(false, 7, 8);
    assert.deepEqual([g.getEnforcePhase(), g.isTeethCompliant(), g.loadKRM(1, 1)], [true, false, 0]);
    g.setTeethStiffness(9);
    assert.deepEqual([g.isTeethCompliant(), g.getTeethStiffness(), g.getTeethDamping(), g.loadKRM(2, 3)], [true, 9, 8, 1 / 42]);
    assert.throws(() => g.loadKRM(0, 0));
    g.setTeethRigid();
    assert.equal(g.isTeethCompliant(), false);
    g.setFrameShaft1(shaft);
    g.setEnforcePhase(false);
    assert.deepEqual([g.getFrameShaft1(), g.getEnforcePhase()], [shaft, false]);
    const c = await createLinkLockClearance(source);
    assert.deepEqual([c.getClearance(), c.getFriction(), c.getRestitution(), c.getDiameter()], [0.1, 0, 0.9, 0.8]);
    c.setClearance(0.2); c.setFriction(0.4); c.setRestitution(0.5); c.setDiameter(0.7);
    assert.deepEqual([c.getClearance(), c.getFriction(), c.getRestitution(), c.getDiameter()], [0.2, 0.4, 0.5, 0.7]);
    assert.equal(c.supportsCheckpoint(), true);
    const b = await createLinkLockBrake(source);
    assert.deepEqual([b.getBrakeTorque(), b.getStickingCoeff(), b.getBrakeMode()], [0, 1.1, "rotation"]);
    b.setBrakeTorque(3); b.setStickingCoeff(2); b.setBrakeMode("translateX");
    assert.deepEqual([b.getBrakeTorque(), b.getStickingCoeff(), b.getBrakeMode()], [3, 2, "translateX"]);
    for (const c of [1, 4]) {
        const { input, rows } = cases[c], link = await make(input, rows[0], true);
        for (const row of rows.slice(0, 11)) step(link, input[0], row);
        const before = [link.getRotation1(), link.getRotation2()];
        link.resetRotations();
        assert.deepEqual([link.getRotation1(), link.getRotation2()], [0, 0]);
        step(link, input[0], rows[10]);
        assert.ok(Math.abs(before[0]) > Math.PI);
        [link.getRotation1(), link.getRotation2()].forEach((a, i) => {
            const turns = (before[i] - a) / TAU;
            assert.ok(Math.abs(a) <= Math.PI && Math.abs(turns - Math.round(turns)) < 1e-12);
        });
        if (c === 4) {
            const v = link.saveInternalState();
            assert.deepEqual([link.getRadius1(), link.getRadius2(), link.getContactPoint()], [v[4], v[5], v.slice(6, 9)]);
        }
    }
}

// Match the first physics update and the following solver trial in the C++ regression (#788).
{
    const gear = await createLinkLockGear(source, { phase: 0.125, enforcePhase: true });
    const b = at([0.6, 0, 0]);
    gear.setBodies(at([0, 0, 0]), b);
    gear.initialize(identity);
    gear.setPhaseAutomatically();
    gear.update(0, { visualAssets: false });
    assert.deepEqual([gear.getRadius1(), gear.getRadius2()], [0.3, 0.3]);
    assert.ok(gear.getPhase() === 0);
    gear.setBodies(spin(0.2, 0), b);
    gear.update(0.001, { visualAssets: false });
    assert.ok(gear.getRotation1() === 0);
    gear.update(0.001);
    assert.ok(Math.abs(gear.getRotation1() + 0.2) < 1e-12);
}

// Same two archived tooth laws as LinkLimits.GearArchivePreservesToothLaw (#785).
for (const [soft, stiffness, damping] of [[true, 43210, 12.5], [false, 5700, 8]]) {
    const gear = await createLinkLockGear(source, { phase: -0.3 });
    gear.setBodies(at([0, 0, 0]), at([0.6, 0, 0]));
    gear.initialize(identity);
    gear.setTeethCompliant(true, stiffness, damping);
    if (!soft) gear.setTeethRigid();
    gear.setEnforcePhase(soft);
    const saved = await createLinkLockGear(source);
    saved.setBodies(at([0, 0, 0]), at([0.6, 0, 0]));
    saved.restore(gear.checkpoint());
    assert.deepEqual([saved.isTeethCompliant(), saved.getTeethStiffness(), saved.getTeethDamping(),
        saved.getEnforcePhase()], [soft, stiffness, damping, soft]);
    saved.update(0);
    const gap = soft ? 0.3 * Math.sin(0.3) : 0;
    assert.ok(Math.abs(saved.rows()[0].c - gap) < 1e-12);
    assert.ok(Math.abs(saved.getContactForce() - stiffness * gap) < 1e-8);
}

// A phase error of either sign is corrected the short way; the compiled classes turn an error below -PI the long way.
for (const [phase, compiled, way] of [[4, false, 1], [-4, false, -1], [4 + TAU, false, 1], [4, true, -1], [-4, true, -1]]) {
    const p = await createLinkLockPulley(source, { radius1: 0.4, radius2: 0.4, phase, enforcePhase: true });
    const g = await createLinkLockGear(source, { phase, enforcePhase: true });
    for (const link of [p, g]) {
        link.setCompiledQuirks(compiled);
        link.setBodies(at([0, 0, 0]), at([2, 0, 0]));
        link.initialize(identity);
        link.update(0);
    }
    // A physics-only update recomputes the phase using the current behavior.
    if (compiled) assert.equal(p.saveInternalState()[15], 0);
    p.setCompiledQuirks(false);
    p.update(0, { visualAssets: false });
    const corrected = compiled && phase === 4 ? 1 : way;
    assert.ok(Math.abs(-2 - p.saveInternalState()[15] - corrected * 0.1 * Math.PI) < 1e-14);
    assert.ok(Math.abs(g.saveInternalState()[20] - way * Math.SQRT1_2) < 1e-14);
}

{
    const p = await createLinkLockPulley(source, { radius1: 0.25, radius2: 0.25 });
    p.setBodies(at([0, 0, 0]), at([2, 0, 0]));
    p.initialize(identity);
    for (const d of [2, 3, 1.5]) {
        p.setBodies(at([0, 0, 0]), at([d, 0, 0]));
        p.update(0, { visualAssets: false });
        assert.ok(Math.abs(p.saveInternalState()[2] - d) < 1e-12);
    }
}

// Friction against the sliding of a pin on the wall: none in the historical class, whose X row is free.
for (const compiled of [false, true]) {
    const c = await createLinkLockClearance(source, { friction: 0.3, diameter: 0.4 });
    c.setCompiledQuirks(compiled);
    c.setBodies(at([0.1, 0, 0], [0, 2, 0]), at([0, 0, 0]));
    c.initialize(identity, identity, { relative: true });
    c.update(0);
    c.loads([0, 0, 0, 50]);
    c.update(0);
    const f = c.loads([0, 0, 0, 0]).residualF;
    assert.ok(Math.abs(f[1] + (compiled ? 0 : 15)) < 1e-13 && Math.abs(f[7] - (compiled ? 0 : 15)) < 1e-13);
    assert.deepEqual([c.getContactForceNormal(), c.getContactSpeedTangential()], [50, compiled ? 0 : 2]);
    assert.ok(Math.abs(f[5] + (compiled ? 0 : 3)) < 1e-13 && Math.abs(f[11] - (compiled ? 0 : 4.5)) < 1e-13);
    if (!compiled) {
        c.setBodies(at([0.1, 0, 0.75], [0, 2, 0]), at([0, 0, 0]));
        c.loads([0, 0, 0, 50]);
        c.update(0);
        assert.ok(Math.abs(c.getContactPosAbs()[2] - 0.75) < 1e-14);
        const shifted = c.loads([0, 0, 0, 0]).residualF;
        assert.ok(Math.abs(shifted[3]) < 1e-13 && Math.abs(shifted[5] + 3) < 1e-13);
    }
    c.setBodies(at([0.05, 0, 0], [0, 2, 0]), at([0, 0, 0]));
    c.loads([0, 0, 0, 50]);
    c.update(0);
    if (!compiled) assert.deepEqual([c.getContactForceNormal(), c.getContactSpeedTangential()], [0, 0]);
}

// Keep the hole axis at zero radius, pure axial separation and both sides of the wall.
for (const angle of [0, Math.PI / 2, 0.7]) {
    const c = await createLinkLockClearance(source, { clearance: 0.05, restitution: 0 });
    const marker = { ...identity, rotation: [Math.cos(angle / 2), 0, Math.sin(angle / 2), 0] };
    const axis = [Math.sin(angle), 0, Math.cos(angle)], tangent = [Math.cos(angle), 0, -Math.sin(angle)];
    c.setBodies(at(identity.position), at(identity.position));
    c.initialize(marker, marker, { relative: true });
    for (const axial of [0, 0.25]) for (const radial of [0, 0.05, 0, -0.05, 0]) {
        c.setBodies(at(axis.map((x, i) => axial * x + radial * tangent[i])), at(identity.position));
        c.update(0);
        const [w, x, y, z] = c.state().marker2.rot;
        const actual = [2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y)];
        assert.ok(actual.every((v, i) => Math.abs(v - axis[i]) < 1e-12));
        if (radial) assert.ok(c.getContactNormalAbs().every((v, i) => Math.abs(v + Math.sign(radial) * tangent[i]) < 1e-12));
    }
}

for (const [x, speed, expected] of [[0.1, 1, -0.9], [0.0999, 1, -0.9], [0.1, -1, 0], [0.1, 0.01, 0], [0.05, 1, 50]]) {
    const c = await createLinkLockClearance(source, { restitution: 0.9 });
    c.setBodies(at([x, 0, 0], [speed, 0, 0]), at([0, 0, 0]));
    c.initialize(identity, identity, { relative: true });
    c.update(0);
    const rhs = c.loads([0, 0, 0, 0], { c: 1000 }).constraintC;
    assert.ok(Math.abs(rhs[3] - expected) < 1e-12);
}

// A brake holds at zero speed up to its sticking torque of 6 N·m; the compiled one never does.
{
    const b = await createLinkLockBrake(source, { torque: 4, stickingCoeff: 1.5 });
    b.setBodies(spin(0, 1), at([0, 0, 0]));
    b.initialize(identity);
    b.update(0);
    assert.deepEqual([b.state().accumulatedTorque[2], b.isStuck()], [-4, false]);
    b.setBodies(spin(0.3, -0.01), at([0, 0, 0]));
    b.update(0.1);
    assert.deepEqual([b.state().accumulatedTorque[2], b.isStuck(), b.mustStick()], [0, true, true]);
    assert.ok(Math.abs(b.rows()[0].c) < 1e-15);
    const jac = b.rows()[0].cqw1[5];
    b.loads([-5 / jac]);
    b.update(0.2);
    assert.equal(b.isStuck(), true);
    b.loads([-7 / jac]);
    b.update(0.3);
    assert.deepEqual([b.state().accumulatedTorque[2], b.isStuck()], [-4, false]);
    b.setCompiledQuirks(true);
    b.setBodies(spin(0.3, 1), at([0, 0, 0]));
    b.update(0.4);
    b.setBodies(spin(0.3, -1), at([0, 0, 0]));
    b.update(0.5);
    assert.deepEqual([b.state().accumulatedTorque[2], b.isStuck()], [4, false]);
}

// A brake at rest gives no torque; the compiled one pushes along its axis.
for (const [compiledQuirks, torque] of [[false, 0], [true, 4]]) {
    const b = await createLinkLockBrake(source, { torque: 4, stickingCoeff: 1 });
    b.setCompiledQuirks(compiledQuirks);
    b.setBodies(at([0, 0, 0]), at([0, 0, 0]));
    b.initialize(identity);
    b.update(0);
    assert.equal(b.state().accumulatedTorque[2], torque);
}

// Rejected input leaves each joint unchanged.
const setters = {
    1: ["setRadius1", "setRadius2", "setPhase"],
    5: ["setTransmissionRatio", "setPressureAngle", "setPitchAngle", "setPhase", "setTeethStiffness",
        "setTeethStiffnessTangential", "setTeethDamping"],
    8: ["setClearance", "setFriction", "setRestitution", "setDiameter"],
    10: ["setBrakeTorque", "setStickingCoeff", "setBrakeMode"],
};
for (const [c, names] of Object.entries(setters)) {
    const { input, rows } = cases[c], link = await make(input, rows[0], true);
    for (const row of rows.slice(0, 5)) step(link, input[0], row);
    const all = () => [link.state(), link.rows(), read[input[0]](link), link.checkpoint()], before = all();
    for (const bad of [NaN, Infinity, "1", undefined]) {
        for (const name of [...names, "update"]) assert.throws(() => link[name](bad), `${name} ${bad}`);
        assert.throws(() => link.update(0, { visualAssets: bad ?? null }));
    }
    if (c === "1") {
        for (const bad of [0, -1]) assert.throws(() => link.setRadius1(bad));
        assert.throws(() => link.setEnforcePhase(1));
    }
    if (c === "5") {
        assert.throws(() => link.setTransmissionRatio(0));
        assert.throws(() => link.setTransmissionRatio(1, 0));
        assert.throws(() => link.setTeethCompliant(1));
        assert.throws(() => link.setTeethCompliant(true, NaN));
        assert.throws(() => link.setEpicyclic(0));
        assert.throws(() => link.loadKRM(NaN, 1));
    }
    if (input[0] < 2) {
        assert.throws(() => link.setFrameShaft1({ position: [0, 0, 0], rotation: [2, 0, 0, 0] }));
        assert.throws(() => link.setFrameShaft2({ position: [NaN, 0, 0], rotation: [1, 0, 0, 0] }));
        const state = link.saveInternalState();
        for (const bad of [[], state.slice(1), [...state, 0], state.with(0, NaN), state.map(() => 0), Array(65).fill(0), 3])
            assert.throws(() => link.loadInternalState(bad));
    }
    const damaged = link.checkpoint();
    damaged[damaged.length >> 1] ^= 1;
    const plain = await createLinkLock(source, { type: "lock", motion: true });
    for (const bad of [damaged, plain.checkpoint(), new Uint8Array(4097), []]) assert.throws(() => link.restore(bad));
    assert.throws(() => plain.restore(link.checkpoint()));
    assert.deepEqual(all(), before);
}
await assert.rejects(createLinkLockPulley(source, { radius1: 0 }));
await assert.rejects(createLinkLockPulley(source, { radius: 1 }));
await assert.rejects(createLinkLockGear(source, { ratio: NaN }));
await assert.rejects(createLinkLockClearance(source, { friction: -1 }));
await assert.rejects(createLinkLockBrake(source, { mode: "x" }));

// ArchiveOut, ArchiveIn and the internal state: a restored joint goes on with the same bits.
for (const { input, rows } of cases) {
    const link = await make(input, rows[0], false), restored = await make(input, rows[0], true);
    const internal = await make(input, rows[0], false);
    for (const row of rows.slice(0, 10)) step(link, input[0], row);
    const bytes = link.checkpoint();
    restored.restore(bytes);
    assert.deepEqual(restored.checkpoint(), bytes);
    if (input[0] < 2) internal.loadInternalState(link.saveInternalState());
    for (const row of rows.slice(10)) {
        const want = step(link, input[0], row);
        assert.deepEqual(step(restored, input[0], row), want);
        if (input[0] < 2) assert.deepEqual(step(internal, input[0], row), want);
    }
}

// The memory of an instance after the largest archive that it reads, refused, and a full run.
const { instantiate } = WebAssembly;
let raw;
WebAssembly.instantiate = async (...args) => {
    const instance = await instantiate(...args);
    raw = instance.exports;
    return instance;
};
const measured = await make(cases[6].input, cases[6].rows[0], false);
WebAssembly.instantiate = instantiate;
for (const row of cases[6].rows) step(measured, 1, row);
assert.throws(() => measured.restore(new Uint8Array(4096)));
const memory = raw.memory.buffer.byteLength;
assert.ok(memory < 96 * 2 ** 20, `${memory}`);
console.log(`link lock law: ${cases.length} cases, worst ${worst.toExponential(2)}, memory ${(memory / 2 ** 20).toFixed(1)} MiB`);

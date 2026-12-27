// Replay core-marker-force.csv through Wasm: ChMarker (addMarker, setMarkerLaw, setMarkerAxis,
// imposeMarkerTransform, markerUpdatedExternalTime, marker) and ChForce (addForce, setForceLaw, setForcePoint,
// setForceDirection, setForceMagnitude, setForceOptions, force) on a free body, with removeMarker, removeForce,
// searchMarker, searchForce, markerIds and forceIds, as core_marker_force.rs does. Tolerance 1e-12 times the larger
// of 1 and the magnitude of the reference value, as there.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const TOLERANCE = 1e-12;
const DT = 1 / 128;
const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("core-marker-force.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 40);

const ramp = (intercept, slope) => ({ kind: "ramp", intercept, slope });
const sine = (amplitude, frequencyHz, phase = 0) => ({ kind: "sine", amplitude, frequencyHz, phase, shift: 0 });
const constant = value => ({ kind: "constant", value });
const axisAngle = (axis, angle) => [Math.cos(angle / 2), ...axis.map(a => a * Math.sin(angle / 2))];

async function scene() {
    const world = await createSystem(module, [0, 0, -1]);
    world.setJointSolver("chrono-psor");
    world.setCompiledQuirks({ cachedWeight: true, markerUpdates: true });
    const body = world.addBody({ mass: 3, position: [1, -0.5, 2] });
    world.setInertia(body, [2, 3, 4]);
    world.setOrientation(body, axisAngle([1, 0, 0], 0.3));
    world.setVelocity(body, [0.5, 0.25, -0.5]);
    world.setAngularVelocity(body, [0.25, -0.125, 0.5]);
    const m1 = world.addMarker(body, {
        name: "m1", axis: [0, 0.6, 0.8], laws: [ramp(0.1, 0.5), sine(0.2, 1.5, 0.3), constant(0.05), ramp(0.2, 0.75)],
    });
    world.imposeMarkerTransform(m1, { position: [0.3, -0.2, 0.1], orientation: axisAngle([0, 1, 0], 0.4) });
    const m2 = world.addMarker(body, { name: "m2" });
    world.imposeMarkerTransform(m2, { position: [1.5, -0.25, 2.5], orientation: axisAngle([0, 0, 1], 0.2) },
        { absolute: true });
    world.markerUpdatedExternalTime(m2, 0, 0);
    const f1 = world.addForce(body, { name: "f1" });
    world.setForceDirection(f1, [1, 1, 0]);
    world.setForcePoint(f1, [0.1, 0, 0.2]);
    world.setForceMagnitude(f1, 3);
    world.setForceLaw(f1, 6, ramp(1, -0.5));
    world.setForceLaw(f1, 3, constant(0.25));
    const f2 = world.addForce(body, { name: "f2", mode: "torque", alignment: "world" });
    world.setForceDirection(f2, [0, 0, 1], { world: true });
    world.setForceMagnitude(f2, 0.5);
    world.setForceLaw(f2, 6, sine(1, 2, 0.1));
    const f3 = world.addForce(body, { name: "f3", alignment: "world" });
    world.setForceOptions(f3, { frame: "world" });
    world.setForcePoint(f3, [1.2, -0.4, 2.1], { world: true });
    world.setForceDirection(f3, [0, 1, 1], { world: true });
    world.setForceMagnitude(f3, 1);
    world.setForceLaw(f3, 0, sine(0.1, 1));
    world.setForceLaw(f3, 5, constant(-0.5));
    return { world, body, markers: [m1, m2], forces: [f1, f2, f3] };
}

const markerValues = ({ motionType, local, absolute: a }) => [["functions", "keyframed", "external"].indexOf(motionType),
    ...local.position, ...local.orientation, ...a.position, ...a.orientation, ...a.velocity, ...a.angularVelocity,
    ...a.acceleration, ...a.angularAcceleration];
const forceValues = s => [...s.pointAbs, ...s.pointRel, ...s.dirAbs, ...s.dirRel, ...s.totalAbs, ...s.bodyForce, ...s.bodyTorque, ...s.qf];

// core-body-update.csv: ChBody::Update at four times without a step.
{
    const { world, body, markers, forces } = await scene();
    const calls = (await readFile(new URL("core-body-update.csv", import.meta.url), "utf8")).trim().split("\n")
        .map(line => line.split(",").map(Number));
    assert.equal(calls.length, 4);
    for (const r of calls) {
        if (r[0] === 2) {
            world.setSpeedLimits(body, { linear: 2.5, angular: 1.5 });
            world.setVelocity(body, [3, -4, 1]);
            world.setAngularVelocity(body, world.bodyFrame(body, [2, 1, -2], [0, 0, 0]).directionToParent);
        }
        world.updateBody(body, r[1]);
        const f = world.movingFrame(body);
        const actual = [2, 3, 1, 1, ...f.position, ...f.orientation, ...f.velocity, ...world.directionToLocal(body, f.angularVelocity),
            ...markers.flatMap(m => markerValues(world.marker(m))), ...forces.flatMap(id => forceValues(world.force(id)))];
        assert.equal(actual.length + 2, r.length);
        actual.forEach((a, k) => assert.ok(Math.abs(a - r[2 + k]) <= TOLERANCE * Math.max(1, Math.abs(r[2 + k])),
            `update ${r[0]} value ${k + 2}: ${a} vs ${r[2 + k]}`));
    }
    const last = JSON.stringify([markers.map(m => world.marker(m)), forces.map(f => world.force(f)), world.movingFrame(body)]);
    for (const [b, t] of [[7, 1], [body, NaN], [body, Number.MAX_VALUE]]) assert.throws(() => world.updateBody(b, t), RangeError);
    assert.equal(JSON.stringify([markers.map(m => world.marker(m)), forces.map(f => world.force(f)), world.movingFrame(body)]), last);
}

const { world, body, markers, forces } = await scene();
// The second system of the generator: marker m3 with an axis of length 1.53.
const second = await createSystem(module, [0, 0, -1]);
second.setJointSolver("chrono-psor");
second.setCompiledQuirks({ markerUpdates: true });
const body3 = second.addBody({ mass: 2, position: [0.5, 0, 1] });
second.setInertia(body3, [1, 2, 4]);
second.setOrientation(body3, axisAngle([1, 0, 0], 0.4));
second.setAngularVelocity(body3, [1, -2, 0.5]);
const m3 = second.addMarker(body3, { axis: [0.3, -1.2, 0.9], laws: [ramp(0.1, 0.2), null, null, ramp(0.4, 1.5)] });
second.imposeMarkerTransform(m3, { position: [0.2, 0.3, -0.1], orientation: axisAngle([1, 0, 0], 0.5) });
// GetMotionX, GetMotionY, GetMotionZ and GetMotionAngle, and the modulations of a force.
assert.deepEqual(world.marker(markers[0]).laws, [ramp(0.1, 0.5), sine(0.2, 1.5, 0.3), constant(0.05), ramp(0.2, 0.75)]);
assert.deepEqual(world.force(forces[0]).laws,
    [constant(0), constant(0), constant(0), constant(0.25), constant(0), constant(0), ramp(1, -0.5)]);
assert.deepEqual(world.force(forces[1]).laws[6], sine(1, 2, 0.1));
let worst = 0;
for (const r of rows) {
    const n = r[0];
    if (n === 11) {
        world.setForceMagnitude(forces[0], -2);
        world.setForceOptions(forces[0], { alignment: "world" });
    }
    if (n === 21) {
        world.setForceOptions(forces[2], { frame: "body" });
        world.imposeMarkerTransform(markers[1], { position: [0.4, 0.1, -0.3], orientation: axisAngle([1, 0, 0], 0.25) });
        const t = (n - 1) * DT;
        world.markerUpdatedExternalTime(markers[1], t - DT, t);
    }
    if (n === 31) {
        world.removeForce(forces[1]);
        world.removeMarker(markers[0]);
    }
    world.step(DT);
    const actual = [world.markerIds(body).length, world.forceIds(body).length,
        world.searchMarker("m2", body) === null ? 0 : 1, world.searchForce(body, "f3") === null ? 0 : 1];
    const f = world.movingFrame(body);
    actual.push(...f.position, ...f.orientation, ...f.velocity, ...world.directionToLocal(body, f.angularVelocity));
    markers.forEach((m, k) => {
        if (n >= 31 && k === 0) return actual.push(...new Array(27).fill(0));
        actual.push(...markerValues(world.marker(m)));
    });
    forces.forEach((id, k) => {
        if (n >= 31 && k === 1) return actual.push(...new Array(28).fill(0));
        actual.push(...forceValues(world.force(id)));
    });
    second.step(DT);
    const third = second.marker(m3);
    actual.push(...markerValues(third), ...third.rest.orientation);
    assert.equal(actual.length + 2, r.length);
    actual.forEach((a, k) => {
        const e = r[2 + k];
        const error = Math.abs(a - e) / Math.max(1, Math.abs(e));
        worst = Math.max(worst, error);
        assert.ok(error <= TOLERANCE, `step ${n} value ${k + 2}: ${a} vs ${e}`);
    });
}

// Refused calls leave the markers and forces as they were.
const s = await scene();
const w = s.world;
const snapshot = () => JSON.stringify([s.markers.map(m => w.marker(m)), s.forces.map(f => w.force(f)),
    w.markerIds(s.body), w.forceIds(s.body)]);
const before = snapshot();
assert.throws(() => w.addMarker(7), RangeError);
for (const bad of [{ name: "x".repeat(4097) }, { name: 5 }, { axis: [0, 0, 0] }, { axis: [NaN, 0, 1] }, { spin: 1 },
    { laws: [constant(1), { kind: "square", value: 1 }] }, { laws: [ramp(0, Infinity)] }, { laws: Array(5).fill(null) }]) {
    assert.throws(() => w.addMarker(s.body, { name: "new", ...bad }), RangeError);
}
assert.throws(() => w.addForce(s.body, { name: "x".repeat(4097) }), RangeError);
assert.throws(() => w.setForceOptions(s.forces[0], { mode: "torque", frame: "moon" }), RangeError);
assert.throws(() => w.setForceOptions(s.forces[0], { mode: "torque", frame: "world", alignment: 1 }), RangeError);
assert.throws(() => w.addForce(s.body, { mode: "push" }), RangeError);
assert.throws(() => w.setForceDirection(s.forces[0], [0, 0, 0]), RangeError);
assert.throws(() => w.setForcePoint(s.forces[0], [0, NaN, 0]), RangeError);
assert.throws(() => w.setForceMagnitude(s.forces[1], Infinity), RangeError);
assert.throws(() => w.setForceLaw(s.forces[0], 7, constant(1)), RangeError);
assert.throws(() => w.setForceLaw(s.forces[0], 6, { kind: "square", value: 1 }), RangeError);
assert.throws(() => w.setForceOptions(s.forces[0], { spin: 1 }), RangeError);
assert.throws(() => w.setMarkerAxis(s.markers[0], [0, 0, 0]), RangeError);
assert.throws(() => w.setMarkerMotionType(s.markers[0], "moving"), RangeError);
assert.throws(() => w.imposeMarkerTransform(99, { position: [0, 0, 0] }), RangeError);
assert.throws(() => w.marker(99), RangeError);
assert.throws(() => w.force(99), RangeError);
assert.equal(w.searchMarker("missing"), null);
assert.equal(w.searchMarkerId(w.marker(s.markers[1]).identifier), s.markers[1]);
assert.equal(w.searchMarkerId(w.marker(s.markers[1]).identifier, s.body), s.markers[1]);
assert.equal(w.searchMarkerId(2 ** 32 - 1), null);
assert.equal(w.searchForce(s.body, "missing"), null);
assert.equal(snapshot(), before);
// setMarkerAbsFrame keeps the absolute frame until the next update; setMarkerBody moves the marker to another body.
const abs = { position: [1, 2, 3], orientation: [1, 0, 0, 0], velocity: [0.5, 0, 0], angularVelocity: [0, 0, 1],
    acceleration: [0, 0, 0], angularAcceleration: [0, 0, 0] };
w.setMarkerAbsFrame(s.markers[1], abs);
assert.deepEqual(w.marker(s.markers[1]).absolute, abs);
assert.throws(() => w.setMarkerAbsFrame(s.markers[1], { ...abs, velocity: [NaN, 0, 0] }), RangeError);
const other = w.addBody({ mass: 1, position: [5, 0, 0] });
w.setMarkerBody(s.markers[1], other);
assert.equal(w.marker(s.markers[1]).body, other);
assert.deepEqual(w.markerIds(other), [s.markers[1]]);
assert.throws(() => w.setMarkerBody(s.markers[1], 9), RangeError);
w.setMarkerBody(s.markers[1], s.body);
w.setForceBody(s.forces[0], other);
assert.deepEqual(w.forceIds(other), [s.forces[0]]);
assert.equal(w.force(s.forces[0]).body, other);
w.setForceBody(s.forces[0], s.body);
// A removed force cannot be removed again; removing all markers of the body counts them.
w.removeForce(s.forces[1]);
assert.throws(() => w.removeForce(s.forces[1]), RangeError);
assert.equal(w.removeAllMarkers(s.body), 2);
assert.equal(w.removeAllForces(s.body), 2);
assert.deepEqual([w.markerIds(s.body), w.forceIds(s.body)], [[], []]);
// By default an imposed marker stays at its pose and has the acceleration of its point; markerUpdates gives the
// compiled rest frame and the body acceleration of the step before (zero before the first step).
for (const markerUpdates of [false, true]) {
    const fall = await createSystem(module, [0, 0, -1]);
    fall.setCompiledQuirks({ markerUpdates });
    const id = fall.addMarker(fall.addBody({ mass: 2 }), { laws: [constant(0), constant(0), constant(0), constant(0.5)] });
    const pose = axisAngle([1, 0, 0], Math.PI / 2);
    fall.imposeMarkerTransform(id, { position: [0, 0, 0], orientation: pose });
    fall.step(DT);
    const { local, absolute } = fall.marker(id);
    const gap = Math.hypot(...local.orientation.map((q, k) => q - pose[k]));
    assert.ok(markerUpdates ? gap > 0.3 : gap < 1e-15, `rest frame: ${gap}`);
    assert.ok(Math.abs(absolute.acceleration[2] + (markerUpdates ? 0 : 1)) < 1e-14);
}
assert.throws(() => w.setCompiledQuirks({ markerUpdates: 1 }), RangeError);
console.log(`core-marker-force: ${rows.length} steps, largest scaled error ${worst.toExponential(2)}`);

// A system holds at most 16,384 markers and 16,384 forces; one more is refused, and steps with all of them stay within
// the Wasm memory bound.
{
    const instantiate = WebAssembly.instantiate;
    let raw;
    WebAssembly.instantiate = async (...source) => (raw = await instantiate(...source));
    const full = await createSystem(module);
    WebAssembly.instantiate = instantiate;
    const b = full.addBody({ mass: 1 });
    // Names of 128 bytes are always accepted; the longer ones take at most 4 MiB together.
    const name = "x".repeat(128), long = "x".repeat(4096);
    for (const add of [n => full.addMarker(b, { name: n }), n => full.addForce(b, { name: n })]) {
        for (let i = 0; i < 16384; i++) add(i < 512 ? long : name);
        assert.throws(() => add(name), RangeError);
    }
    assert.throws(() => full.setMarkerName(1000, long), RangeError);
    assert.deepEqual([full.markerIds(b).length, full.forceIds(b).length], [16384, 16384]);
    // The allocator settles within the first 50 steps.
    for (let i = 0; i < 60; i++) full.step(DT);
    const bytes = raw.exports.memory.buffer.byteLength;
    assert.ok(bytes < 96 * 2 ** 20, `${bytes} bytes`);
    for (let i = 0; i < 60; i++) full.step(DT);
    assert.equal(raw.exports.memory.buffer.byteLength, bytes);
}

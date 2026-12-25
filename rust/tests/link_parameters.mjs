// world.linkParameters through Wasm: the getters of the ChLinkLock subclasses with a law read back the values their
// setters stored (link_parameters.rs). Shaft points and directions are in world axes; tolerance 1e-14.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const world = await createSystem(module, [0, 0, 0]);
const ground = world.addBody({ mass: 1, fixed: true });
const body = world.addBody({ mass: 1, position: [1, 0.5, 0] });
const close = (a, b) => a.every((v, i) => Math.abs(v - b[i]) <= 1e-14);

world.addScrew(ground, body, [1, 0.5, 0], [0, 0, 1], -0.4);
// addScrew returns no handle: it is the first joint.
assert.deepEqual(world.linkParameters(0), { kind: "screw", thread: -0.4, transmissionRatio: -0.4 / (2 * Math.PI) });

const law = { kind: "sine", amplitude: 0.1, frequencyHz: 2, phase: 0.3, shift: 0.05 };
const actuator = world.addLinActuator(ground, body, [0, 0, 0], [1, 0.5, 0], law, 0.8);
assert.deepEqual(world.linkParameters(actuator), { kind: "lin-actuator", law, offset: 0.8 });

const line = [[-0.5, 0, 0], [0.5, 0.2, 0]];
const ramp = { kind: "ramp", intercept: 0.1, slope: 0.5 };
const trajectory = world.addTrajectory(ground, body, [0, 0, 0], line, ramp, true);
assert.deepEqual(world.linkParameters(trajectory), { kind: "trajectory", line, law: ramp, modulo: true });

const spline = world.addPointSpline(ground, body, [0.5, 0.5, 0], line, 1e-7);
assert.deepEqual(world.linkParameters(spline), { kind: "point-spline", line, tolerance: 1e-7 });

const pulley = world.addPulley(ground, body, { pointA: [0, 0, 0.2], axisA: [0, 0, 1], pointB: [1, 0.5, 0.2],
    axisB: [0, 0, 1], radiusA: 0.3, radiusB: 0.1 });
const p = world.linkParameters(pulley);
assert.equal(p.kind, "pulley");
assert.deepEqual(p.radii, [0.3, 0.1]);
assert.equal(p.transmissionRatio, 0.3 / 0.1);
assert.ok(close(p.positions[0], [0, 0, 0.2]) && close(p.positions[1], [1, 0.5, 0.2]));
assert.ok(close(p.directions[0], [0, 0, 1]) && close(p.directions[1], [0, 0, 1]));

const pin = { position: [1, 0.5, 0], rotation: [1, 0, 0, 0] };
const clearance = world.addClearance(ground, body, pin, pin, 0.05);
assert.deepEqual(world.linkParameters(clearance), { kind: "clearance", clearance: 0.05 });

const gear = world.addLockGear(ground, body, { shaftA: { position: [0, 0, 0], rotation: [1, 0, 0, 0] },
    shaftB: { position: [1, 0.5, 0], rotation: [1, 0, 0, 0] }, ratio: 2, pressureAngle: 0.35, helixAngle: 0.1,
    enforcePhase: true, phase: 0.2 });
const g = world.linkParameters(gear);
assert.equal(g.kind, "gear");
assert.deepEqual([g.transmissionRatio, g.pressureAngle, g.pitchAngle, g.epicyclic, g.enforcePhase, g.phase],
    [2, 0.35, 0.1, false, true, 0.2]);
assert.ok(close(g.positions[1], [1, 0.5, 0]) && close(g.directions[1], [0, 0, 1]));
assert.ok(close(g.frames[0].position, [0, 0, 0]) && close(g.frames[1].position, [0, 0, 0]));
assert.ok(close(g.frames[1].rotation, [1, 0, 0, 0]));

// Another joint, and a handle out of range, throw; the world keeps its joints.
const hinge = world.addRevolute(ground, body, [0, 0, 0], [0, 0, 1]);
assert.throws(() => world.linkParameters(hinge));
assert.throws(() => world.linkParameters(hinge + 1));
assert.deepEqual(world.linkParameters(clearance), { kind: "clearance", clearance: 0.05 });
// world.checkpoint and world.restore keep the settings (ArchiveOut, ArchiveIn), and the restored world steps alike.
for (const add of [
    w => { w.addScrew(0, 1, [1, 0.5, 0], [0, 0, 1], 0.4); return 0; },
    w => w.addPulley(0, 1, { pointA: [0, 0, 0], axisA: [0, 0, 1], pointB: [1, 0.5, 0], axisB: [0, 0, 1],
        radiusA: 0.3, radiusB: 0.1 }),
    w => w.addLockGear(0, 1, { shaftA: { position: [0, 0, 0], rotation: [1, 0, 0, 0] },
        shaftB: { position: [1, 0.5, 0], rotation: [1, 0, 0, 0] }, ratio: 2, pressureAngle: 0.35 }),
    w => w.addLinActuator(0, 1, [0, 0, 0], [1, 0.5, 0], law, 0.8),
    w => w.addTrajectory(0, 1, [0, 0, 0], line, law, false),
    w => w.addPointSpline(0, 1, [0.5, 0.5, 0], line, 1e-7),
    w => w.addClearance(0, 1, pin, pin, 0.05),
]) {
    const make = async () => {
        const w = await createSystem(module, [0, -9.81, 0]);
        w.addBody({ mass: 1, fixed: true });
        w.addBody({ mass: 1, position: [1, 0.5, 0] });
        return w;
    };
    const original = await make();
    const joint = add(original);
    for (let i = 0; i < 5; i++) original.step(1e-3);
    const restored = await make();
    restored.restore(original.checkpoint());
    assert.deepEqual(restored.linkParameters(joint), original.linkParameters(joint));
    for (let i = 0; i < 5; i++) { original.step(1e-3); restored.step(1e-3); }
    assert.deepEqual(restored.state(1).position, original.state(1).position);
}
// A setpoint law comes only from the checkpoint of a native world: here each of its records replaces the one of a ramp.
for (const [kind, ...record] of [[6, 0.7, -0.2, 0.01, 0.005], [7, 0.7, -0.2, 0.01, 0.6], [8, 0.7, -0.2, 0.01, 0.005]]) {
    const w = await createSystem(module, [0, 0, 0]);
    w.addBody({ mass: 1, fixed: true });
    w.addBody({ mass: 1, position: [1, 0.5, 0] });
    const joint = w.addLinActuator(0, 1, [0, 0, 0], [1, 0.5, 0], { kind: "ramp", intercept: 0.123, slope: 0.456 }, 0.8);
    const bytes = Uint8Array.from(w.checkpoint()), view = new DataView(bytes.buffer);
    const at = [...bytes.keys()].slice(0, -36).filter(i =>
        view.getFloat64(i + 1, true) === 0.123 && view.getFloat64(i + 9, true) === 0.456);
    assert.equal(at.length, 1);
    assert.equal(bytes[at[0]], 1);
    bytes[at[0]] = kind;
    record.forEach((v, i) => view.setFloat64(at[0] + 1 + 8 * i, v, true));
    let crc = 0xffffffff;
    for (const byte of bytes.subarray(0, -4)) {
        crc ^= byte;
        for (let i = 0; i < 8; i++) crc = (crc >>> 1) ^ (crc & 1 ? 0xedb88320 : 0);
    }
    view.setUint32(bytes.length - 4, ~crc >>> 0, true);
    w.restore(bytes);
    assert.deepEqual(w.linkParameters(joint), { kind: "lin-actuator", offset: 0.8,
        law: { kind: "setpoint", value: 0.7, rate: -0.2 } });
}

// Shafts off the axes of a body turned about X and Y: the points and directions come back in world axes.
{
    const w = await createSystem(module, [0, 0, 0]);
    const a = w.addBody({ mass: 1, fixed: true, position: [0.2, -0.1, 0.3], orientation: [0.6, 0.8, 0, 0] });
    const b = w.addBody({ mass: 1, position: [1, 0.5, 0], orientation: [0.8, 0, 0.6, 0] });
    const s = Math.SQRT1_2, near = (u, v) => u.every((x, i) => Math.abs(x - v[i]) <= 1e-14);
    const p = w.linkParameters(w.addPulley(a, b, { pointA: [0.1, 0.2, -0.4], axisA: [0, s, s], pointB: [1.5, 0.1, 0.6],
        axisB: [0, s, s], radiusA: 0.3, radiusB: 0.1 }));
    assert.ok(near(p.positions[0], [0.1, 0.2, -0.4]) && near(p.positions[1], [1.5, 0.1, 0.6]));
    assert.ok(near(p.directions[0], [0, s, s]) && near(p.directions[1], [0, s, s]));
}
console.log("link parameters: 7 joint kinds read back, 7 restored from a checkpoint");

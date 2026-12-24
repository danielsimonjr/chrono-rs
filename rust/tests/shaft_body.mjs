// ChShaftBodyRotation and ChShaftBodyTranslation share the moving truss.
// Regenerate shaft-body.csv with src/tests/rust/shaft-body.sh.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShaftCoupledSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(process.argv[2] ??
    "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("shaft-body.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(row => row.split(",").map(Number));
assert.equal(rows.length, 96);
const dt = 1 / 128;
const inertia = [2, 3, 4], torque = [0.5, -0.25, 1];
const system = await createShaftCoupledSystem(module, [0, 0, -1]);
const { world, train } = system;
world.setJointSolver("chrono-psor");
const body = world.addBody({ mass: 3, inertia, position: [1, -0.5, 2] });
world.setOrientation(body, [0.8, 0, 0.6, 0]);
world.setVelocity(body, [0.5, 0.25, -0.5]);
world.setAngularVelocity(body, [0.25, -0.125, 0.5]);
world.accumulateTorque(body, world.addAccumulator(body), torque, true);
const a = train.addShaft({ inertia: 2, angle: 8, speed: 0.25 });
const b = train.addShaft({ inertia: 0.5, angle: -4, speed: -0.125 });
const rot = system.coupleRotation(a, body, [2, 0, 0]);
const slide = system.coupleTranslation(b, body, [0, -3, 0], [0, 0.25, 0.5]);
const read = id => system.shaftBodyState(id);
for (const id of [rot, slide]) assert.equal(read(id).chronoReaction, null);
const dot = (u, v) => u.reduce((sum, x, i) => sum + x * v[i], 0);
const cross = ([a, b, c], [x, y, z]) => [b * z - c * y, c * x - a * z, a * y - b * x];
let maxError = 0, drift = 0;
function close(x, y) {
    maxError = Math.max(maxError, Math.abs(x - y));
    assert.ok(Math.abs(x - y) < 1e-10, x + " vs " + y);
}
for (let n = 1; n <= rows.length; ++n) {
    if (n === 17) system.setShaftDirection(rot, [2, 3, -6]);
    if (n === 25) system.setShaftDirection(slide, [-2, 1, 2]);
    if (n === 33) system.setShaftPoint(slide, [-0.25, 0.5, -0.75]);
    if (n === 49) {
        system.setShaftDirection(rot, [0, 0, -4]);
        system.setShaftDirection(slide, [0, 0, 2]);
        system.setShaftPoint(slide, [0, 0, 0]);
    }
    if (n === 65) system.setShaftPoint(slide, [0.75, 0, 0.25]);
    if (n === 81) system.setShaftDirection(rot, [1, 0, 0]);
    const ta = n <= 48 ? 4 : -2, tb = n <= 48 ? -1 : 3;
    train.setTorque(a, ta);
    train.setTorque(b, tb);
    const bytes = system.checkpoint();
    system.restore(bytes);
    assert.deepEqual(system.checkpoint(), bytes);
    const old = world.state(body);
    const omega = world.directionToLocal(body, old.angularVelocity);
    const speeds = [read(rot).shaftSpeed, read(slide).shaftSpeed];
    const axis = world.directionToWorld(body, read(slide).axis);
    system.step(dt);
    const r = read(rot), s = read(slide);
    assert.deepEqual([r.shaft, r.body, s.shaft, s.body], [a, body, b, body]);
    assert.equal(r.point, null);
    const truss = world.state(body);
    const spin = world.directionToLocal(body, truss.angularVelocity);
    const projected = dot(axis, truss.velocity) + dot(cross(s.point, s.axis), spin);
    close(r.residual, 0);
    close(s.shaftSpeed, projected);
    close(s.residual, s.shaftSpeed - s.bodySpeed);
    drift = Math.max(drift, Math.abs(s.residual));
    const ra = r.chronoReaction, rb = s.chronoReaction;
    const values = [n, system.time, ta, tb, ...r.axis, ...s.axis, ...s.point, train.state(a).angle, r.shaftSpeed,
        train.state(b).angle, s.shaftSpeed, ...truss.position, ...truss.velocity, ...truss.orientation,
        ...truss.angularVelocity, ...spin, ra.shaft, ...ra.body, rb.shaft, ...rb.body, r.bodySpeed, s.bodySpeed, projected];
    assert.equal(values.length, rows[n - 1].length);
    values.forEach((x, i) => close(x, rows[n - 1][i]));
    // The Chrono getters have opposite sign to the applied loads.
    close(system.reaction(rot), -ra.shaft);
    close(system.reaction(slide), -rb.shaft);
    close(2 * (r.shaftSpeed - speeds[0]), dt * (ta - ra.shaft));
    close(0.5 * (s.shaftSpeed - speeds[1]), dt * (tb - rb.shaft));
    const gyro = cross(omega, omega.map((x, i) => x * inertia[i]));
    const moment = cross(s.point, rb.body);
    inertia.forEach((j, i) => {
        close(3 * (truss.velocity[i] - old.velocity[i]), dt * (axis[i] * rb.shaft - (i === 2 ? 3 : 0)));
        close(j * (spin[i] - omega[i]), dt * (torque[i] - ra.body[i] - moment[i] - gyro[i]));
    });
}
assert.ok(drift > 0.002);
const gear = system.addGearbox(a, b, body);
const bytes = system.checkpoint();
assert.throws(() => system.setShaftPoint(rot, [1, 0, 0]));
assert.throws(() => system.setShaftPoint(slide, [Infinity, 0, 0]));
assert.throws(() => system.setShaftDirection(rot, [0, 0, 0]));
assert.throws(() => system.setShaftDirection(gear, [0, 1, 0]));
assert.throws(() => system.setShaftDirection(gear + 1, [0, 1, 0]));
assert.throws(() => read(gear));
assert.deepEqual(system.checkpoint(), bytes);
console.log({ steps: rows.length, maxError, drift });

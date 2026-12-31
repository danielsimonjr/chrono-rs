// ChLinkLockScrew through Wasm. Use the same compiled rows and absolute tolerance as link_lock_screw.rs.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createLinkLockScrew } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const table = (await readFile(new URL("link-lock-screw.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const fixed = { position: [0, 0, 0], rotation: [1, 0, 0, 0] };
const link = await createLinkLockScrew(source);
assert.equal(link.getTransmissionRatio(), 0.05 / (2 * Math.PI));
assert.equal(link.getThread(), (0.05 / (2 * Math.PI)) * (2 * Math.PI));
link.setBodies(fixed, fixed);
link.initialize(fixed);
assert.equal(table.length, 108);
let peak = 0;
for (const [sample, v] of table.entries()) {
    assert.equal(v.length, 163);
    assert.equal(v[0], sample);
    const [, lead, angle, omega, alpha, z, speed, acc] = v;
    const tau = lead / (2 * Math.PI);
    link.setThread(lead);
    link.setBodies({
        position: [0, 0, tau * angle + z], rotation: [Math.cos(angle / 2), 0, 0, Math.sin(angle / 2)],
        velocity: [0, 0, tau * omega + speed], angularVelocity: [0, 0, omega],
        acceleration: [0, 0, tau * alpha + acc], angularAcceleration: [0, 0, alpha],
    }, fixed);
    link.update(0);
    const rows = link.rows();
    assert.equal(rows.length, 5);
    assert.ok(Math.abs(rows[2].cDt2 - acc) <= 1e-11);
    for (const [i, r] of rows.entries()) {
        const actual = [r.c, r.cDt, r.cDt2, r.ct, r.qc, ...r.cq1, ...r.cq2, ...r.cqw1, ...r.cqw2];
        assert.equal(actual.length, 31);
        actual.forEach((x, j) => {
            const y = v[8 + i * 31 + j];
            const error = Math.abs(x - y);
            assert.ok(error <= 1e-11, `${sample} row ${i} field ${j}: ${x} vs ${y}`);
            peak = Math.max(peak, error);
        });
    }
    // #817: exercise every translational subset on each offset motion. Keep
    // both tilt rows and finish by restoring the full five-row mask.
    if (sample % 6 === 5) {
        for (let bits = 0; bits < 8; ++bits) {
            const xyz = [1, 2, 4].map(bit => Boolean(bits & bit));
            link.buildLinkMask([...xyz, false, true, true, false]);
            link.setDisabled(true);
            link.update(0);
            assert.deepEqual(link.rows(), []);
            link.setDisabled(false);
            link.update(0);
            assert.deepEqual(link.rows(), rows.filter((_, i) => i >= 3 || xyz[i]));
        }
    }
}
console.log("108 screw samples, peak error", peak);

const copy = await createLinkLockScrew(source, { thread: 0.25 });
assert.equal(copy.getThread(), 0.25);
copy.setTransmissionRatio(-0.125 / (2 * Math.PI));
for (const bad of [0, NaN, Infinity, Number.MIN_VALUE]) {
    assert.throws(() => copy.setThread(bad));
    assert.throws(() => copy.setTransmissionRatio(bad));
}
assert.throws(() => copy.setTransmissionRatio(Number.MAX_VALUE));
assert.equal(copy.getTransmissionRatio(), -0.125 / (2 * Math.PI));
link.restore(copy.checkpoint());
link.setBodies(fixed, fixed);
link.initialize(fixed);
assert.equal(link.getThread(), -0.125);
link.setBodies({ ...fixed, position: [0, 0, 0.3125] }, fixed);
link.update(0);
assert.equal(link.rows()[2].c, -0.0625);
assert.throws(() => link.update(NaN));
assert.equal(link.rows()[2].c, -0.0625);
link.setDisabled(true);
link.update(1);
assert.deepEqual(link.rows(), []);

// With just the axial row active, marker Z along X and arm Y, the lever arm contributes -Z.
copy.setTransmissionRatio(0.125);
copy.setBodies(fixed, fixed);
copy.initialize({ position: [0, 1, 0], rotation: [0.5, 0.5, 0.5, 0.5] });
copy.buildLinkMask([false, false, true, false, false, false, false]);
copy.update(0);
const axial = copy.rows();
assert.equal(axial.length, 1);
assert.deepEqual(axial[0].cqw1.map(x => x + 0), [1, 0, 0, -0.125, 0, -1]);
assert.deepEqual(axial[0].cqw2.map(x => x + 0), [-1, 0, 0, 0.125, 0, 1]);

const loads = (await readFile(new URL("link-lock-screw-loads.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const screw = await createLinkLockScrew(source);
assert.equal(loads.length, 60);
let wrenchPeak = 0;
for (const [sample, v] of loads.entries()) {
    assert.equal(v.length, 52);
    assert.equal(v[0], sample);
    const pose = i => ({ position: v.slice(i, i + 3), rotation: v.slice(i + 3, i + 7) });
    if (sample % 15 === 0) {
        screw.setTransmissionRatio(v[1]);
        screw.setBodies(fixed, fixed);
        screw.initialize(pose(2));
    }
    screw.setBodies(pose(9), pose(16));
    screw.update(0);
    for (let repeat = 0; repeat < 2; ++repeat) {
        const out = screw.loads(v.slice(23, 28));
        const first = screw.reaction1();
        const actual = [...first.force, ...first.torque, ...out.reactionForce, ...out.reactionTorque, ...out.residualCqL];
        assert.equal(actual.length, 24);
        actual.forEach((x, j) => {
            const y = v[28 + j];
            const diff = Math.abs(x - y);
            assert.ok(diff <= 1e-12, `${sample} field ${j}: ${x} vs ${y}`);
            wrenchPeak = Math.max(wrenchPeak, diff);
        });
    }
}
console.log("60 screw reaction samples, peak error", wrenchPeak);

// Isolate the axial and tilt rows, then release all loads. With no Z row
// the two remaining tilt multipliers must never produce a screw couple.
screw.setBodies(fixed, fixed);
screw.initialize(fixed);
for (const tau of [-0.1, 0.1]) {
    screw.setTransmissionRatio(tau);
    for (let bits = 7; bits >= 0; --bits) {
        const xyz = [1, 2, 4].map(bit => Boolean(bits & bit));
        screw.buildLinkMask([...xyz, false, true, true, false]);
        screw.update(0);
        const [x, y, z] = xyz;
        const axial = z ? 20 : 0;
        for (const [fz, rx, ry] of [[axial, 0, 0], [0, 20, 0], [0, 0, 20], [0, 0, 0]]) {
            const l = Array(Number(x) + Number(y)).fill(0);
            if (z) l.push(fz);
            l.push(rx, ry);
            const out = screw.loads(l);
            const first = screw.reaction1();
            const expected = [0, 0, -fz, -rx / 2, -ry / 2, tau * fz].map(n => n + 0);
            assert.deepEqual([...out.reactionForce, ...out.reactionTorque].map(x => x + 0), expected);
            assert.deepEqual([...first.force, ...first.torque].map(x => -x + 0), expected);
            const scaled = screw.loads(l.map(n => 0.5 * n), { cCqL: 2 });
            assert.deepEqual(scaled.residualCqL.slice(6).map(n => n + 0), expected);
        }
    }
}

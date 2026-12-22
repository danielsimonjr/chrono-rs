// Opposing cylinders and a moving elbow driven by continuous ramp commands.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("hydraulic-arm.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
const dt = 1 / 8192;
const inputs = [t => 1.125 - 768 * t, t => -.875 + 640 * t];

async function arm(elbow) {
    const w = await createSystem(module, [0, 0, -9.8]);
    w.addBody({ fixed: true });
    w.addBody({ mass: 360, position: [.5, 0, 0] });
    w.addBody({ mass: 120, position: [1.375, 0, 0] });
    w.setInertia(1, [9, 24, 32]);
    w.setInertia(2, [4, 7, 9]);
    const frames = [0, 1].map(base => {
        const position = [base, 0, 0];
        assert.equal(w.addRevolute(base, base + 1, position, [0, -1, 0]), base);
        return { position, rotation: [Math.cos(Math.PI / 4), Math.sin(Math.PI / 4), 0, 0] };
    });
    assert.equal(w.addHydraulic(0, 1, { anchorA: [.25, .125, -.5], anchorB: [.25, -.125, 0] }), 0);
    const base = Number(elbow);
    assert.equal(w.addHydraulic(base, base + 1, {
        anchorA: [.25, -.125, elbow ? .375 : .5],
        anchorB: [elbow ? -.125 : .25, .125, 0], throttle: true,
    }), 1);
    return { w, markers: w.hydraulicMarkers(frames) };
}

const cross = ([x, y, z], [u, v, w]) => [y * w - z * v, z * u - x * w, x * v - y * u];
function measure(w, elbow) {
    const values = [], force = [0, 0, -360 * 9.8], moment = [0, 0, 0];
    for (const id of [0, 1]) {
        const { spool, pressure } = w.hydraulicState(id);
        const r = w.hydraulicWrench(id);
        const base = Number(id === 1 && elbow);
        assert.deepEqual([r.bodyA, r.bodyB], [base, base + 1]);
        for (const k of [0, 1, 2]) {
            assert.equal(r.forceA[k], -r.forceB[k]);
            force[k] += base ? r.forceA[k] : r.forceB[k];
            moment[k] += base ? r.torqueA[k] : r.torqueB[k];
        }
        const line = r.pointA.map((v, k) => v - r.pointB[k]);
        assert.ok(Math.hypot(...cross(line, r.forceA)) < 1e-9);
        values.push(inputs[id](w.time - dt), spool, ...pressure, r.stroke, r.speed, r.axialForce,
            ...r.pointA, ...r.pointB, ...r.forceA, ...r.torqueA, ...r.torqueB);
    }
    const spin = w.directionToLocal(1, w.state(1).angularVelocity);
    const gyro = cross(spin, spin.map((v, i) => v * [9, 24, 32][i]));
    const torque = w.directionToLocal(1, moment);
    for (const id of [1, 2]) {
        const b = w.state(id), load = w.appliedLoad(id);
        if (id === 1) {
            assert.ok(Math.hypot(...force.map((v, i) => v - load.force[i])) < 1e-8);
            assert.ok(Math.hypot(...torque.map((v, i) => v - gyro[i] - load.torque[i])) < 1e-8);
        }
        values.push(...b.position, ...b.orientation, ...b.velocity, ...b.angularVelocity, ...load.force, ...load.torque);
    }
    for (const id of [0, 1]) {
        const reaction = w.hydraulicJointReaction(id);
        values.push(...reaction.force, ...reaction.torque);
    }
    return values;
}

function tolerance(i) {
    if (i >= 49) return i < 87 && (i - 49) % 19 < 13 ? 1e-14 : 1e-10;
    const slot = (i - 3) % 23;
    if (slot < 5) return 0;
    return slot < 7 || slot >= 8 && slot < 14 ? 1e-14 : 1e-10;
}

assert.equal(rows.length, 64);
for (const elbow of [false, true]) {
    const { w, markers } = await arm(elbow);
    for (let step = 1; step <= 32; ++step) {
        const row = rows[Number(elbow) * 32 + step - 1];
        assert.equal(row.length, 99);
        assert.deepEqual(row.slice(0, 3), [Number(elbow), step, step * dt]);
        const before = step === 14 ? w.checkpoint() : null;
        w.stepCommandedHydraulics(dt, markers, inputs);
        assert.equal(w.time, row[2]);
        const values = measure(w, elbow);
        assert.equal(values.length, 96);
        values.forEach((value, i) => {
            assert.ok(Math.abs(value - row[i + 3]) <= tolerance(i + 3),
                `elbow=${elbow} step=${step} field=${i + 3}: ${value} vs ${row[i + 3]}`);
        });
        if (before) {
            const after = w.checkpoint();
            w.restore(before);
            w.stepCommandedHydraulics(dt, markers, Float64Array.from(inputs, input => input(w.time)));
            assert.deepEqual(w.checkpoint(), after);
            assert.deepEqual(measure(w, elbow), values);
        }
    }
}

{
    const { w, markers } = await arm(true);
    w.stepCommandedHydraulics(dt, markers, [.2, .3]);
    const saved = w.checkpoint(), values = measure(w, true);
    for (const id of [2, -1, .5]) assert.throws(() => w.hydraulicWrench(id), RangeError);
    for (const bad of [[], null, [1], [1, 0, 1], [inputs[0], () => NaN], [0, Infinity], [0, "1"]]) {
        assert.throws(() => w.stepCommandedHydraulics(dt, markers, bad), RangeError);
    }
    assert.throws(() => w.stepCommandedHydraulics(Number.MAX_VALUE, markers, inputs), RangeError);
    assert.throws(() => w.stepCommandedHydraulics(dt, markers, [inputs[0], () => { throw Error("input"); }]), /input/);
    assert.deepEqual(w.checkpoint(), saved);
    assert.deepEqual(measure(w, true), values);
    w.stepCommandedHydraulics(dt, markers, [-1, 1]);
    const saturated = measure(w, true);
    w.restore(saved);
    w.stepCommandedHydraulics(dt, markers, [-2, 2]);
    assert.deepEqual(measure(w, true), saturated);
}

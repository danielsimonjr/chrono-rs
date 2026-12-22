// ChLinkLockPrismatic on a fixed or pivoting guide, with off-axis ram loads.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("hydraulic-rack.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
const dt = 1 / 8192, law = t => .875 - 512 * t;
const anchor = [.375, .125, .25], axis = [0, -1, 0];
const rotation = [Math.cos(Math.PI / 4), Math.sin(Math.PI / 4), 0, 0];

async function rack(scene) {
    const w = await createSystem(module, [0, 0, -9.8]);
    w.addBody({ fixed: true });
    w.addBody({ fixed: scene !== 1 && scene !== 3, mass: 180, position: [.25, 0, 0] });
    w.addBody({ mass: 24, position: [.375, .25, .125] });
    w.setInertia(1, [4, 12, 14]);
    w.setInertia(2, [.25, .5, 1]);
    if (scene === 3) {
        w.setOrientation(1, [.5, -.5, .5, .5]);
        w.setOrientation(2, [.5, .5, .5, .5]);
    }
    assert.equal(w.addPrismatic(1, 2, anchor, scene === 3 ? [0, -.96, .28] : axis), 0);
    const frames = [{ position: anchor, rotation: scene === 3 ? [.8, .6, 0, 0] : rotation }];
    if (scene === 1 || scene === 3) {
        assert.equal(w.addRevolute(0, 1, [0, 0, 0], [0, 0, 1]), 1);
        frames.push({});
    }
    assert.equal(w.addHydraulic(0, 2, {
        anchorA: [.5, -.5, 0], anchorB: [-.125, 0, .125],
    }), 0);
    const markers = w.hydraulicMarkers(frames);
    if (scene === 2) {
        w.setReferenceToWorld(2, {
            position: [.375 + 1 / 4096, .25, .125 - 1 / 8192],
            rotation: [Math.cos(1 / 4096), 0, Math.sin(1 / 4096), 0],
        });
    }
    return { w, markers };
}

function sample(w, scene) {
    const { spool, pressure } = w.hydraulicState(0);
    const { axialForce, stroke } = w.hydraulicWrench(0);
    const values = [spool, ...pressure.slice(0, 2), axialForce, stroke];
    for (const id of [1, 2]) {
        const b = w.state(id);
        values.push(...b.position, ...b.orientation, ...b.velocity, ...b.angularVelocity);
    }
    const guide = w.hydraulicJointReaction(0);
    values.push(...guide.force, ...guide.torque);
    if (scene === 1 || scene === 3) {
        const pin = w.hydraulicJointReaction(1);
        values.push(...pin.force, ...pin.torque);
    } else {
        values.push(0, 0, 0, 0, 0, 0);
    }
    return values;
}

assert.equal(rows.length, 128);
for (const scene of [0, 1, 2, 3]) {
    const { w, markers } = await rack(scene);
    for (let step = 1; step <= 32; ++step) {
        const row = rows[scene * 32 + step - 1];
        assert.equal(row.length, 46);
        assert.deepEqual(row.slice(0, 3), [scene, step, step * dt]);
        const before = step === 15 ? w.checkpoint() : null;
        const incoming = w.state(2), ram = w.hydraulicWrench(0);
        const basis = [[1, 0, 0], [0, 1, 0], [0, 0, 1]].map(v => w.directionToWorld(1, v));
        w.stepCommandedHydraulics(dt, markers, [law]);
        assert.equal(w.time, row[2]);
        const values = sample(w, scene);
        values.forEach((value, i) => {
            const col = i + 3;
            const tol = col <= 6 ? 0 : col < 34 ? 1e-14 : col < 40 ? 1e-11 : 2e-11;
            assert.ok(Math.abs(value - row[col]) <= tol,
                `scene=${scene} step=${step} field=${col}: ${value} vs ${row[col]}`);
        });
        // Transport the force on the guide to the incoming orientation.
        const local = w.directionToLocal(1, w.hydraulicJointReaction(0).force);
        const velocity = w.state(2).velocity;
        for (const i of [0, 1, 2]) {
            const reaction = local.reduce((sum, component, j) => sum + component * basis[j][i], 0);
            const acceleration = (ram.forceB[i] - reaction) / 24 - (i === 2 ? 9.8 : 0);
            assert.ok(Math.abs(velocity[i] - incoming.velocity[i] - acceleration * dt) < 1e-10);
        }
        if (before) {
            const after = w.checkpoint();
            w.restore(before);
            w.stepCommandedHydraulics(dt, markers, [law(w.time)]);
            assert.deepEqual(w.checkpoint(), after);
            assert.deepEqual(sample(w, scene), values);
        }
    }
}

{
    const { w, markers } = await rack(0);
    assert.throws(() => w.hydraulicMarkers([{ position: anchor }]), RangeError);
    w.stepMarkerHydraulics(dt, markers);
    const saved = w.checkpoint(), prior = sample(w, 0);
    const bad = structuredClone(markers);
    bad.joints[0][1].rotation = [1, 0, 0, 0];
    assert.throws(() => w.stepCommandedHydraulics(dt, bad, [law]), RangeError);
    assert.throws(() => w.stepLinearizedHydraulics(dt), RangeError);
    assert.deepEqual(w.checkpoint(), saved);
    assert.deepEqual(sample(w, 0), prior);
}

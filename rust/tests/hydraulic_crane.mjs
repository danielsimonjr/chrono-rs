// Implicit hydraulic crane. Each step reads only the new command and transverse force.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("hydraulic-crane.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
const dt = 5e-4;
const angle = Math.PI / 6;
const tip = [Math.cos(angle), 0, Math.sin(angle)];
const zero = [0, 0, 0];

async function crane() {
    const world = await createSystem(module, [0, 0, -9.8]);
    const ground = world.addBody({ fixed: true });
    const boom = world.addBody({ mass: 500, position: tip.map(x => x / 2) });
    world.setOrientation(boom, [Math.cos(angle / 2), 0, -Math.sin(angle / 2), 0]);
    const ball = world.addBody({ mass: 100, position: [tip[0], 0, tip[2] - .3] });
    assert.equal(world.addAccumulator(ball), 0);
    assert.equal(world.addRevolute(ground, boom, zero, [0, -1, 0]), 0);
    assert.equal(world.addSpherical(boom, ball, tip), 1);
    assert.equal(world.addHydraulic(ground, boom, {
        anchorA: [Math.sqrt(3) / 2, 0, 0], cylinder: { lengths: [.221, .221] }, pressure: [4.163e6, 3.461e6, 0],
    }), 0);
    return world;
}

function measure(world) {
    const { spool, pressure, stroke, speed, force } = world.hydraulicState(0);
    const values = [spool, pressure[0], pressure[1], stroke, speed, force];
    for (const id of [1, 2]) {
        const b = world.state(id), applied = world.appliedLoad(id);
        values.push(...b.position, ...b.orientation, ...b.velocity, ...b.angularVelocity,
            ...applied.force, ...applied.torque);
    }
    // Joint insertion indices. Reactions are on the ground and boom respectively.
    for (const index of [0, 1]) {
        const load = world.hydraulicJointReaction(index);
        values.push(...load.force, ...load.torque);
    }
    return values;
}

assert.equal(rows.length, 80);
function tolerance(i) {
    if (i === 5) return 1e-14;
    if (i <= 7) return .01;
    if (i === 8 || i >= 11 && i <= 17 || i >= 30 && i <= 36) return 3e-12;
    if (i === 9 || i >= 18 && i <= 23 || i >= 37 && i <= 42) return 2e-9;
    if (i <= 48) return 4e-5;
    return (i - 49) % 6 < 3 ? 6e-4 : 5e-7;
}
for (const lateral of [false, true]) {
    const world = await crane();
    assert.throws(() => world.hydraulicJointReaction(0), RangeError);
    for (let step = 1; step <= 40; ++step) {
        const row = rows[40 * lateral + step - 1];
        assert.equal(row.length, 61);
        assert.deepEqual(row.slice(0, 2), [+lateral, step]);
        world.setHydraulicCommand(0, row[2]);
        world.emptyAccumulator(2, 0);
        world.accumulateForce(2, 0, [0, row[3], 0], zero, true);
        const corrections = world.stepImplicitHydraulics(dt, 50, 1e-4);
        // SparseQR and reduced Cholesky can stop at different corrections.
        assert.ok(Math.abs(corrections - row[4]) <= 3);
        assert.ok(Math.abs(world.time - dt * step) < 1e-15);
        const pin = world.hydraulicJointReaction(0), sphere = world.hydraulicJointReaction(1);
        for (const [id, mass] of [[1, 500], [2, 100]]) {
            const acceleration = world.acceleration(id);
            world.appliedLoad(id).force.forEach((f, i) => {
                const reaction = id === 1 ? sphere.force[i] - pin.force[i] : -sphere.force[i];
                assert.ok(dt * Math.abs(f + reaction - mass * acceleration[i]) <= 1e-4);
            });
        }
        const values = measure(world);
        assert.equal(values.length, 56);
        values.forEach((value, i) => {
            const col = i + 5;
            assert.ok(Math.abs(value - row[col]) <= tolerance(col),
                `lateral=${lateral}, step ${step} field ${col}: ${value} vs ${row[col]}`);
        });
        if (step === 20) {
            const before = world.checkpoint();
            assert.throws(() => world.stepImplicitHydraulics(dt, 1, 1e-4), RangeError);
            assert.deepEqual(world.checkpoint(), before);
            assert.deepEqual(measure(world), values);
            world.restore(before);
            assert.throws(() => world.hydraulicJointReaction(1), RangeError);
        }
    }
    for (const id of [-1, .5, 2, 2 ** 32, NaN]) {
        assert.throws(() => world.hydraulicJointReaction(id), RangeError);
    }
    world.step(dt);
    assert.throws(() => world.hydraulicJointReaction(0), RangeError);
}

for (const duplicate of [true, false]) {
    const world = await crane();
    if (duplicate) world.addSpherical(1, 2, tip);
    else world.addLockRevolute(0, 1, zero, [1, 0, 0, 0]);
    const before = world.checkpoint();
    assert.throws(() => world.stepImplicitHydraulics(dt, 50, 1e-4), RangeError);
    assert.deepEqual(world.checkpoint(), before);
    assert.throws(() => world.stepLinearizedHydraulics(dt), RangeError);
    assert.throws(() => world.stepLinearizedHydraulics(dt, "sparse-qr"), RangeError);
    assert.deepEqual(world.checkpoint(), before);
}

// 48 independent scalar rows, then an excessive iteration budget and a 49th row.
{
    const world = await createSystem(module, zero);
    world.addBody({ fixed: true });
    for (let i = 1; i <= 17; ++i) {
        const p = [i, 0, 0];
        world.addBody({ position: p });
        if (i === 1) world.addHydraulic(0, 1, { pressure: zero });
        assert.equal(world.addSpherical(0, i, p), i - 1);
        if (i === 16) {
            assert.equal(world.stepImplicitHydraulics(dt, 1), 0);
            assert.deepEqual(world.hydraulicJointReaction(15).force, zero);
            const before = world.checkpoint();
            assert.throws(() => world.stepImplicitHydraulics(dt, 100000), RangeError);
            assert.deepEqual(world.checkpoint(), before);
        }
    }
    const before = world.checkpoint();
    assert.throws(() => world.stepImplicitHydraulics(dt), RangeError);
    assert.deepEqual(world.checkpoint(), before);
    assert.throws(() => world.stepLinearizedHydraulics(dt), RangeError);
    assert.throws(() => world.stepLinearizedHydraulics(dt, "sparse-qr"), RangeError);
    assert.deepEqual(world.checkpoint(), before);
}

// The linearized solve uses incoming forces for momentum. The reported
// actuator and body forces are resampled at the outgoing state.
const linearCsv = await readFile(new URL("hydraulic-crane-linearized.csv", import.meta.url), "utf8");
const linearRows = linearCsv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(linearRows.length, 120);

function linearizedStep(world, row, replay, solver, markers) {
    const step = size => markers ? world.stepMarkerHydraulics(size, markers) : world.stepLinearizedHydraulics(size, solver);
    const localSide = [0, row[3], 0];
    world.setHydraulicCommand(0, row[2]);
    world.emptyAccumulator(2, 0);
    if (markers) world.accumulateFrameForce(2, 0, localSide, zero);
    else world.accumulateForce(2, 0, localSide, zero, true);
    const side = world.directionToWorld(2, localSide);
    const line = world.state(1).position;
    line[0] -= Math.sqrt(3) / 2;
    const scale = world.hydraulicState(0).force / Math.hypot(...line);
    const applied = line.map((v, i) => scale * v + side[i] - (i === 2 ? 600 * 9.8 : 0));

    // Restore the pending command at the valve reversal and retry after
    // an overflowing solve. Reactions survive failure but not a restore.
    const before = replay ? world.checkpoint() : null;
    step(dt);
    if (replay) {
        const after = world.checkpoint(), values = measure(world);
        assert.throws(() => step(Number.MAX_VALUE), RangeError);
        assert.deepEqual(world.checkpoint(), after);
        assert.deepEqual(measure(world), values);
        world.restore(before);
        assert.throws(() => world.hydraulicJointReaction(1), RangeError);
        step(dt);
        assert.deepEqual(world.checkpoint(), after);
        assert.deepEqual(measure(world), values);
    }
    // The internal spherical force cancels in the total momentum balance.
    const pin = world.hydraulicJointReaction(0).force;
    const boom = world.acceleration(1), ball = world.acceleration(2);
    applied.forEach((f, i) => {
        const residual = f - pin[i] - 500 * boom[i] - 100 * ball[i];
        // The original full QR reaches 1.45e-9 N s on this balance.
        assert.ok(Math.abs(residual * dt) < (solver === "sparse-qr" ? 3e-9 : 1e-11));
    });
}

function linearBound(i, coupled, ordered, markers) {
    if (markers) {
        if (i <= 7) return 0; // Autonomous spool and pressure samples.
        if (i <= 9 || i >= 11 && i <= 23 || i >= 30 && i <= 42) return 2e-14;
        return 1e-10;
    }
    // QR ordering and marker geometry affect the 1e-8 finite differences on an open
    // valve. The closed-valve and pressure-supplied checks remain tight.
    if (i === 5) return coupled ? 5e-9 : 1e-14;
    if (i <= 7) return coupled ? (ordered ? 5e4 : 3.5e4) : 1e-4;
    if (i === 8 || i >= 11 && i <= 17 || i >= 30 && i <= 36) return coupled ? (ordered ? 1.1e-5 : 8e-6) : 1e-13;
    if (i === 9 || i >= 18 && i <= 23 || i >= 37 && i <= 42) return coupled ? (ordered ? 4.5e-3 : 3e-3) : 1e-10;
    if (i <= 48) return coupled ? 250 : 5e-7;
    if ((i - 49) % 6 < 3) return coupled ? 150 : 5e-6;
    return coupled ? .015 : 2e-6;
}

const markerFrames = [
    { rotation: [Math.cos(Math.PI / 4), Math.sin(Math.PI / 4), 0, 0] },
    { position: tip },
];

async function replayLinear(solver, scatter, framed = false) {
    for (const scene of [0, 1, 2]) {
        const world = await crane();
        const markers = framed ? world.hydraulicMarkers(markerFrames) : null;
        if (scene === 2) {
            world.setReferenceToWorld(2, { position: [tip[0], .0001, tip[2] - .3] });
            world.setMaxPenetrationRecoverySpeed(.125);
        }
        for (let step = 1; step <= 40; ++step) {
            const row = linearRows[40 * scene + step - 1];
            assert.equal(row.length, 61);
            assert.deepEqual(row.slice(0, 2), [scene, step]);
            assert.equal(row[4], 1);
            linearizedStep(world, row, !scatter && step === 17, solver, markers);
            if (solver === "sparse-qr" && step === 1) assert.ok(world.hydraulicState(0).spool === row[5]);
            if (scene === 2 && step === 1) {
                const ball = world.state(2);
                const vy = ball.velocity[1] - .3 * ball.angularVelocity[0];
                assert.ok(Math.abs(vy + .125) < 1e-9);
            }
            // A second pass isolates the mechanical solve. Only spool and
            // pressures are supplied, before requesting applied loads.
            if (scatter) {
                world.setHydraulicState(0, { spool: row[5], pressure: [row[6], row[7], 0] });
            }
            assert.ok(Math.abs(world.time - dt * step) < 1e-15);
            const coupled = !scatter && scene !== 2 && step > 1;
            measure(world).forEach((v, i) => {
                const col = i + 5;
                assert.ok(Math.abs(v - row[col]) <= linearBound(col, coupled, solver === "sparse-qr", markers),
                    `scatter=${scatter} scene=${scene} step ${step} field ${col}: ${v} vs ${row[col]}`);
            });
        }
    }
}

for (const solver of ["reduced", "sparse-qr"]) {
    await replayLinear(solver, false);
    await replayLinear(solver, true);
}

// Recovery limits apply independently in each row, with Chrono's 0.6
// default. A zero override disables correction without removing the joint.
for (const pin of [false, true]) {
    const world = await createSystem(module, zero);
    world.addBody({ fixed: true });
    world.addBody({ mass: 500, position: [1, 0, 0] });
    world.addHydraulic(0, 1);
    if (pin) world.addRevolute(0, 1, [1, 0, 0], [0, 0, 1]);
    else world.addSpherical(0, 1, [1, 0, 0]);
    world.setReferenceToWorld(1, { position: [1, .001, -.001] });
    const before = world.checkpoint();
    for (const limit of [null, 0, .25]) {
        world.restore(before);
        world.setMaxPenetrationRecoverySpeed(limit);
        world.stepLinearizedHydraulics(dt);
        const speed = limit ?? .6;
        // The spherical Jacobian includes the offset from B to A.
        const { velocity: [x, y, z], angularVelocity: [wx, wy, wz] } = world.state(1);
        const d = pin ? 0 : .001;
        assert.ok(Math.hypot(x + d * (wy + wz), y - d * wx + speed, z - d * wx - speed) < 1e-12);
    }
}

await replayLinear("sparse-qr", false, true);

{
    const world = await crane();
    const before = world.checkpoint();
    const valid = world.hydraulicMarkers(markerFrames);
    assert.equal(valid.joints.length, 2);
    assert.equal(valid.lengths.length, 1);
    assert.equal(valid.lengths[0], Math.sqrt((tip[0] / 2 - Math.sqrt(3) / 2) ** 2 + (tip[2] / 2) ** 2));
    for (const bad of [null, [], [{}], [{}, {}], [{ rotation: [2, 0, 0, 0] }, markerFrames[1]],
        [markerFrames[0], { position: tip, axis: zero }], [markerFrames[0], { position: [0, 0, NaN] }]]) {
        assert.throws(() => world.hydraulicMarkers(bad), RangeError);
    }
    for (const change of [
        m => m.joints.pop(),
        m => m.joints[0].pop(),
        m => m.joints[1][0].position[1] = .1,
        m => m.joints[1][0].rotation[0] = NaN,
        m => m.joints[0][0].rotation = [1, 0, 0, 0],
        m => m.lengths[0] = 1,
        m => m.lengths.pop(),
    ]) {
        const bad = structuredClone(valid);
        change(bad);
        assert.throws(() => world.stepMarkerHydraulics(dt, bad), RangeError);
    }
    assert.throws(() => world.stepMarkerHydraulics(0, valid), RangeError);
    assert.deepEqual(world.checkpoint(), before);
    const slot = world.addAccumulator(1);
    world.accumulateFrameForce(1, slot, [0, 1, 0], [1, 0, 0]);
    const saved = world.accumulator(1, slot);
    assert.ok(Math.abs(saved.force[1] - 1) < 1e-14 && Math.abs(saved.torque[2] - 1) < 1e-14);
    assert.throws(() => world.accumulateFrameForce(1, slot, zero, [0, 0, NaN]), RangeError);
    assert.deepEqual(world.accumulator(1, slot), saved);
    world.stepMarkerHydraulics(dt, valid);
}

// With a 45-degree marker rotation two recovery rows saturate at 0.125 m/s.
{
    const world = await crane();
    const markers = world.hydraulicMarkers([markerFrames[0],
        { position: tip, rotation: [Math.cos(Math.PI / 8), 0, 0, Math.sin(Math.PI / 8)] }]);
    world.setReferenceToWorld(2, { position: [tip[0], .0001, tip[2] - .3] });
    world.setMaxPenetrationRecoverySpeed(.125);
    const text = await readFile(new URL("hydraulic-crane-markers.csv", import.meta.url), "utf8");
    const rows = text.trim().split("\n").map(line => line.split(",").map(Number));
    assert.equal(rows.length, 8);
    for (const [index, row] of rows.entries()) {
        assert.equal(row.length, 61);
        assert.deepEqual(row.slice(0, 2), [2, index + 1]);
        linearizedStep(world, row, index === 1, "sparse-qr", markers);
        measure(world).forEach((v, i) => {
            assert.ok(Math.abs(v - row[i + 5]) <= linearBound(i + 5, false, true, markers),
                `tilted step ${index + 1} field ${i + 5}: ${v} vs ${row[i + 5]}`);
        });
        if (!index) {
            const b = world.state(2);
            const speed = b.velocity[1] - .3 * b.angularVelocity[0];
            assert.ok(Math.abs(speed + .125 * Math.SQRT2) < 1e-9);
        }
    }
}

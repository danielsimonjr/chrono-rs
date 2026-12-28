// ChWheelTestRig logic through Wasm (createWheelTestRig) against the table of
// src/tests/rust/wheel-test-rig.sh, the same replay as wheel_test_rig.rs: the
// recorded hub states drive the rig, which computes masses, terrain placement,
// phases, motor functions and the 21 output channels. Tolerances as in the
// native test: 1e-12 for values (relative above 1), 1e-14 rad for the slip and
// camber angles, 5e-8 rad for the steering angle (joint violation of the run,
// 1.9e-8 rad measured; the port reports zero).
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createWheelTestRig } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("wheel-test-rig.csv", import.meta.url), "utf8");
const lines = csv.trim().split("\n").map(l => l.split(","));
const rows = (tag, k) => lines.filter(f => f[0] === tag).map(f => f.slice(1).map(Number)).filter(r => r[0] === k);
const TOL = 1e-12, ANGLE = 1e-14, STEER = 5e-8;
const close = (a, b, tol, what) => assert.ok(Math.abs(a - b) <= tol, `${what}: ${a} vs ${b}`);
const patch = { length: 1.6, width: 1, depth: 0 };
const cases = [
    [{ normalLoad: 3000, camber: 0.05, timeDelay: 0.1, constantSlip: [0.2, 1], slipAngle: { sine: [0.1, 1, 0] } }, 0.5],
    [{ gravity: 0, settlingTime: 0.05, longSpeed: { constant: 0.5 }, angSpeed: { sine: [-2, 0.5, 0] } }, -0.3],
    [{ normalLoad: 2000 }, 0.5],
    [{ constantSlip: [-0.5, 2] }, 0.5],
    [{ normalLoad: 10, timeDelay: 0.02, longSpeed: { constant: -0.4 } }, 0.5],
];
const names = ["SUSPEND", "DROP", "TEST"];
let steps = 0, transitions = 0, worst = 0;
for (const [k, [options, drop]] of cases.entries()) {
    const init = rows("I", k)[0];
    const rig = await createWheelTestRig(module, { compiledQuirks: true, terrain: "RIGID", patch, ...options });
    const radius = init[13];
    const m = rig.mechanism(init[18], init[17], radius);
    close(m.chassisMass, init[4], TOL * Math.max(1, init[4]), "chassis mass");
    close(m.carrierMass, init[5], 0, "carrier mass");
    close(m.inertia, init[7], TOL, "inertia");
    const hub0 = init.slice(10, 13);
    assert.ok(rig.initialize(names[init[1]], drop, hub0, radius));
    assert.ok(!rig.initialize(names[init[1]], drop, hub0, radius));
    const s0 = rig.state(0);
    close(s0.mass, init[3], TOL, "mass");
    close(s0.terrainHeight, init[8], TOL, "terrain height");
    close(s0.settlingTime, init[14], 0, "settling");
    close(s0.timeDelay, init[15], 0, "delay");
    close(s0.patchCenterX, init[16], TOL, "patch center");
    let hubZ = hub0[2];
    for (const r of rows("S", k)) {
        const [t0, t] = [r[2], r[3]];
        const e = rig.advance(t0, hubZ);
        transitions += Number(e.dropDone) + Number(e.outputEnabled);
        const at = `case ${k} step ${r[1]}`;
        const s = rig.state(t);
        assert.equal(s.output, r[4] === 1, `${at} output`);
        close(s.timeDelay, r[5], TOL, `${at} delay`);
        assert.equal(!s.dropActive && s.dropSpeed !== null, r[6] === 1, `${at} drop`);
        const motor = v => (v > -1e299 ? v : null);
        const hub = { pos: r.slice(7, 10), rot: r.slice(10, 14), linVel: r.slice(14, 17), angVelLocal: r.slice(17, 20) };
        hubZ = hub.pos[2];
        const { channels, patchEnd } = rig.channels(hub, {
            wheelForce: r.slice(48, 51), wheelMoment: r.slice(51, 54),
            linMotorForce: motor(r[42]) === null ? null : r[46], rotMotorLoad: motor(r[43]) === null ? null : r[47],
            carrierX: r[36], carrierSpeed: r[35], steeringActuator: null,
        });
        channels.forEach((v, j) => {
            const tol = j === 2 || j === 3 ? ANGLE : j === 4 ? STEER : TOL * Math.max(1, Math.abs(r[20 + j]));
            close(v, r[20 + j], tol, `${at} channel ${j}`);
            if (j !== 4) worst = Math.max(worst, Math.abs(v - r[20 + j]));
        });
        assert.equal(patchEnd, r[41] === 1, `${at} patch end`);
        const fn = (got, want, what) => {
            if (motor(want) === null) assert.equal(got, null, `${at} ${what}`);
            else close(got, want, TOL, `${at} ${what}`);
        };
        fn(s.carrierSpeed, r[42], "carrier motor");
        fn(s.wheelSpeed, r[43], "wheel motor");
        fn(s.slipAngle, r[44], "slip lock");
        fn(s.dropSpeed, r[45], "drop motor");
        steps++;
    }
}
assert.equal(steps, 580);
assert.equal(transitions, 4);

// Rejections leave the rig unchanged; defaults; memory.
const rig = await createWheelTestRig(module, { terrain: "RIGID", patch });
assert.equal(rig.state(0).mass, 0);
assert.equal(rig.advance(0, 0), null);
assert.ok(!rig.initialize("TEST", 0.1, [0, 0, 0], 0));
assert.ok(rig.initialize("TEST", 0.1, [0, 0, 1], 0.5));
close(rig.state(0).mass, 1000 / 9.81, 1e-12, "documented gravity");
assert.equal(rig.advance(NaN, 0), null);
assert.ok(rig.state(0).dropActive);
await assert.rejects(createWheelTestRig(module, { terrain: "MUD" }));
await assert.rejects(createWheelTestRig(module, { stepSize: 0 }));
assert.ok(rig.memoryBytes() < 96 * 2 ** 20);
// The raw channel export refuses an INPUT of the largest accepted size
// without copying it.
{
    const { exports: w } = await WebAssembly.instantiate(module);
    assert.ok(w.wheel_test_rig_new(false, NaN, 1000, 0, 1e-3, 0, -1, 1, 1.6, 1, 0));
    const at = w.input_buffer(64 * 2 ** 20) >>> 0;
    assert.ok(at !== 0);
    assert.equal(w.wheel_test_rig_channels(), 0);
    assert.ok(w.memory.buffer.byteLength < 96 * 2 ** 20, `memory ${w.memory.buffer.byteLength}`);
}
console.log(`wheel_test_rig.mjs: ${steps} steps, largest channel error ${worst}`);

// The assembly receives the visualization type at initialization. The rig's
// own primitive geometry is independent of that setting.
{
    const rig = await createWheelTestRig(module);
    const plain = rig.visualization();
    assert.deepEqual([plain.chassis, plain.suspension, plain.wheel, plain.tire], [null, null, "none", "primitives"]);
    assert.deepEqual(plain.shapes.map(s => s.body), ["rig_ground", "rig_carrier", "rig_carrier", "rig_chassis", "rig_slip"]);
    const [ground, carrier, post, chassis, slip] = plain.shapes;
    const thin = 0.1 * (1 / 3);
    assert.deepEqual(ground.size, [100, thin, thin]);
    assert.deepEqual([carrier.kind, carrier.radius, carrier.height], ["cylinder", 0.05, 0.4]);
    assert.deepEqual(post.size, [thin, thin, 2]);
    assert.equal(post.position[2], -1);
    close(chassis.height, 0.6, TOL, "chassis cylinder");
    assert.deepEqual(slip.size, [0.4, 0.1, 0.4]);
    for (const [s, r, g, b, roughness] of [[ground, 0.42, 0.40, 0.37, 0.55], [carrier, 0.56, 0.45, 0.35, 0.45],
        [post, 0.56, 0.45, 0.35, 0.45], [chassis, 0.63, 0.53, 0.43, 0.45], [slip, 0.35, 0.32, 0.29, 0.6]])
        assert.deepEqual([...s.diffuse, s.roughness], [r, g, b, roughness].map(Math.fround));
    for (const type of ["none", "primitives", "mesh", "collision"]) {
        rig.setVisualizationType(type);
        const suspension = rig.visualization("suspension");
        assert.equal(suspension.shapes.length, 5);
        assert.equal(suspension.shapes[4].body, "rig_chassis");
        assert.equal(suspension.shapes[4].position[2], -0.4);
        const v = rig.visualization("steerable");
        assert.deepEqual([v.chassis, v.suspension, v.wheel, v.tire], [type, type, "none", type]);
        const rack = v.shapes[5];
        assert.deepEqual([rack.body, rack.radius, rack.height], ["rig_rack", 0.025, 0.4]);
        assert.deepEqual(rack.position, [0, 0, 0]);
        assert.deepEqual([...rack.diffuse, rack.roughness], [0.35, 0.32, 0.29, 0.6].map(Math.fround));
        // The cylinder's axis is its local Z rotated into the body frame.
        const [w, x, y, z] = rack.rotation;
        const axis = [2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y)];
        axis.forEach((v, i) => close(v, [0, 1, 0][i], TOL, "rack axis"));
    }
    assert.throws(() => rig.setVisualizationType("unknown"), RangeError);
    assert.throws(() => rig.visualization("unknown"), RangeError);
    const compiled = await createWheelTestRig(module, { compiledQuirks: true, visualization: "mesh" });
    assert.ok(compiled.initialize("SUSPEND", 0, [0, 0, 0], 0.5));
    compiled.setVisualizationType("none");
    const fixed = compiled.visualization("steerable");
    assert.equal(fixed.tire, "mesh");
    assert.deepEqual(fixed.shapes[5].position, [0, 0, -0.4]);
}

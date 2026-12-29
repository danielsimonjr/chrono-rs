// The multibody model of ChWheelTestRig through Wasm (createWheelRigModel) against the table of
// src/tests/rust/wheel-rig-model.sh: the same nine cases, quantities and tolerances as wheel_rig_model.rs, the
// rotational steering actuator and the defaults of the terrain parameters.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import {
    createSystem, createWheelRigModel, createWheelTestRig, wheelTestRigTerrainDefaults, wheelTestRigTerrainForce,
} from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const text = name => readFile(new URL(name, import.meta.url), "utf8");
const data = name => text(`../../data/vehicle/${name}`);
const table = (await text("wheel-rig-model.csv")).trim().split("\n").map(l => l.split(",").map(Number));
const rows = (kind, k) => table.filter(r => r[0] === kind && r[1] === k);

// The tolerances stand once, in the native test.
const native = await text("wheel_rig_model.rs");
const block = /const TOLERANCES[^=]*= \[\n([\s\S]*?)\n\];/.exec(native)[1].replace(/\/\/.*$/gm, "");
const TOLERANCES = JSON.parse(`[${block.trim().replace(/,\s*(?=\]|$)/g, "")}]`);
const NAMES = ["setup", "map", "clock", "position", "rotation", "velocity", "spin", "steer", "offset", "carrier force",
    "wheel load", "tire force", "tire moment", "slips"];
assert.ok(TOLERANCES.length === 9 && TOLERANCES.every(t => t.length === NAMES.length));

const TMEASY = "hmmwv/tire/HMMWV_TMeasyTire.json", MESH = "hmmwv/tire/HMMWV_RigidMeshTire_Coarse.json";
const CASES = [
    [TMEASY, null, { camber: 0.05, timeDelay: 0.02, constantSlip: [0.2, 2], slipAngle: { sine: [0.1, 1, 0] } }],
    [MESH, null, { constantSlip: [0.3, 1.5] }],
    ["hmmwv/tire/HMMWV_RigidTire.json", null, { mode: "DROP", camber: 0.1 }],
    [TMEASY, "hmmwv/suspension/HMMWV_DoubleWishboneFront.json", {
        longSpeed: { constant: 2 }, angSpeed: { constant: 4.4 }, steeringAngle: { sine: [0.15, 2, 0] },
        steeringFeedback: 0.05,
    }],
    ["hmmwv/tire/HMMWV_TMsimpleTire.json", "hmmwv/suspension/HMMWV_ThreeLinkIRS.json",
        { constantSlip: [-0.1, 2], steeringAngle: { constant: 0.1 } }],
    [MESH, "generic/suspension/MultiLink.json", {
        timeDelay: 0.05, longSpeed: { ramp: [0, 2] }, angSpeed: { ramp: [0, 5] }, steeringActuator: { ramp: [0, 0.06] },
    }],
    [TMEASY, "hmmwv/suspension/HMMWV_DoubleWishboneFront.json", { mode: "SUSPEND" }],
    [TMEASY, null, { mode: "SUSPEND", camber: -0.1 }],
    [TMEASY, "generic/suspension/SolidAxle.json", { mode: "DROP" }],
];

async function open(k, extra = {}) {
    const [tire, suspension, options] = CASES[k];
    const scm = k === 1 || k === 5;
    const files = {
        wheel: await data("hmmwv/wheel/HMMWV_Wheel.json"), tire: await data(tire),
        suspension: suspension ? await data(suspension) : undefined,
        mesh: tire === MESH ? await data(JSON.parse(await data(tire))["Contact Mesh"]["Mesh Filename"]) : undefined,
    };
    return createWheelRigModel(module, files, {
        compiledQuirks: true, dropSpeed: 0.5, normalLoad: k < 3 || k === 7 ? 3500 : 9000,
        terrain: scm ? "SCM" : "RIGID", patch: { length: 6, width: scm ? 1 : 4 },
        soil: scm ? { kPhi: 1.5e6, cohesion: 1300, frictionDeg: 31.1, gridSpacing: 0.04 } : { mu: 0.7 },
        ...options, ...extra,
    });
}

// Both sets of local shapes use the same motion, including the case 3 steering feedback.
const corrected = (await createWheelTestRig(module)).visualization("steerable");
const center = corrected.shapes.find(s => s.body === "rig_rack").position;
let count = 0, memory = 0;
for (let k = 0; k < CASES.length; k++) {
    const worst = NAMES.map(() => 0);
    const note = (i, got, want) => {
        assert.equal(got.length, want.length);
        got.forEach((g, j) => {
            assert.ok(Number.isFinite(g));
            worst[i] = Math.max(worst[i], Math.abs(g - want[j]));
        });
    };
    const rig = await open(k, { visualization: "none" });
    const visual = rig.visualization();
    assert.equal(visual.tire, "none");
    assert.equal(visual.suspension, CASES[k][1] ? "none" : null);
    const rack = visual.shapes.find(s => s.body === "rig_rack");
    assert.equal(rack?.position[2], [3, 5, 6, 8].includes(k) ? -0.4 : undefined);
    const mode = CASES[k][2].mode ?? "TEST";
    const [s] = rows(0, k);
    const s0 = rig.state();
    note(0, [s0.mass, s0.terrainHeight, s0.terrainOffset], [s[3], s[6], s[7]]);
    note(0, [...s0.wheelPos, ...s0.hub.rot], s.slice(8, 15));
    note(0, [s0.loadedTravel?.travel ?? 0], [s[16]]);
    assert.ok(Math.abs((s0.loadedTravel?.force ?? 0) - s[17]) <= 1e-4);
    const map = rig.steeringMap();
    assert.deepEqual([map.length, s0.steered], [s[18], s[19] === 1]);
    const points = rows(1, k);
    assert.equal(points.length, map.length);
    points.forEach((r, i) => note(1, map[i], r.slice(2, 4)));
    let step = 0;
    for (const r of rows(2, k)) {
        for (; step < r[2]; step++) rig.advance(2e-3);
        const d = rig.state();
        assert.deepEqual([d.output, mode === "TEST" && !d.dropActive], [r[4] === 1, r[6] === 1]);
        note(2, [d.time, d.timeDelay], [r[3], r[5]]);
        note(3, d.wheelPos, r.slice(7, 10));
        note(3, [...d.pos, d.chassisPos[2]], r.slice(20, 24));
        note(4, d.hub.rot, r.slice(10, 14));
        note(5, d.hub.linVel, r.slice(14, 17));
        note(6, d.hub.angVelLocal, r.slice(17, 20));
        note(7, [d.steeringActuator, d.steeringAngle], r.slice(24, 26));
        if (rack) {
            // The prismatic guide permits translation along chassis Y only.
            const origin = [d.chassisPos[0], d.chassisPos[1] + d.steeringActuator, d.chassisPos[2] - 0.4];
            const offset = local => Math.hypot(...origin.map((v, i) => (v + local[i]) - v));
            assert.ok(offset(center) < 1e-12);
            assert.ok(Math.abs(offset(rack.position) - 0.4) < 1e-12);
        }
        note(8, [d.steeringCorrection], [r[26]]);
        note(9, [d.linMotorForce], [r[27]]);
        note(10, [d.rotMotorLoad], [r[28]]);
        note(11, d.tireForce, r.slice(29, 32));
        note(12, d.tireMoment, r.slice(32, 35));
        assert.deepEqual(d.wheelForce, d.output ? d.tireForce : [0, 0, 0]);
        assert.deepEqual(d.wheelMoment, d.output ? d.tireMoment : [0, 0, 0]);
        assert.equal(d.normalLoad, k < 3 || k === 7 ? 3500 : 9000);
        note(13, d.channels.slice(1, 4), r.slice(36, 39));
        assert.equal(d.channels.length, CASES[k][1] ? 22 : 21);
        note(3, [d.channels[21] ?? 0], [r[39]]);
        count++;
    }
    console.log(`case ${k}: ${NAMES.map((n, i) => `${n} ${worst[i].toExponential(1)}`).join("; ")}`);
    NAMES.forEach((n, i) => assert.ok(worst[i] <= TOLERANCES[k][i], `case ${k} ${n}: ${worst[i]}`));
    const last = rig.state().time;
    assert.throws(() => rig.advance(0));
    assert.throws(() => rig.advance(1e9));
    assert.equal(rig.state().time, last);
    memory = Math.max(memory, rig.memoryBytes());
}
// The longest accepted call, 4096 substeps of 1 ms, and one above it.
{
    const rig = await open(7);
    assert.throws(() => rig.advance(4.0965));
    assert.equal(rig.state().time, 0);
    rig.advance(4.096);
    assert.ok(Math.abs(rig.state().time - 4.096) < 1e-9);
    memory = Math.max(memory, rig.memoryBytes());
}
assert.ok(count > 300);
assert.ok(memory < 96 * 2 ** 20, `${memory} bytes`);

// Rejected input: a terrain that the model does not take, a soil field of another type, texts and settings.
await assert.rejects(open(7, { terrain: "NONE" }));
await assert.rejects(open(7, { terrain: "GRANULAR", patch: { length: 1.6, width: 0.35 }, soil: { radius: 0.05 } }));
await assert.rejects(open(7, { soil: { kPhi: 1e6 } }));
await assert.rejects(open(7, { soil: { mu: -1 } }));
await assert.rejects(open(7, { camber: 1.6 }));
// An SCM patch far beyond the memory: refused, or stored without its empty cells.
for (const length of [1e4, 1e9]) {
    const rig = await open(1, { patch: { length, width: length } }).catch(() => null);
    if (rig) {
        rig.advance(1e-3);
        assert.ok(rig.memoryBytes() < 96 * 2 ** 20);
    }
    console.log(`patch of ${length} m: ${rig ? `${(rig.memoryBytes() / 2 ** 20).toFixed(1)} MiB` : "refused"}`);
}
await assert.rejects(open(7, { steeringFeedback: 0 }));
await assert.rejects(open(7, { steeringAngle: { constant: 0 }, steeringActuator: { constant: 0 } }));
await assert.rejects(createWheelRigModel(module, { wheel: "{}", tire: "{}" }, { terrain: "RIGID", patch: { length: 6, width: 4 } }));

// SteeringActuatorRotational.
{
    const world = await createSystem(module, [0, 0, -9.81]);
    world.setJointSolver("bb");
    const base = world.addBody({ mass: 1, position: [0, 0, 0], fixed: true });
    const arm = world.addBody({ mass: 2, position: [0.2, 0, 0], inertia: [0.02, 0.05, 0.04] });
    const motor = world.addSteeringActuator(base, arm, [0.1, 0, 0], [0, 0, 1], 1);
    assert.throws(() => world.addSteeringActuator(base, 7, [0, 0, 0], [0, 0, 1], 1));
    assert.throws(() => world.addSteeringActuator(base, arm, [0, 0, 0], [0, 0, 0], 1));
    const law = t => 0.6 * Math.sin(2 * Math.PI * 1.5 * t);
    const rate = t => {  // forward_derivative of the library
        const h = t + 4e-6 - t;
        return (4 * (law(t + h) - law(t)) - (law(t + 2 * h) - law(t))) / (2 * h);
    };
    let step = 0, held = 0, worst = 0, n = 0;
    for (const r of table.filter(r => r[0] === 3)) {
        for (; step < r[1]; step++) {
            const t = 2e-3 * step;
            motor.command(law(t), rate(t), held);
            world.step(2e-3);
            held = law(2e-3 * (step + 1));
        }
        worst = Math.max(worst, Math.abs(motor.coordinate() - r[3]));
        n++;
    }
    console.log(`rotational actuator ${worst} rad in ${n} rows`);
    assert.ok(n > 5 && worst <= 5e-11);
    assert.throws(() => motor.command(NaN, 0, 0));
}

// The defaults of the header and CalculateTerrainForce.
const d = await wheelTestRigTerrainDefaults(module);
assert.deepEqual([...Object.values(d.rigid), ...Object.values(d.scm).map(Number), ...Object.values(d.granular)],
    table.find(r => r[0] === 4).slice(1));
const sum = await wheelTestRigTerrainForce(module, [
    { pos: [1, 0, 0], force: [0, 0, 10], torque: [0, 0, 1] },
    { pos: [0, 2, 0], force: [5, 0, 0], torque: [0, 0, 0] },
], [0, 0, 1]);
assert.deepEqual(sum, { force: [5, 0, 10], moment: [0, -15, -9] });
await assert.rejects(wheelTestRigTerrainForce(module, [{ pos: [NaN, 0, 0], force: [0, 0, 0], torque: [0, 0, 0] }], [0, 0, 0]));
console.log(`wheel_rig_model.mjs: ${count} states, ${(memory / 2 ** 20).toFixed(1)} MiB`);

// Moving granular patches from src/tests/rust/wheel-rig-granular.sh.
const beds = (await text("wheel-rig-granular.csv")).trim().split("\n").map(l => l.split(",").map(Number));
for (const layers of [1, 2]) {
    const m = await open(2, {
        terrain: "GRANULAR", mode: "SUSPEND", stepSize: 1e-4, camber: 0,
        patch: { length: 1.6, width: 0.35, depth: 0.1 * (layers - 1) },
        soil: { radius: 0.05, density: 2000, friction: 0.75, cohesion: 10, young: 1e6 },
    });
    let step = 0;
    for (const row of beds.filter(r => r[0] === layers)) {
        assert.equal(row[1], step);
        if (step++) m.advance(1e-4);
        const { rear, front, left, right, bottom, particles } = m.granularPatch();
        const state = m.state();
        const got = [particles.length, rear, front, left, right, bottom, state.wheelPos[2],
            ...particles[0].position, ...particles[0].velocity, ...state.tireForce, ...state.tireMoment];
        assert.equal(row.length, got.length + 2);
        got.forEach((a, i) => assert.ok(Math.abs(a - row[i + 2]) <= (i < 13 ? 1e-13 : 1e-10),
            `layers ${layers} step ${row[1]} column ${i + 2}: ${a} vs ${row[i+2]}`));
    }
    assert.equal(step, 5);
}
await assert.rejects(open(2, {
    terrain: "GRANULAR", patch: { length: 3, width: 1, depth: 0.24 }, soil: {},
}), /4096 particles/);

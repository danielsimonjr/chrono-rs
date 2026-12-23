// Queries and settings of a mounted wheel and tire through Wasm against the compiled table of
// rust/tests/tire_queries.rs (tire-queries.csv, tire-plots.txt), with the same declared tolerances: 1e-10 relative to
// max(1, |value|), 1e-6 for the vertices of the single-precision OBJ reader, six digits for the C++ text files.
// Usage: node tire_queries.mjs chrono_rs.wasm
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem, tirePlotScript } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(process.argv[2]));
const read = file => readFile(new URL(`../../data/vehicle/${file}`, import.meta.url), "utf8");
const TEMPLATES = ["TMeasyTire", "FialaTire", "Pac89Tire", "Pac02Tire", "TMsimpleTire"];
const texts = await Promise.all(TEMPLATES.map(t => read(`hmmwv/tire/HMMWV_${t}.json`)));
const [WHEEL, TIR, RIGID] = await Promise.all([read("hmmwv/wheel/HMMWV_Wheel.json"),
    read("hmmwv/tire/HMMWV_Pac02Tire.tir"), read("hmmwv/tire/HMMWV_RigidMeshTire_Coarse.json")]);
const rows = (await readFile(new URL("tire-queries.csv", import.meta.url), "utf8")).trim().split("\n")
    .map(l => l.split(",").map(Number));
const near = (a, b, limit, what) => {
    const error = Math.abs(a - b) / Math.max(1, Math.abs(b));
    assert.ok(error <= limit, `${what}: ${a} ${b}`);
    return error;
};

async function mount(gravity) {
    const world = await createSystem(module, [0, 0, -gravity]);
    world.resetWheelTerrain(0, Math.fround(0.8));
    const spindle = world.addBody({ mass: 20, inertia: [0.5, 0.8, 0.5], position: [0, 0, 0] });
    return { world, spindle };
}
const setState = (world, spindle, v) => {
    world.setReferenceToWorld(spindle, { position: v.slice(0, 3), rotation: v.slice(3, 7) });
    world.setVelocity(spindle, v.slice(7, 10));
    world.setAngularVelocity(spindle, v.slice(10, 13));
};

let worst = 0;
for (const [kind, text] of texts.entries()) {
    const { world, spindle } = await mount(9.81);
    const wheel = world.addWheel(spindle, WHEEL, kind === 1 ? text : undefined, 0.1);
    if (kind === 0) world.fitTMeasy(wheel, text);
    if (kind > 1) world.fitHandling(wheel, text,
        { side: "right", ...(kind === 3 ? { tir: TIR, compiledQuirks: true } : {}) });
    assert.equal(world.tireTemplate(wheel), TEMPLATES[kind]);
    assert.equal(world.wheelSpindle(wheel), spindle);
    assert.equal(world.tireStep(wheel), null);
    world.setTireStep(wheel, 4e-4);
    assert.equal(world.tireStep(wheel), 4e-4);
    for (const row of rows.filter(r => r.length === 35 && r[0] === kind)) {
        setState(world, spindle, row.slice(2, 15));
        const state = world.wheelState(wheel);
        state.orientation.forEach((x, i) => assert.ok(Math.abs(x - row[5 + i]) < 1e-15));
        const [qw, qx, qy, qz] = state.orientation;
        const axis = [2 * (qx * qy - qw * qz), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz + qw * qx)];
        const omega = axis.reduce((sum, a, i) => sum + a * state.angularVelocity[i], 0);
        assert.ok(Math.abs(state.omega - omega) < 1e-12);
        // The wheel centre is 0.1 m along the spindle Y axis.
        const w = row.slice(12, 15), v = row.slice(9, 12);
        const turn = [w[1] * axis[2] - w[2] * axis[1], w[2] * axis[0] - w[0] * axis[2], w[0] * axis[1] - w[1] * axis[0]];
        assert.deepEqual(state.angularVelocity, w);
        for (let i = 0; i < 3; i++) {
            assert.ok(Math.abs(state.position[i] - row[2 + i] - 0.1 * axis[i]) < 1e-14);
            assert.ok(Math.abs(state.velocity[i] - v[i] - 0.1 * turn[i]) < 1e-13);
        }
        const r = world.tireReport(wheel);
        assert.equal(r.frame !== null, row[15] === 1);
        world.step(2e-3);
        const { states } = world.tireReport(wheel);
        const found = [...(r.frame ? [...r.frame.position, ...r.frame.rotation] : Array(7).fill(0)),
            ...r.force, ...r.moment, r.deflection, r.omega, ...r.gripSaturation, ...states];
        assert.equal(found.length, 19);
        found.forEach((x, i) => { worst = Math.max(worst, near(x, row[16 + i], 1e-10, `${TEMPLATES[kind]} ${row[1]} ${i}`)); });
        const file = rows.find(r => r.length === 3 && r[0] === kind);
        if (row[1] === 35 && file) {
            const numbers = world.tireCheckpoint(wheel, { compiledQuirks: true }).trim().split(" ").map(Number);
            assert.deepEqual(numbers, file.slice(1));
            const full = world.tireCheckpoint(wheel);
            world.setTireStates(wheel, [0, 0]);
            world.readTireCheckpoint(wheel, full);
            assert.deepEqual(world.tireReport(wheel).states, states);
            for (const bad of ["x", "1", "1 inf"]) assert.throws(() => world.readTireCheckpoint(wheel, bad), RangeError);
            assert.throws(() => world.setTireStates(wheel, [NaN, 0]), RangeError);
            assert.throws(() => world.setTireStep(wheel, 0), RangeError);
            assert.deepEqual(world.tireReport(wheel).states, states);
            assert.equal(world.tireStep(wheel), 4e-4);
        }
    }
}

const state = rows.find(r => r.length === 35 && r[1] === 7).slice(2, 15);
{
    const { world, spindle } = await mount(0);
    const rim = world.addWheel(spindle, WHEEL, undefined, 0.1);
    assert.equal(world.tireTemplate(rim), null);
    for (const f of [() => world.tireReport(rim), () => world.tireStep(rim), () => world.setTireStep(rim, 1e-3),
        () => world.tireCheckpoint(rim), () => world.tireTemplate(5), () => world.wheelSpindle(5),
        () => world.applyTireForce(rim, { force: [1, 2] }), () => world.applyTireForce(rim, { force: [1, 2, NaN] })])
        assert.throws(f, RangeError);
    setState(world, spindle, state);
    world.applyTireForce(rim, { point: [0.3, 0.2, 0.1], force: [1000, -2000, 5000], moment: [30, -40, 50] });
    world.step(1e-3);
    const { velocity, angularVelocity } = world.state(spindle);
    const want = rows.find(r => r.length === 7).slice(1);
    [...velocity, ...angularVelocity].forEach((x, i) => near(x, want[i], 1e-10, `supplied force ${i}`));
}
{
    const { world, spindle } = await mount(9.81);
    const mesh = await read(JSON.parse(RIGID)["Contact Mesh"]["Mesh Filename"]);
    // The contact mesh of an offset wheel moves the reference frame, so the state comes first.
    setState(world, spindle, state);
    const wheel = world.addRigidWheel(spindle, WHEEL, RIGID, { offset: 0.1, mesh });
    assert.equal(world.tireTemplate(wheel), "RigidTire");
    const vertices = world.rigidTireVertices(wheel);
    const samples = rows.filter(r => r.length === 8);
    assert.equal(samples.length, Math.ceil(vertices.length / 17));
    for (const [, i, ...want] of samples)
        [...vertices[i].position, ...vertices[i].velocity].forEach((x, k) => near(x, want[k], 1e-6, `vertex ${i}`));
    assert.throws(() => world.tireReport(wheel), RangeError);
    const text = await read("hmmwv/tire/HMMWV_RigidTire.json");
    const slips = rows.filter(r => r.length === 5);
    assert.ok(slips.length > 10);
    for (const [, k, ...want] of slips) {
        const other = await mount(9.81);
        setState(other.world, other.spindle, rows.find(r => r.length === 35 && r[1] === k).slice(2, 15));
        const rigid = other.world.addRigidWheel(other.spindle, WHEEL, text, { offset: 0.1 });
        const slip = other.world.rigidTireSlip(rigid);
        [slip.longitudinalSlip, slip.slipAngle, slip.camber].forEach((x, i) => near(x, want[i], 1e-10, `slip ${k} ${i}`));
        assert.throws(() => other.world.rigidTireSlip(rigid + 1), RangeError);
    }
}

const file = (await readFile(new URL("tire-plots.txt", import.meta.url), "utf8")).split(/^== (\w+)\n/m);
const section = name => file[file.indexOf(name) + 1];
const same = (found, want) => {
    const [a, b] = [found, want].map(t => t.split("\n"));
    assert.equal(a.length, b.length);
    a.forEach((line, i) => {
        if (line === b[i]) return;
        const [x, y] = [line, b[i]].map(l => l.split("\t").map(Number));
        x.forEach((v, k) => assert.ok(Math.abs(v - y[k]) <= 1e-5 * Math.max(1e-9, Math.abs(y[k])), `${line} | ${b[i]}`));
    });
};
same(await tirePlotScript(module, texts[1], { title: "HMMWV", name: "HMMWV Fiala Tire" }), section("Fiala"));
same(await tirePlotScript(module, texts[4], { title: "HMMWV", compiledQuirks: true }), section("TMsimple"));
assert.equal(await tirePlotScript(module, texts[0], { compiledQuirks: true }), "");
assert.ok((await tirePlotScript(module, texts[0], { title: "HMMWV" })).includes("set title 'TMeasy: HMMWV'"));
await assert.rejects(tirePlotScript(module, texts[2]), RangeError);
console.log(`Tire queries: largest relative error ${worst.toExponential(2)}`);

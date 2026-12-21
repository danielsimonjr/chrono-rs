// Offset motor anchors in complete ChSystemNSC JSON. An optional directory
// receives the reconstructed documents for replay by ChArchiveInJSON.
import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { join } from "node:path";
import { checkStep, dt } from "./common/archive_angle.mjs";
import { loadSystemArchive, loadSystemCheckpoint } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const [input, output] = process.argv.slice(3);
const csv = await readFile(input ? join(input, "cpp.csv") : new URL("archive-anchor.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 120);
let line = 0;
const models = [];
for (let id = 0; id < 4; ++id) {
    const name = "archive-anchor-" + id + ".json";
    const original = await readFile(input ? join(input, name) : new URL(name, import.meta.url), "utf8");
    const model = await loadSystemArchive(source, original);
    const text = model.toJson();
    assert.deepEqual(JSON.parse(text), JSON.parse(original));
    models.push(text);
    if (output) await writeFile(join(output, name), text);
    const scene = await loadSystemArchive(source, text);
    const initial = scene.state();
    assert.equal(scene.motorKind(0), id === 1 ? "speed" : "angle");
    if (id === 2) {
        assert.equal(scene.motorKind(1), "speed");
        assert.equal(scene.motors[1].functionId, scene.motors[0].functionId);
    }
    for (let step = 1; step <= 12; ++step) {
        const state = scene.step(dt);
        line = checkStep(rows, line, id, step, state);
        if (step === 1) {
            assert.throws(() => scene.step(0), RangeError);
            assert.deepEqual(scene.state(), state);
        }
    }
    const current = scene.state();
    const moving = id === 1 ? 0 : 1;
    assert.notDeepEqual(current.bodies[moving].position, initial.bodies[moving].position);
    const saved = await loadSystemCheckpoint(source, scene.checkpointJson());
    assert.deepEqual(saved.state().bodies[moving].position, current.bodies[moving].position);
    assert.deepEqual(saved.state().bodies[moving].velocity, current.bodies[moving].velocity);
    assert.deepEqual(scene.state(), current);
    assert.equal(scene.toJson(), text);
    scene.reset();
    assert.deepEqual(scene.state(), initial);
}
assert.equal(line, rows.length);

const scene = await loadSystemArchive(source, models[0]);
const initial = scene.state();
const id = scene.motors[0].functionId;
const first = scene.step(dt);
scene.setConstant(id, Math.PI - 0.125);
assert.throws(() => scene.step(dt), RangeError);
assert.deepEqual(scene.state(), initial);
scene.setConstant(id, -0.0625);
assert.deepEqual(scene.step(dt), first);

// Nonzero local markers must still coincide initially in world space.
const bad = JSON.parse(models[0]);
bad.sys.assembly.links[0].m_frame1.m_csys.pos.x += .25;
await assert.rejects(loadSystemArchive(source, JSON.stringify(bad)), RangeError);
await assert.rejects(loadSystemCheckpoint(source, models[0]), RangeError);

// The second motor encounters a singular target after the first has solved.
const pair = await loadSystemArchive(source, models[3]);
const operand = JSON.parse(models[3]).sys.assembly.links[0].m_func.m_second_fun;
pair.setConstant(operand._object_ID, Math.PI - .0625);
const start = pair.state();
assert.throws(() => pair.step(dt), RangeError);
assert.deepEqual(pair.state(), start);

// A large common translation rounds away both X coordinates of the arms
// in world space. The first velocity solve must use the stored local arms.
for (const reverse of [false, true]) {
    const doc = JSON.parse(models[0]);
    const { links: [motor], bodies } = doc.sys.assembly;
    if (reverse) {
        [motor.m_body1, motor.m_body2] = [motor.m_body2, motor.m_body1];
        [motor.m_frame1, motor.m_frame2] = [motor.m_frame2, motor.m_frame1];
    }
    const solve = async () => {
        const model = await loadSystemArchive(source, JSON.stringify(doc));
        return model.step(dt).bodies[1].velocity;
    };
    const baseline = await solve();
    assert.ok(Math.abs(baseline[1]) > .25);
    for (const body of bodies) body.m_csys.pos.x += 2 ** 53;
    assert.deepEqual(await solve(), baseline);
}

// Replay the signed constraints and reported torques of archived angle motors.
import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { join } from "node:path";
import { loadSystemArchive, loadSystemCheckpoint } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const [input, output] = process.argv.slice(3);
const csv = await readFile(input ? join(input, "cpp.csv") : new URL("archive-angle.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 120);
const dt = 1 / 128;
let line = 0;
const documents = [];
for (let id = 0; id < 4; ++id) {
    const name = "archive-angle-" + id + ".json";
    const original = await readFile(input ? join(input, name) : new URL(name, import.meta.url), "utf8");
    const archive = await loadSystemArchive(source, original);
    const text = archive.toJson();
    assert.deepEqual(JSON.parse(text), JSON.parse(original));
    documents.push(text);
    if (output) await writeFile(join(output, name), text);
    const scene = await loadSystemArchive(source, text);
    const count = id < 2 ? 1 : 2;
    assert.equal(scene.bodyIds.length, count + 1);
    assert.equal(scene.motors.length, count);
    assert.equal(scene.motorKind(0), "angle");
    if (count === 2) {
        assert.equal(scene.motorKind(1), id === 2 ? "speed" : "angle");
        assert.equal(scene.motors[0].functionId, scene.motors[1].functionId);
    }
    for (const bad of [-1, count, 0.5, "0", NaN, 2 ** 32]) {
        assert.throws(() => scene.motorKind(bad), RangeError);
    }
    const initial = scene.state();
    assert.deepEqual(initial.torques, Array(count).fill(0));
    for (let step = 1; step <= 12; ++step) {
        const state = scene.step(dt);
        assert.equal(state.time, step * dt);
        assert.equal(state.torques.length, count);
        for (const [index, body] of state.bodies.entries()) {
            const row = rows[line++];
            assert.equal(row.length, 19);
            assert.deepEqual(row.slice(0, 4), [id, step, index, state.time]);
            const values = [...body.position, ...body.rotation, ...body.velocity, ...body.angularVelocity,
                state.torques[0], state.torques[1] ?? 0];
            for (const [field, value] of values.entries()) {
                const expected = row[4 + field];
                assert.ok(Math.abs(value - expected) < 1e-10,
                    "row " + line + ", column " + (4 + field) + " got " + value + " expected " + expected);
            }
        }
    }
    // A speed-only checkpoint would overwrite the command offset on reload.
    const current = scene.state();
    assert.throws(() => scene.checkpointJson(), RangeError);
    assert.deepEqual(scene.state(), current);
    assert.equal(scene.toJson(), text);
    scene.reset();
    assert.deepEqual(scene.state(), initial);
}
assert.equal(line, rows.length);

{
    const scene = await loadSystemArchive(source, documents[0]);
    const law = scene.motors[0].functionId;
    const original = scene.state();
    const first = scene.step(dt);
    assert.ok(first.bodies[1].angularVelocity[2] < 0);
    scene.setConstant(law, -0.25);
    assert.deepEqual(scene.state(), original);
    const edited = await loadSystemArchive(source, scene.toJson());
    const next = scene.step(dt);
    assert.deepEqual(next, edited.step(dt));
    assert.ok(Math.abs(next.bodies[1].angularVelocity[2] - 1.2 / Math.cos(0.0625)) < 1e-12);
    scene.setConstant(law, Math.PI - 0.125);
    assert.throws(() => scene.step(dt), RangeError);
    assert.deepEqual(scene.state(), original);
    scene.setConstant(law, -0.0625);
    assert.deepEqual(scene.step(dt), first);
}

// The full turn in the ramp reverses the angular Jacobian, but not Ct.
{
    const scene = await loadSystemArchive(source, documents[1]);
    assert.equal(scene.sample(scene.motors[0].functionId, 0)[1], 1.5);
    const first = scene.step(dt);
    const expected = (1.5 - 2 * 0.375) / Math.cos(Math.PI + 0.03125);
    assert.ok(Math.abs(first.bodies[0].angularVelocity[0] - expected) < 1e-12);
}

// A singular target at the outgoing time must not commit either rotor.
{
    const doc = JSON.parse(documents[3]);
    const op = doc.sys.assembly.links[0].m_func;
    op.operation_type = "DIV";
    [op.m_first_fun, op.m_second_fun] = [op.m_second_fun, op.m_first_fun];
    const scene = await loadSystemArchive(source, JSON.stringify(doc));
    const before = scene.step(dt);
    assert.throws(() => scene.step(dt), RangeError);
    assert.deepEqual(scene.state(), before);
    assert.equal(scene.step(dt / 2).time, 1.5 * dt);
}

for (const change of [
    motor => { motor.avoid_angle_drift = true; },
    motor => { motor.mrot = 0.25; },
    motor => { delete motor.rot_offset; },
    motor => { delete motor._version_ChLinkMotorRotationAngle; },
    motor => { motor.m_frame1.m_csys.pos.y = 0.001; },
    motor => { motor.c_rz = false; },
]) {
    const doc = JSON.parse(documents[0]);
    change(doc.sys.assembly.links[0]);
    await assert.rejects(loadSystemArchive(source, JSON.stringify(doc)), RangeError);
}
const saved = JSON.parse(await readFile(new URL("core-resume-0.json", import.meta.url), "utf8"));
const link = saved.sys.assembly.links[0];
link._type = "ChLinkMotorRotationAngle";
link._version_ChLinkMotorRotationAngle = 0;
delete link._version_ChLinkMotorRotationSpeed;
delete link.avoid_angle_drift;
await assert.rejects(loadSystemCheckpoint(source, JSON.stringify(saved)), RangeError);

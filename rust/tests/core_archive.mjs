import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { join } from "node:path";
import { loadSystemArchive, loadSystemCheckpoint } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const [input, output] = process.argv.slice(3);
const csv = await readFile(input ? join(input, "cpp.csv") : new URL("core-archive.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 112);
const dt = 1 / 128;
const commands = [
    () => Math.PI, () => -1.75, () => 2.25,
    t => 1 - 32 * t,
    t => 2 * Math.sin(16 * Math.PI * t - 0.25) + 0.375,
    t => 4 - t,
];
function compareStep(start, id, step, state, justLoaded = false) {
    assert.equal(state.time, step * dt);
    const offset = start + (step - 1) * state.bodies.length;
    for (const [i, body] of state.bodies.entries()) {
        const r = rows[offset + i];
        assert.equal(r.length, 19);
        assert.deepEqual(r.slice(0, 4), [id, step, i, state.time]);
        const data = [...body.position, ...body.rotation, ...body.velocity, ...body.angularVelocity];
        if (!justLoaded) data.push(state.torques[0], state.torques[1] ?? 0);
        data.forEach((value, k) => assert.ok(Math.abs(value - r[4 + k]) < 1e-10,
            `case ${id} step ${step} body ${i} field ${k}: ${value} vs ${r[4 + k]}`));
    }
}

let cursor = 0;
for (const [id, speed] of commands.entries()) {
    const layout = id < 3 ? id : 5 - id;
    const name = `core-archive-${id}.json`;
    const json = await readFile(input ? join(input, name) : new URL(name, import.meta.url), "utf8");
    const model = await loadSystemArchive(source, json);
    assert.throws(() => model.checkpointJson(), RangeError);
    const rewrite = model.toJson();
    assert.deepEqual(JSON.parse(rewrite), JSON.parse(json));
    if (output) await writeFile(join(output, name), rewrite);
    const scene = await loadSystemArchive(source, rewrite);
    assert.equal(scene.motors.length, layout === 2 ? 2 : 1);
    assert.deepEqual(model.bodyIds, scene.bodyIds);
    assert.deepEqual(model.motors, scene.motors);
    const law = scene.motors[0].functionId;
    for (const [i, motor] of scene.motors.entries()) {
        assert.deepEqual([motor.first, motor.second], [scene.bodyIds[0], scene.bodyIds[i + 1]]);
        assert.equal(motor.functionId, law);
    }
    const initial = scene.state();
    assert.deepEqual(initial, model.state());
    assert.equal(initial.bodies.length, scene.motors.length + 1);
    assert.deepEqual(initial.torques, scene.motors.map(() => 0));
    assert.equal(initial.time, 0);
    assert.throws(() => scene.checkpointJson(), RangeError);
    const restarts = [];
    let angle = 0;
    for (let step = 1; step <= 8; step++) {
        // Chrono applies the speed sampled at the start of the step.
        const time = (step - 1) * dt;
        const command = speed(time);
        const sample = scene.sample(law, time);
        assert.deepEqual(sample, model.sample(law, time));
        assert.ok(Math.abs(sample[0] - command) < 1e-14);
        if (id < 3) assert.deepEqual(sample, [command, 0, 0, 0]);
        if (id === 3) assert.deepEqual(sample, [command, -32, 0, 0]);
        if (id === 4) assert.ok(Math.abs(sample[1] - 32 * Math.PI * Math.cos(16 * Math.PI * time - 0.25)) < 1e-12);
        if (id === 5) assert.ok(Math.abs(sample[1] + 1) < 2e-10);
        const state = scene.step(dt);
        assert.deepEqual(model.step(dt), state);
        assert.deepEqual(scene.state(), state);
        const axis = layout === 1 ? 0 : 2;
        for (const body of state.bodies.slice(1)) {
            const relative = state.bodies[0].angularVelocity[axis] - body.angularVelocity[axis];
            assert.ok(Math.abs(relative - command) < 1e-12);
        }
        compareStep(cursor, id, step, state);
        angle += dt * command;
        for (const resumed of restarts) compareStep(cursor, id, step, resumed.step(dt));
        // Save first from the original simulation, then after two resumed steps.
        if (step === 4 || step === 6) {
            const active = step === 4 ? scene : restarts[0];
            const filename = step === 4 ? `core-live-${id}.json` : `core-again-${id}.json`;
            const resumed = await saveLive(active, step, angle, filename);
            compareStep(cursor, id, step, resumed.state(), true);
            restarts.push(resumed);
        }
    }
    await assert.rejects(loadSystemCheckpoint(source, json), RangeError);
    await checkCheckpoint(cursor, id, model);
    cursor += 8 * initial.bodies.length;
    assert.equal(scene.toJson(), rewrite);
    const saved = scene.state();
    const live = scene.checkpointJson();
    for (const fail of [() => scene.setConstant(law, Infinity), () => scene.step(0),
        () => scene.setConstant(scene.bodyIds[0], 1), () => scene.sample(law + 2 ** 32, 1),
        () => scene.sample(law, NaN)]) assert.throws(fail, RangeError);
    assert.deepEqual(scene.state(), saved);
    assert.equal(scene.checkpointJson(), live);
    scene.reset();
    assert.deepEqual(scene.state(), initial);
    assert.throws(() => scene.checkpointJson(), RangeError);
    if (id === 0) await checkTurns(scene, law);
    if (id === 2) {
        scene.step(dt);
        scene.setConstant(law, -3);
        assert.deepEqual(scene.state(), initial);
        assert.throws(() => scene.checkpointJson(), RangeError);
        if (output) await writeFile(join(output, "edited.json"), scene.toJson());
        const edited = await loadSystemArchive(source, scene.toJson());
        assert.deepEqual(edited.motors, model.motors);
        const state = edited.step(dt);
        for (const rotor of state.bodies.slice(1)) assert.ok(Math.abs(rotor.angularVelocity[2] - 3) < 1e-12);
        assert.deepEqual(model.sample(law, 1), [2.25, 0, 0, 0]);
        const resumed = await saveLive(edited, 1, -3 * dt);
        assert.deepEqual(resumed.sample(law, dt), [-3, 0, 0, 0]);
        assert.deepEqual(resumed.motors.map(m => m.functionId), [law, law]);
    }
    if (id === 5) await checkProduct(scene, law, initial);
    for (const corrupt of [
        a => { a._version_ChSystemNSC++; },
        a => {
            a.assembly.bodies[1]._version_ChBody = 0;
            delete a.assembly.bodies[0]._version_ChBody;
        },
        a => { a.assembly.links[0].m_body1._reference_ID = law; },
        a => { a.assembly.links[0].m_frame2.m_csys.rot.e0 = -1; },
        a => { a.assembly.bodies[0]._object_ID = law; },
        a => { a.assembly.bodies[0].variables.inertia.data[1] = 0.5; },
        a => {
            const fn = a.assembly.links[0].m_func;
            fn["_version_" + fn._type]++;
        },
        a => { a.assembly.meshes.push({}); },
    ]) {
        const invalid = JSON.parse(json);
        corrupt(invalid.sys);
        await assert.rejects(loadSystemArchive(source, JSON.stringify(invalid)), RangeError);
    }
}
assert.equal(cursor, rows.length);

async function saveLive(scene, step, angle, filename) {
    const original = scene.toJson();
    const state = scene.state();
    const json = scene.checkpointJson();
    assert.equal(scene.toJson(), original);
    assert.deepEqual(scene.state(), state);
    const { sys } = JSON.parse(json);
    const { assembly } = sys;
    assert.deepEqual([sys.ch_time, sys.step, sys.stepcount], [step * dt, dt, step]);
    const previous = JSON.parse(original).sys.assembly;
    const records = a => [a, ...a.bodies, ...a.links];
    const metadata = a => records(a).map(o => [o._object_ID, o.m_name, o.m_tag]);
    assert.deepEqual(metadata(assembly), metadata(previous));
    for (const record of records(assembly)) assert.equal(record.ChTime, state.time);
    for (const [i, link] of assembly.links.entries()) {
        assert.deepEqual(link.m_func, previous.links[i].m_func);
        assert.ok(Math.abs(link.mrot - angle) < 1e-10);
        assert.equal(link.rot_offset, link.mrot);
    }
    if (output && filename) await writeFile(join(output, filename), json);
    const resumed = await loadSystemCheckpoint(source, json);
    assert.deepEqual(resumed.bodyIds, scene.bodyIds);
    assert.deepEqual(resumed.motors, scene.motors);
    assert.equal(resumed.toJson(), json);
    assert.deepEqual(resumed.state().torques, scene.motors.map(() => 0));
    assert.throws(() => resumed.checkpointJson(), RangeError);
    return resumed;
}

async function checkTurns(scene, law) {
    // 772 steps pass three complete revolutions. The signed motor angle
    // cannot be recovered from just the principal angle of the rotor.
    for (const speed of [Math.PI, -Math.PI]) {
        if (speed < 0) scene.setConstant(law, speed);
        assert.throws(() => scene.checkpointJson(), RangeError);
        for (let i = 0; i < 772; i++) scene.step(dt);
        const resumed = await saveLive(scene, 772, 772 * dt * speed, speed > 0 ? "core-turns.json" : undefined);
        const halfAngle = JSON.parse(resumed.toJson()).sys.assembly.links[0].mrot / 2;
        const [w, , , z] = scene.state().bodies[1].rotation;
        assert.ok(Math.abs(z * Math.cos(halfAngle) + w * Math.sin(halfAngle)) < 5e-15);
        for (const step of [772, 773]) {
            const state = step === 772 ? resumed.state() : resumed.step(dt);
            const rotor = state.bodies[1];
            const half = step * dt * speed / 2;
            assert.equal(state.time, step * dt);
            assert.ok(Math.abs(rotor.rotation[0] - Math.cos(half)) < 1e-10);
            assert.ok(Math.abs(rotor.rotation[3] + Math.sin(half)) < 1e-10);
            assert.ok(Math.abs(rotor.angularVelocity[2] + speed) < 1e-10);
            assert.ok(Math.abs(state.torques[0]) < 1e-10);
        }
        await saveLive(resumed, 773, 773 * dt * speed);
    }
}

// The C++ files are captured after step 4. ChArchiveJSON saves mrot but
// omits the motor's auxiliary angle, so a C++ restart needs a corrected offset.
async function checkCheckpoint(start, id, model) {
    const name = `core-resume-${id}.json`;
    const json = await readFile(input ? join(input, name) : new URL(name, import.meta.url), "utf8");
    await assert.rejects(loadSystemArchive(source, json), RangeError);
    const scene = await loadSystemCheckpoint(source, json);
    assert.deepEqual(scene.bodyIds, model.bodyIds);
    assert.deepEqual(scene.motors, model.motors);
    const saved = scene.state();
    assert.equal(saved.bodies.length, model.bodyIds.length);
    assert.deepEqual(saved.torques, scene.motors.map(() => 0));
    compareStep(start, id, 4, saved, true);
    assert.throws(() => scene.checkpointJson(), RangeError);
    const law = scene.motors[0].functionId;
    assert.deepEqual(scene.sample(law, saved.time), model.sample(law, saved.time));

    const corrected = JSON.parse(json);
    for (const link of corrected.sys.assembly.links) {
        assert.equal(link.rot_offset, 0);
        assert.notEqual(link.mrot, 0);
        link.rot_offset = link.mrot;
    }
    const rewrite = scene.toJson();
    assert.deepEqual(JSON.parse(rewrite), corrected);
    if (output) await writeFile(join(output, name), rewrite);
    const restored = await loadSystemCheckpoint(source, rewrite);
    assert.deepEqual(restored.state(), saved);
    assert.equal(restored.toJson(), rewrite);
    for (let step = 5; step <= 8; ++step) {
        const state = scene.step(dt);
        compareStep(start, id, step, state);
        assert.deepEqual(restored.step(dt), state);
    }
    const final = scene.state();
    const command = corrected.sys.assembly.links[0].m_func;
    const constant = command.m_second_fun?._object_ID ?? law;
    assert.throws(() => scene.setConstant(constant, -1), RangeError);
    assert.throws(() => scene.step(0), RangeError);
    assert.deepEqual(scene.state(), final);
    assert.equal(scene.toJson(), rewrite);
    scene.reset();
    assert.deepEqual(scene.state(), saved);
    assert.throws(() => scene.checkpointJson(), RangeError);
    compareStep(start, id, 5, scene.step(dt));

    for (const corrupt of [
        sys => { sys.ch_time = -dt; },
        sys => { sys.assembly.ChTime += dt; },
        sys => { sys.assembly.bodies[1].ChTime += dt; },
        sys => { sys.assembly.links[0].ChTime += dt; },
        sys => { sys.assembly.links[0].rot_offset += 0.25; },
        sys => { sys.assembly.links[0].mrot += 0.25; },
    ]) {
        const invalid = JSON.parse(json);
        corrupt(invalid.sys);
        await assert.rejects(loadSystemCheckpoint(source, JSON.stringify(invalid)), RangeError);
    }
}

async function checkProduct(scene, law, initial) {
    const archive = JSON.parse(scene.toJson());
    const product = archive.sys.assembly.links[0].m_func;
    const constant = product.m_second_fun._object_ID;
    assert.equal(scene.sample(law, 2)[0], 2);
    scene.step(dt);
    scene.setConstant(constant, 10);
    assert.deepEqual(scene.state(), initial);
    assert.equal(scene.sample(law, 2)[0], 5);
    const edited = await loadSystemArchive(source, scene.toJson());
    assert.equal(edited.sample(law, 2)[0], 5);
    for (let i = 0; i < 2; ++i) {
        const state = edited.step(dt);
        assert.deepEqual(state, scene.step(dt));
        assert.ok(Math.abs(state.bodies[1].angularVelocity[2] + 10 * (1 - i * dt / 4)) < 1e-12);
        assert.ok(Math.abs(state.torques[0] - (i === 0 ? 10 / dt : -2.5)) < 1e-10);
    }

    // dt / (dt - t) is defined at the first step and singular at the next.
    // A rejected command must preserve the clock, motion and previous torque.
    const ramp = product.m_first_fun;
    ramp.m_y0 = dt;
    ramp.m_ang_coeff = -1;
    product.operation_type = "DIV";
    product.m_first_fun = product.m_second_fun;
    product.m_first_fun.m_constant = dt;
    product.m_second_fun = ramp;
    const singular = await loadSystemArchive(source, JSON.stringify(archive));
    assert.equal(singular.sample(law, 0)[0], 1);
    const saved = singular.step(dt);
    assert.equal(saved.time, dt);
    assert.ok(Math.abs(saved.torques[0] - 1 / dt) < 1e-10);
    const live = singular.checkpointJson();
    assert.throws(() => singular.sample(law, dt), RangeError);
    assert.throws(() => singular.step(dt), RangeError);
    assert.deepEqual(singular.state(), saved);
    assert.equal(singular.checkpointJson(), live);
    singular.reset();
    assert.deepEqual(singular.step(dt), saved);

    const unicode = scene.toJson().replace("_obj_1", "Rotor 🚀");
    assert.equal(JSON.parse((await loadSystemArchive(source, unicode)).toJson()).sys.assembly.m_name, "Rotor 🚀");
    await assert.rejects(loadSystemArchive(source, unicode.replace("🚀", "\uD800")), RangeError);
}

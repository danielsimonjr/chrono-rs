import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { join } from "node:path";
import { loadSystemArchive } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const [input, output] = process.argv.slice(3);
const csv = await readFile(input ? join(input, "cpp.csv") : new URL("core-archive.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 56);
let cursor = 0;
for (const [id, speed] of [Math.PI, -1.75, 2.25].entries()) {
    const name = `core-archive-${id}.json`;
    const json = await readFile(input ? join(input, name) : new URL(name, import.meta.url), "utf8");
    const model = await loadSystemArchive(source, json);
    const rewrite = model.toJson();
    assert.deepEqual(JSON.parse(rewrite), JSON.parse(json));
    if (output) await writeFile(join(output, name), rewrite);
    const scene = await loadSystemArchive(source, rewrite);
    assert.equal(scene.motors.length, id === 2 ? 2 : 1);
    assert.deepEqual(model.bodyIds, scene.bodyIds);
    assert.deepEqual(model.motors, scene.motors);
    const law = scene.motors[0].functionId;
    for (const [i, motor] of scene.motors.entries()) {
        assert.deepEqual([motor.first, motor.second], [scene.bodyIds[0], scene.bodyIds[i + 1]]);
        assert.equal(motor.functionId, law);
        assert.deepEqual(scene.sample(law, 0.5), [speed, 0, 0, 0]);
    }
    const initial = scene.state();
    assert.equal(initial.time, 0);
    for (let step = 1; step <= 8; step++) {
        const state = scene.step(1 / 128);
        assert.deepEqual(scene.state(), state);
        for (const [i, body] of state.bodies.entries()) {
            const r = rows[cursor++];
            assert.equal(r.length, 19);
            assert.deepEqual(r.slice(0, 4), [id, step, i, state.time]);
            const data = [...body.position, ...body.rotation, ...body.velocity, ...body.angularVelocity,
                state.torques[0], state.torques[1] ?? 0];
            data.forEach((value, k) => assert.ok(Math.abs(value - r[4 + k]) < 1e-10,
                `case ${id} step ${step} body ${i} field ${k}: ${value} vs ${r[4 + k]}`));
        }
    }
    assert.equal(scene.toJson(), rewrite);
    const saved = scene.state();
    for (const fail of [() => scene.setConstant(law, Infinity), () => scene.step(0),
        () => scene.setConstant(scene.bodyIds[0], 1), () => scene.sample(law + 2 ** 32, 1),
        () => scene.sample(law, NaN)]) assert.throws(fail, RangeError);
    assert.deepEqual(scene.state(), saved);
    scene.reset();
    assert.deepEqual(scene.state(), initial);
    if (id === 2) {
        scene.step(1 / 128);
        scene.setConstant(law, -3);
        assert.deepEqual(scene.state(), initial);
        if (output) await writeFile(join(output, "edited.json"), scene.toJson());
        const edited = await loadSystemArchive(source, scene.toJson());
        assert.deepEqual(edited.motors, model.motors);
        const state = edited.step(1 / 128);
        for (const rotor of state.bodies.slice(1)) assert.ok(Math.abs(rotor.angularVelocity[2] - 3) < 1e-12);
        assert.deepEqual(model.sample(law, 1), [2.25, 0, 0, 0]);
    }
    for (const corrupt of [
        a => { a._version_ChSystemNSC++; },
        a => {
            a.assembly.bodies[1]._version_ChBody = 0;
            delete a.assembly.bodies[0]._version_ChBody;
        },
        a => { a.assembly.links[0].m_body1._reference_ID = law; },
        a => { a.assembly.bodies[0]._object_ID = law; },
        a => { a.assembly.bodies[0].variables.inertia.data[1] = 0.5; },
        a => { a.assembly.links[0].m_func._version_ChFunctionConst++; },
        a => { a.assembly.meshes.push({}); },
    ]) {
        const invalid = JSON.parse(json);
        corrupt(invalid.sys);
        await assert.rejects(loadSystemArchive(source, JSON.stringify(invalid)), RangeError);
    }
}
assert.equal(cursor, rows.length);

// The valid operator archive can be inspected and edited without silently
// replacing a time-dependent command with a constant drive.
const example = JSON.parse(await readFile(new URL("core-archive-0.json", import.meta.url), "utf8"));
const motor = example.sys.assembly.links[0];
const law = motor.m_func._object_ID;
motor.m_func = {
    _type: "ChFunctionOperator", _object_ID: law, _version_ChFunctionOperator: 0,
    _version_N6chrono10ChFunctionE: 0, operation_type: "MUL",
    m_first_fun: { _type: "ChFunctionRamp", _object_ID: 10, _version_ChFunctionRamp: 0,
        m_y0: 1, m_ang_coeff: -0.25 },
    m_second_fun: { _type: "ChFunctionConst", _object_ID: 11, _version_ChFunctionConst: 0, m_constant: 4 },
};
const motion = await loadSystemArchive(source, JSON.stringify(example));
assert.equal(motion.sample(law, 2)[0], 2);
assert.throws(() => motion.step(0.01), RangeError);
motion.setConstant(11, 10);
assert.equal(motion.sample(law, 2)[0], 5);
assert.equal((await loadSystemArchive(source, motion.toJson())).sample(law, 2)[0], 5);

const unicode = motion.toJson().replace("_obj_1", "Rotor 🚀");
assert.equal(JSON.parse((await loadSystemArchive(source, unicode)).toJson()).sys.assembly.m_name, "Rotor 🚀");
await assert.rejects(loadSystemArchive(source, unicode.replace("🚀", "\uD800")), RangeError);

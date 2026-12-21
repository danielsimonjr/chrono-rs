// Replay the C++ motor profiles, exporting both phases for ChArchiveInJSON.
import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { join } from "node:path";
import { loadSequenceArchive, loadSystemArchive, loadSystemCheckpoint } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const [input, output] = process.argv.slice(3);
const read = name => readFile(input ? join(input, name) : new URL(name, import.meta.url), "utf8");
const csv = await read(input ? "cpp.csv" : "archive-profiles.csv");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
let line = 0;
function near(actual, expected) {
    assert.equal(actual.length, expected.length);
    actual.forEach((v, i) => assert.ok(Math.abs(v - expected[i]) < 1e-10,
        `line ${line} field ${i}: ${v} vs ${expected[i]}`));
}

const seqName = "archive-profiles-5.json";
const sequence = await loadSequenceArchive(source, await read(seqName));
assert.equal(sequence.functionIds.length, 6);
assert.equal(sequence.functionIds[0], sequence.functionIds[5]);
const restored = await loadSequenceArchive(source, sequence.toJson());
assert.deepEqual(restored.functionIds, sequence.functionIds);
if (output) await writeFile(join(output, seqName), restored.toJson());
const badSequence = JSON.parse(restored.toJson());
// ChFunctionCycloidal serializes its base, without its own version field.
badSequence.sequence.m_functions[3].fx._version_ChFunctionCycloidal = 0;
await assert.rejects(loadSequenceArchive(source, JSON.stringify(badSequence)), RangeError);

for (let index = 0; index < 5; ++index) {
    const text = await read("archive-profiles-" + index + ".json");
    const scene = await loadSystemArchive(source, text);
    const [scaled, angle, speed] = scene.motors;
    const id = angle.functionId;
    assert.equal(speed.functionId, id);
    assert.notEqual(scaled.functionId, id);

    const expected = JSON.parse(text);
    const profile = doc => doc.sys.assembly.links[0].m_func.m_first_fun;
    assert.equal(profile(expected)._object_ID, id);
    const key = ["m_coeffs", "m_ampl", "m_height", "m_height", "m_displacement"][index];
    const invalid = [
        { m_coeffs: [] }, { m_x_end: .015625 }, { m_width: 0 },
        { _version_ChFunctionCycloidal: 0 }, { m_accel1_end: .875 },
    ][index];
    const bad = JSON.parse(text);
    Object.assign(profile(bad), invalid);
    await assert.rejects(loadSystemArchive(source, JSON.stringify(bad)), RangeError);

    for (const edited of [0, 1]) {
        if (edited) {
            const before = scene.state();
            const archive = scene.toJson();
            for (const values of [[], [1, NaN], [Infinity], [true], new Array(65).fill(0), null]) {
                assert.throws(() => scene.setPolynomial(id, values), RangeError);
            }
            assert.throws(() => scene.setPolynomial(scaled.functionId, [1]), RangeError);
            assert.throws(() => scene.setHeight(id, NaN), RangeError);
            assert.throws(() => scene.setHeight(0, 1), RangeError);
            assert.throws(() => scene.setHeight(scaled.functionId, 1), RangeError);
            assert.throws(() => scene.setConstant(id, 0), RangeError);
            assert.deepEqual(scene.state(), before);
            assert.equal(scene.toJson(), archive);
            if (index === 0) {
                const coefficients = new Float64Array([0, .125, -2]);
                profile(expected)[key] = [...coefficients];
                scene.setPolynomial(id, coefficients);
                coefficients.fill(NaN);
            } else {
                profile(expected)[key] = -.03125;
                scene.setHeight(id, -.03125);
            }
        }
        assert.equal(scene.state().time, 0);
        const json = scene.toJson();
        assert.deepEqual(JSON.parse(json), expected);
        if (output) await writeFile(join(output, "archive-profiles-" + index + "-" + edited + ".json"), json);
        let copy = await loadSystemArchive(source, json);
        assert.deepEqual(copy.motors, scene.motors);
        for (let step = 1; step <= 18; ++step) {
            const row = rows[line++];
            const t = (step - 1) / 128;
            assert.equal(row.length, 20);
            assert.deepEqual(row.slice(0, 4), [index, edited, step, t]);
            near(scene.sample(id, t), row.slice(4, 8));
            near([scene.sample(scaled.functionId, t)[0]], [-2 * row[4]]);
            if (!edited) {
                near(restored.sample(index / 4 + t).slice(0, 3), row.slice(4, 7));
                if (!index) near(restored.sample(1.25 + t).slice(0, 3), row.slice(4, 7));
            }
            for (const model of [scene, copy]) {
                const { time, bodies, torques } = model.step(1 / 128);
                assert.equal(time, step / 128);
                const motion = bodies.slice(1).flatMap(({ rotation, angularVelocity }, i) =>
                    [rotation[0], rotation[3], angularVelocity[2], torques[i]]);
                near(motion, row.slice(8));
            }
            if (step === 8) {
                copy = await loadSystemCheckpoint(source, copy.checkpointJson());
                assert.throws(() => copy.setPolynomial(id, [1]), RangeError);
                assert.throws(() => copy.setHeight(id, 1), RangeError);
            }
        }
    }
}
assert.equal(line, rows.length);

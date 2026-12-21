// Replay C++ checkpoints and export two generations for ChArchiveInJSON.
import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { join } from "node:path";
import { loadSystemArchive, loadSystemCheckpoint } from "../web/chrono.mjs";
import { checkStep, dt } from "./common/archive_angle.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const [input, output] = process.argv.slice(3);
const read = name => readFile(input ? join(input, name) : new URL(name, import.meta.url), "utf8");
const csv = await read(input ? "cpp.csv" : "archive-restart.csv");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 120);
let line = 0;

for (let id = 0; id < 4; ++id) {
    const initial = await read("archive-angle-" + id + ".json");
    const original = await loadSystemArchive(source, initial);
    const controls = JSON.parse(initial).sys.assembly.links;

    async function resume(kind, text, step) {
        await assert.rejects(loadSystemArchive(source, text), RangeError);
        const model = await loadSystemCheckpoint(source, text);
        const corrected = model.toJson();
        const expected = JSON.parse(text);
        for (const [i, link] of expected.sys.assembly.links.entries()) {
            assert.equal(model.motorKind(i), original.motorKind(i));
            if (model.motorKind(i) === "speed") {
                // C++ does not persist the speed integrator's auxiliary angle.
                if (kind === "restart") assert.equal(link.rot_offset, 0);
                else assert.equal(link.rot_offset, link.mrot);
                link.rot_offset = link.mrot;
            } else {
                assert.equal(link.rot_offset, controls[i].rot_offset);
                if (id === 3) assert.ok(link.mrot < -2 * Math.PI);
            }
        }
        assert.deepEqual(JSON.parse(corrected), expected);
        assert.deepEqual(model.motors, original.motors);
        assert.deepEqual(model.bodyIds, original.bodyIds);
        assert.throws(() => model.setConstant(model.motors[0].functionId, 1), RangeError);
        assert.throws(() => model.checkpointJson(), RangeError);
        const before = model.state();
        assert.equal(before.time, step * dt);
        assert.deepEqual(before.torques, controls.map(() => 0));
        const second = await loadSystemCheckpoint(source, corrected);
        assert.equal(second.toJson(), corrected);
        assert.deepEqual(second.state(), before);
        if (output) await writeFile(join(output, "archive-" + kind + "-" + id + ".json"), corrected);
        return model;
    }

    const cpp = await resume("restart", await read("archive-restart-" + id + ".json"), 112);
    const start = cpp.state();
    for (let i = 0; i < 112; ++i) original.step(dt);
    let restored = await resume("live", original.checkpointJson(), 112);
    for (let step = 113; step <= 124; ++step) {
        checkStep(rows, line, id, step, original.step(dt));
        checkStep(rows, line, id, step, cpp.step(dt));
        line = checkStep(rows, line, id, step, restored.step(dt));
        if (step === 118) {
            const saved = restored.checkpointJson();
            assert.throws(() => restored.step(0), RangeError);
            assert.equal(restored.checkpointJson(), saved);
            restored = await resume("again", saved, step);
        }
    }
    cpp.reset();
    assert.deepEqual(cpp.state(), start);
    assert.throws(() => cpp.checkpointJson(), RangeError);
}
assert.equal(line, rows.length);

// The previous command is evaluated against the previous rotor pose.
// Replacing either offset by the other kind's recovery rule must fail.
const mixed = await read("archive-restart-2.json");
for (const change of [
    ([angle]) => { angle.rot_offset = angle.mrot; },
    ([angle]) => { angle.mrot += 0.125; },
    ([, speed]) => { speed.rot_offset = 0.125; },
    ([angle]) => { angle.m_func.m_angular_rate *= 2; },
]) {
    const doc = JSON.parse(mixed);
    change(doc.sys.assembly.links);
    await assert.rejects(loadSystemCheckpoint(source, JSON.stringify(doc)), RangeError);
}

const fast = await loadSystemArchive(source, await read("archive-angle-3.json"));
fast.step(0.5);
assert.throws(() => fast.checkpointJson(), RangeError);
fast.step(dt);
assert.throws(() => fast.checkpointJson(), RangeError);

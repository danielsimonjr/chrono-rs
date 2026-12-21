// Check native C++ saves, Wasm live saves and a second generation of saves.
import assert from "node:assert/strict";
import { writeFile } from "node:fs/promises";
import { join } from "node:path";
import { loadSystemArchive, loadSystemCheckpoint } from "../../web/chrono.mjs";
import { checkStep, dt } from "./archive_angle.mjs";

export async function checkSeries(source, read, output, csv, modelName, snapshot) {
    const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
    assert.equal(rows.length, 120);
    let line = 0;

    for (let id = 0; id < 4; ++id) {
        const initial = await read(modelName + "-" + id + ".json");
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
                    if (id === 1) assert.ok(link.mrot < -2 * Math.PI);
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

        const cpp = await resume("restart", await read(snapshot + "-" + id + ".json"), 112);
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
}

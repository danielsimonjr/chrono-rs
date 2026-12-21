// Replay ChTimestepperHHT settings on both full slider joint formulations.
import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { join } from "node:path";
import { createSliderAssembly, hhtParameters, readHhtArchive, writeHhtArchive } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const fixture = name => readFile(new URL(name, import.meta.url), "utf8");
const rows = (await fixture("hht-archive.csv")).trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 48);
for (let id = 0; id < 6; id++) {
    const name = "hht-archive-" + id + ".json";
    const text = await fixture(name);
    const a = await readHhtArchive(source, text);
    assert.equal(a.objectId, id % 2 ? 1000000001 : null);
    assert.equal(a.timestepperType, "HHT");
    assert.deepEqual(a.options, {
        maxIterations: id ? 5 + id : 6, relativeTolerance: id ? 1e-5 : 1e-4,
        stateTolerance: id ? 1e-8 : 1e-10, multiplierTolerance: id ? 2e-8 : 1e-10,
    });
    const rewrite = await writeHhtArchive(source, a);
    assert.deepEqual(JSON.parse(rewrite), JSON.parse(text));
    assert.deepEqual(await readHhtArchive(source, rewrite), a);
    if (process.env.CHRONO_HHT_REWRITE_DIR)
        await writeFile(join(process.env.CHRONO_HHT_REWRITE_DIR, name), rewrite);
    const model = await createSliderAssembly(source, { alpha: a.alpha, joint: id % 2 ? "mate" : "lock" });
    assert.equal(model.counts().jacobianUpdate, "EVERY_STEP");
    let control = a.options;
    for (let frame = 1; frame <= 8; frame++) {
        const r = rows[id * 8 + frame - 1];
        assert.equal(r.length, 31);
        const params = await hhtParameters(source, r[2]);
        assert.deepEqual(params, { timestepperType: "HHT", alpha: a.alpha, beta: a.beta, gamma: a.gamma });
        const stiffness = frame >= 5 && frame <= 6 ? 8000 : 10;
        control = model.stepControlled(1 / 64, { ...control, stiffness });
        const { total } = model.counts();
        const s = model.state();
        assert.deepEqual(r.slice(0, 9), [id, frame, r[2], a.alpha, a.options.maxIterations,
            total.iterations, total.setupCalls, total.solveCalls, s.time]);
        const planar = v => [v[0], v[6], v[7], v[11]];
        const actual = [...planar(s.position), ...planar(s.velocity), ...planar(s.acceleration), ...s.multipliers];
        actual.forEach((x, j) => assert.ok(Math.abs(x - r[j + 9]) < (j < 8 ? 2e-12 : 2e-9),
            `case ${id} frame ${frame} field ${j}, ${x} vs ${r[j + 9]}`));
    }
    if (id !== 1) continue;
    for (const [from, to] of [
        ["ChTimestepperHHT", "ChTimestepperNewmark"], ["1000000001", "0"],
        ['"_version":1', '"_version":0'], ['"max_iters":6', '"max_iters":6.0'],
        ['"max_iters":6', '"max_iters":0'], ['"alpha":-0.125', '"alpha":0.125'],
        ['"beta":0.31640625', '"beta":0.25'], ['"gamma":0.625', '"gamma":0.5'],
        ['"reltol"', '"verbose":true,"reltol"'], ['"reltol"', '"reltol":1,"reltol"'],
        ['"reltol"', '"jacobian_update_method":0,"reltol"'],
    ]) {
        const invalid = rewrite.replace(from, to);
        assert.notEqual(invalid, rewrite);
        await assert.rejects(readHhtArchive(source, invalid), RangeError);
    }
    const edited = { ...a, ...await hhtParameters(source, -0.25) };
    assert.deepEqual(await readHhtArchive(source, await writeHhtArchive(source, edited)), edited);
    for (const edit of [{ timestepperType: "NEWMARK" }, { verbose: true }, { objectId: 0 },
        { alpha: -0.3 }, { beta: 0.25 }, { gamma: 0.75 }])
        await assert.rejects(writeHhtArchive(source, { ...a, ...edit }), RangeError);
    for (const edit of [{ maxIterations: 0 }, { relativeTolerance: -1 }, { stateTolerance: NaN },
        { multiplierTolerance: 0 }, { stepSize: 0.01 }, { policy: { enabled: false } },
        { jacobianUpdate: "EVERY_ITERATION" }])
        await assert.rejects(writeHhtArchive(source, { ...a, options: { ...a.options, ...edit } }), RangeError);
}
for (const invalid of [Infinity, -Infinity, NaN, "-0.2"])
    await assert.rejects(hhtParameters(source, invalid), RangeError);

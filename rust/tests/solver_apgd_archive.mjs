// Verify inherited APGD settings, post-restore solves and editable archives.
import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { join } from "node:path";
import { readApgdArchive, writeApgdArchive, readBbArchive, solveApgd } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const read = text => readApgdArchive(source, text);
const write = settings => writeApgdArchive(source, settings);
const fixture = name => readFile(new URL(name, import.meta.url), "utf8");
const cases = (await fixture("solver-apgd-archive.csv")).trim().split("\n");
assert.equal(cases.length, 5);
for (const [i, line] of cases.entries()) {
    const name = "solver-apgd-archive-" + i + ".json";
    const json = await fixture(name);
    const data = line.split(",").map(Number);
    assert.equal(data.length, 18);
    const a = await read(json);
    assert.equal(a.solverType, "APGD");
    assert.equal(a.objectId, i % 2 ? 1000000001 : null);
    assert.equal(a.verbose, !!(i % 2));
    const o = a.options;
    assert.equal(o.warmStart, i > 2);
    assert.deepEqual([i, +(a.objectId !== null), o.maxIterations, o.tolerance, a.omega, a.sharpnessLambda],
        data.slice(0, 6));
    const rewrite = await write(a);
    assert.deepEqual(JSON.parse(rewrite), JSON.parse(json));
    assert.deepEqual(await read(rewrite), a);
    if (process.env.CHRONO_APGD_REWRITE_DIR)
        await writeFile(join(process.env.CHRONO_APGD_REWRITE_DIR, name), rewrite);
    const rows = [
        { jacobian: [[0, 1], [4, 1]], bias: 0.25, lambda: -0.25 },
        { jacobian: [[0, 1], [3, -1]], unilateral: true, lambda: 0.5 },
        { jacobian: [[1, 1], [4, -1]], lambda: -0.125 },
        { jacobian: [[2, 1], [5, -1]], lambda: 0.0625 },
    ];
    const result = await solveApgd(source, [1, 1, 1, 0.5, 0.5, 0.5], [-2, 1, -0.5, 0.5, -1, 0.25],
        rows, { ...o, friction: [0.5], compiledQuirks: true });
    assert.equal(result.iterations, data[6]);
    assert.equal(result.violationHistory, undefined);
    const actual = [result.residual, ...result.velocity, ...result.lambda];
    assert.equal(actual.length, 11);
    actual.forEach((x, k) => assert.ok(Math.abs(x - data[k + 7]) < 1e-12));
}

await assert.rejects(read(await fixture("solver-bb-archive-1.json")), RangeError);
await assert.rejects(readBbArchive(source, await fixture("solver-apgd-archive-0.json")), RangeError);
const settings = await read(await fixture("solver-apgd-archive-1.json"));
const doc = await write(settings);
for (const [from, to] of [
    ['"ChSolverAPGD"', '"ChSolverADMM"'],
    ['"APGD"', '"BB"'],
    ["1000000001", "0"],
    ["1000000001", "1.0"],
    ['"_version_N6chrono8ChSolverE":0', '"_version_N6chrono8ChSolverE":1'],
    ['"verbose":true', '"verbose":true,"_version_ChSolverAPGD":0'],
    ['"verbose":true', '"verbose":true,"m_use_precond":true'],
    ['"verbose":true', '"verbose":true,"verbos\\u0065":true'],
    ['"m_max_iterations":24', '"m_max_iterations":24.0'],
    ['"m_warm_start":false', '"m_warm_start":0'],
]) {
    const bad = doc.replace(from, to);
    assert.notEqual(bad, doc);
    await assert.rejects(read(bad), RangeError);
}
settings.objectId = null;
settings.options.warmStart = true;
settings.options.maxIterations = 12;
assert.deepEqual(await read(await write(settings)), settings);
for (const edit of [{ solverType: "BB" }, { objectId: 0 }, { objectId: undefined }, { omega: 0 },
    { sharpnessLambda: NaN }, { verbose: 1 }, { unknown: false }])
    await assert.rejects(write({ ...settings, ...edit }), RangeError);
for (const edit of [{ warmStart: null }, { maxIterations: 0 }, { tolerance: -1 },
    { precondition: true }, { recordViolation: true }, { residual: 1 }])
    await assert.rejects(write({ ...settings, options: { ...settings.options, ...edit } }), RangeError);

const { exports: wasm } = await WebAssembly.instantiate(source);
const bytes = new TextEncoder().encode(doc);
const pointer = wasm.input_buffer(bytes.length);
new Uint8Array(wasm.memory.buffer, pointer, bytes.length).set(bytes);
assert.equal(wasm.apgd_archive_read(), 7);
const values = new Float64Array(wasm.memory.buffer, wasm.output_buffer(), 7).slice();
for (const size of [0, 55, 57, 80]) {
    wasm.input_buffer(size);
    assert.equal(wasm.apgd_archive_write(), 0);
}
for (const [k, bad] of [[0, -1], [1, 0.5], [2, 2], [3, -1], [4, NaN], [5, 0], [6, 1.5]]) {
    const offset = wasm.input_buffer(values.byteLength);
    const view = new DataView(wasm.memory.buffer, offset, values.byteLength);
    values.forEach((x, i) => view.setFloat64(8 * i, i === k ? bad : x, true));
    assert.equal(wasm.apgd_archive_write(), 0);
}

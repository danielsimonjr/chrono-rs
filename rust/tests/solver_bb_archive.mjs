// Reimport ChSolverBB settings, solve, and optionally export JSON for C++ verification.
import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { join } from "node:path";
import { readBbArchive, writeBbArchive, readAdmmArchive, solveBb } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const read = text => readBbArchive(source, text);
const write = settings => writeBbArchive(source, settings);
const fixture = name => readFile(new URL(name, import.meta.url), "utf8");
const cases = (await fixture("solver-bb-archive.csv")).trim().split("\n");
assert.equal(cases.length, 5);
for (const [i, line] of cases.entries()) {
    const name = "solver-bb-archive-" + i + ".json";
    const json = await fixture(name);
    const data = line.split(",").map(Number);
    assert.equal(data.length, 20);
    const a = await read(json);
    assert.equal(a.solverType, "BARZILAIBORWEIN");
    assert.equal(a.objectId, i % 2 ? 1000000001 : null);
    assert.equal(a.verbose, !!(i % 2));
    const o = a.options;
    assert.equal(o.warmStart, i > 2);
    assert.equal(o.precondition, i % 2 === 0);
    assert.deepEqual([i, +(a.objectId !== null), o.maxIterations, o.tolerance, a.omega, a.sharpnessLambda,
        o.armijoWindow, o.armijoBacktrace], data.slice(0, 8));
    const rewrite = await write(a);
    assert.deepEqual(JSON.parse(rewrite), JSON.parse(json));
    assert.deepEqual(await read(rewrite), a);
    if (process.env.CHRONO_BB_REWRITE_DIR)
        await writeFile(join(process.env.CHRONO_BB_REWRITE_DIR, name), rewrite);
    const rows = [
        { jacobian: [[0, 1], [4, 1]], bias: 0.25, lambda: -0.25 },
        { jacobian: [[0, 1], [3, -1]], unilateral: true, lambda: 0.5 },
        { jacobian: [[1, 1], [4, -1]], lambda: -0.125 },
        { jacobian: [[2, 1], [5, -1]], lambda: 0.0625 },
    ];
    const result = await solveBb(source, [1, 1, 1, 0.5, 0.5, 0.5], [-2, 1, -0.5, 0.5, -1, 0.25],
        rows, { ...o, friction: [0.5] });
    assert.equal(result.iterations, data[8]);
    assert.equal(result.violationHistory, undefined);
    const actual = [result.residual, ...result.velocity, ...result.lambda];
    assert.equal(actual.length, 11);
    actual.forEach((x, k) => assert.ok(Math.abs(x - data[k + 9]) < 1e-12));
}

await assert.rejects(read(await fixture("solver-archive-1.json")), RangeError);
await assert.rejects(readAdmmArchive(source, await fixture("solver-bb-archive-0.json")), RangeError);
const settings = await read(await fixture("solver-bb-archive-1.json"));
const doc = await write(settings);
for (const [from, to] of [
    ['"ChSolverBB"', '"ChSolverADMM"'],
    ['"BARZILAIBORWEIN"', '"BB"'],
    ["1000000001", "0"],
    ["1000000001", "1.0"],
    ['"_version_ChSolverBB":0', '"_version_ChSolverBB":1'],
    ['"n_armijo":0', '"n_armijo":0.0'],
    ['"n_armijo":0', '"n_armijo":-1'],
    ['"n_armijo":0', '"n_armijo":0,"n_armij\\u006f":0'],
    ['"n_armijo":0', '"lastgoodres":0'],
    ['"n_armijo":0', '"n_armijo":0,"lastgoodres":0'],
    ['"m_use_precond":false', '"m_use_precond":0'],
]) {
    const bad = doc.replace(from, to);
    assert.notEqual(bad, doc);
    await assert.rejects(read(bad), RangeError);
}
settings.objectId = null;
settings.options.armijoWindow = 4;
settings.options.maxIterations = 12;
assert.deepEqual(await read(await write(settings)), settings);
for (const edit of [{ solverType: "ADMM" }, { objectId: 0 }, { objectId: undefined }, { omega: 0 },
    { sharpnessLambda: NaN }, { verbose: 1 }, { unknown: false }])
    await assert.rejects(write({ ...settings, ...edit }), RangeError);
for (const edit of [{ armijoBacktrace: 257 }, { armijoWindow: 2147483648 }, { maxIterations: 0 },
    { tolerance: -1 }, { precondition: 0 }, { recordViolation: true }, { residual: 1 }])
    await assert.rejects(write({ ...settings, options: { ...settings.options, ...edit } }), RangeError);

const { exports: wasm } = await WebAssembly.instantiate(source);
const bytes = new TextEncoder().encode(doc);
const pointer = wasm.input_buffer(bytes.length);
new Uint8Array(wasm.memory.buffer, pointer, bytes.length).set(bytes);
assert.equal(wasm.bb_archive_read(), 10);
const values = new Float64Array(wasm.memory.buffer, wasm.output_buffer(), 10).slice();
for (const size of [0, 79, 81, 136]) {
    wasm.input_buffer(size);
    assert.equal(wasm.bb_archive_write(), 0);
}
for (const [k, bad] of [[0, -1], [1, 0.5], [2, 2], [6, 1.5], [7, -1], [8, NaN], [9, 257]]) {
    const offset = wasm.input_buffer(values.byteLength);
    const view = new DataView(wasm.memory.buffer, offset, values.byteLength);
    values.forEach((x, i) => view.setFloat64(8 * i, i === k ? bad : x, true));
    assert.equal(wasm.bb_archive_write(), 0);
}

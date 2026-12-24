// Match real C++ round trips and the mixed solve after a fresh restore.
// Optionally export rewrites as described in solver_archive.rs.
import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { join } from "node:path";
import { readAdmmArchive, writeAdmmArchive, solveAdmmContacts } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("solver-archive.csv", import.meta.url), "utf8");
const cases = csv.trim().split("\n");
assert.equal(cases.length, 5);
const read = text => readAdmmArchive(source, text);
const write = settings => writeAdmmArchive(source, settings);
const policies = ["none", "balanced-unscaled", "balanced-fast", "balanced-range"];
for (const [i, line] of cases.entries()) {
    const expected = line.split(",").map(Number);
    assert.equal(expected.length, 29);
    const name = "solver-archive-" + i + ".json";
    const json = await readFile(new URL(name, import.meta.url), "utf8");
    const a = await read(json);
    assert.equal(a.solverType, "ADMM");
    assert.equal(a.objectId, i % 2 ? 1000000001 : null);
    assert.equal(a.verbose, !!(i % 2));
    assert.equal(a.warmStart, i > 2);
    const o = a.options, steps = o.stepAdjustment;
    assert.deepEqual([i, +(a.objectId !== null), o.maxIterations, a.tolerance, a.omega, a.sharpnessLambda,
        +o.precondition, o.rho, o.rhoBilaterals, o.sigma, steps.each, steps.threshold, steps.maxFactor,
        o.primalTolerance, o.dualTolerance, policies.indexOf(steps.policy), +(o.acceleration === "nesterov")],
        expected.slice(0, 17));
    const rewrite = await write(a);
    assert.deepEqual(JSON.parse(rewrite), JSON.parse(json));
    assert.deepEqual(await read(rewrite), a);
    if (process.env.CHRONO_ADMM_REWRITE_DIR)
        await writeFile(join(process.env.CHRONO_ADMM_REWRITE_DIR, name), rewrite);
    const rows = [
        { jacobian: [[0, 1], [4, 1]], bias: 0.25, lambda: -0.25 },
        { jacobian: [[0, 1], [3, -1]], unilateral: true, lambda: 0.5 },
        { jacobian: [[1, 1], [4, -1]], lambda: -0.125 },
        { jacobian: [[2, 1], [5, -1]], lambda: 0.0625 },
    ];
    const warmVelocity = a.warmStart ? [-0.25, 0.5, -0.125, 0.75, -0.25, 0] : undefined;
    const result = await solveAdmmContacts(source, [1, 1, 1, 0.5, 0.5, 0.5], [-2, 1, -0.5, 0.5, -1, 0.25],
        rows, { ...o, friction: [0.5], warmVelocity });
    const actual = [result.primal, result.dual, ...result.velocity, ...result.lambda];
    assert.equal(actual.length, 12);
    actual.forEach((x, k) => assert.ok(Math.abs(x - expected[k + 17]) < 1e-12));
    assert.equal(result.violationHistory, undefined);
}

const settings = await read(await readFile(new URL("solver-archive-1.json", import.meta.url), "utf8"));
const doc = await write(settings);
for (const [from, to] of [
    ['"rho":', '"r\\u0068o":1,"rho":'],
    ['"rho":', '"history":[],"rho":'],
    ['"rho":', '"missing":'],
    ['"verbose":true', '"verbose":1'],
    ['"_version_ChSolverADMM":0', '"_version_ChSolverADMM":1'],
    ["1000000001", "0"],
    ["1000000001", "2147483648"],
    ["1000000001", "1.0"],
    ['"ADMM"', '"PSOR"'],
    ['"ChSolverADMM"', '"ChSolverBB"'],
    ['"NONE"', '"INVALID"'],
    ['"m_max_iterations":24', '"m_max_iterations":2.4'],
    ['"rho":0.125', '"rho":1e500'],
]) {
    const bad = doc.replace(from, to);
    assert.notEqual(bad, doc);
    await assert.rejects(read(bad), RangeError);
}

settings.objectId = null;
settings.options.stepAdjustment.policy = "balanced-range";
settings.options.rhoBilaterals = 0.003;
assert.deepEqual(await read(await write(settings)), settings);
for (const edit of [{ solverType: "PSOR" }, { verbose: 1 }, { objectId: 0 }, { objectId: undefined },
    { warmStart: null }, { tolerance: NaN }, { sharpnessLambda: 0 }, { omega: Infinity }, { extra: true }])
    await assert.rejects(write({ ...settings, ...edit }), RangeError);
for (const edit of [{ acceleration: "nesterov" }, { recordViolation: true }, { warmVelocity: [1] },
    { maxIterations: 0 }, { maxIterations: 1.5 }, { rhoBilaterals: 0 }, { primalTolerance: 0 }, { sigma: -1 },
    { stepAdjustment: { ...settings.options.stepAdjustment, policy: "unsupported" } }])
    await assert.rejects(write({ ...settings, options: { ...settings.options, ...edit } }), RangeError);

// Bypass wrapper validation to test the little-endian ABI.
const { exports: wasm } = await WebAssembly.instantiate(source);
const data = new TextEncoder().encode(doc);
const input = wasm.input_buffer(data.length);
new Uint8Array(wasm.memory.buffer, input, data.length).set(data);
assert.equal(wasm.admm_archive_read(), 17);
const values = new Float64Array(wasm.memory.buffer, wasm.output_buffer(), 17).slice();
for (const size of [0, 16 * 8, 17 * 8 + 1]) {
    wasm.input_buffer(size);
    assert.equal(wasm.admm_archive_write(), 0);
}
for (const [k, bad] of [[0, -1], [1, 0.5], [2, 2], [6, 1.5], [7, -1], [8, NaN], [13, 4], [14, 0]]) {
    const offset = wasm.input_buffer(values.byteLength);
    const view = new DataView(wasm.memory.buffer, offset, values.byteLength);
    values.forEach((x, i) => view.setFloat64(8 * i, i === k ? bad : x, true));
    assert.equal(wasm.admm_archive_write(), 0);
}

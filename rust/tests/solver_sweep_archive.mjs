// Verify inherited sweep settings, post-load solves and optional C++ rewrites.
import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { join } from "node:path";
import { readPJacobiArchive, writePJacobiArchive, solvePJacobi,
    readChronoPsorArchive, writeChronoPsorArchive, solveChronoPsor } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const fixture = name => readFile(new URL(name, import.meta.url), "utf8");
const cases = (await fixture("solver-sweep-archive.csv")).trim().split("\n");
assert.equal(cases.length, 10);
for (const [i, line] of cases.entries()) {
    const sequential = i >= 5, id = i % 5;
    const kind = sequential ? "PSOR" : "PJACOBI";
    const read = sequential ? readChronoPsorArchive : readPJacobiArchive;
    const write = sequential ? writeChronoPsorArchive : writePJacobiArchive;
    const solve = sequential ? solveChronoPsor : solvePJacobi;
    const wrong = sequential ? readPJacobiArchive : readChronoPsorArchive;
    const name = "solver-" + kind.toLowerCase() + "-archive-" + id + ".json";
    const json = await fixture(name);
    const data = line.split(",").map(Number);
    assert.equal(data.length, 19);
    await assert.rejects(wrong(source, json), RangeError);
    const a = await read(source, json);
    assert.equal(a.solverType, kind);
    assert.equal(a.objectId, id % 2 ? 1000000001 : null);
    assert.equal(a.verbose, !!(id % 2));
    const o = a.options;
    assert.equal(o.warmStart, id > 2);
    assert.deepEqual([+sequential, id, +(a.objectId !== null), o.maxIterations, o.tolerance, o.omega, o.sharpness],
        data.slice(0, 7));
    const rewrite = await write(source, a);
    assert.deepEqual(JSON.parse(rewrite), JSON.parse(json));
    assert.deepEqual(await read(source, rewrite), a);
    if (process.env.CHRONO_SWEEP_REWRITE_DIR)
        await writeFile(join(process.env.CHRONO_SWEEP_REWRITE_DIR, name), rewrite);
    const rows = [
        { jacobian: [[0, 1], [4, 1]], bias: 0.25, lambda: -0.25 },
        { jacobian: [[0, 1], [3, -1]], unilateral: true, lambda: 0.5 },
        { jacobian: [[1, 1], [4, -1]], lambda: -0.125 },
        { jacobian: [[2, 1], [5, -1]], lambda: 0.0625 },
    ];
    const result = await solve(source, [1, 1, 1, 0.5, 0.5, 0.5], [-2, 1, -0.5, 0.5, -1, 0.25],
        rows, { ...o, friction: [0.5] });
    assert.equal(result.iterations, data[7]);
    assert.equal(result.violationHistory, undefined);
    const actual = [result.maxViolation, ...result.velocity, ...result.lambda];
    assert.equal(actual.length, 11);
    actual.forEach((x, k) => assert.ok(Math.abs(x - data[k + 8]) < 1e-12));
    if (id !== 1) continue;

    a.objectId = null;
    a.options.omega = 1.25;
    a.options.sharpness = 0.375;
    const edited = await write(source, a);
    assert.deepEqual(await read(source, edited), a);
    for (const [from, to] of [
        ['"verbose":true', '"verbose":true,"verbos\\u0065":true'],
        ['"verbose":true', '"verbose":true,"m_use_precond":true'],
        ['"m_omega":1.25', '"m_omega":2'],
        ['"m_shlambda":0.375', '"m_shlambda":1.01'],
        ['"m_max_iterations":24', '"m_max_iterations":24.0'],
        ['"m_warm_start":false', '"m_warm_start":0'],
    ]) {
        const invalid = edited.replace(from, to);
        assert.notEqual(invalid, edited);
        await assert.rejects(read(source, invalid), RangeError);
    }
    for (const edit of [{ solverType: "BB" }, { objectId: 0 }, { verbose: 1 }, { unknown: false }])
        await assert.rejects(write(source, { ...a, ...edit }), RangeError);
    for (const edit of [{ omega: 0 }, { sharpness: 1.1 }, { warmStart: null }, { maxIterations: 0 },
        { tolerance: -1 }, { precondition: true }, { recordViolation: true }])
        await assert.rejects(write(source, { ...a, options: { ...a.options, ...edit } }), RangeError);
}

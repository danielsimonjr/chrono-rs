// Check both inherited CUSTOM schemas and post-load solves using replacement masses.
import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { join } from "node:path";
import { lumpedSolverInfo, readLumpedArchive, writeLumpedArchive, solveLumped, readLumpedPsorArchive,
    writeLumpedPsorArchive, solveLumpedPsor, readChronoPsorArchive } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const fixture = name => readFile(new URL(name, import.meta.url), "utf8");
const cases = (await fixture("solver-lumped-archive.csv")).trim().split("\n");
assert.equal(cases.length, 8);
const mass = [1.5, 3, 5], rhs = [-3, 2, 5];
for (const [i, line] of cases.entries()) {
    const psor = i >= 4, id = i % 4;
    const data = line.split(",").map(Number);
    assert.equal(data.length, psor ? 15 : 10);
    const flags = await lumpedSolverInfo(source, psor ? "lumped-psor" : "lumped");
    assert.equal(flags.solverType, "CUSTOM");
    assert.deepEqual([+psor, id, +flags.isIterative, +flags.isDirect, +flags.solveRequiresMatrix], data.slice(0, 5));
    const read = psor ? readLumpedPsorArchive : readLumpedArchive;
    const wrong = psor ? readLumpedArchive : readLumpedPsorArchive;
    const write = psor ? writeLumpedPsorArchive : writeLumpedArchive;
    const name = "solver-lumped-archive-" + i + ".json";
    const text = await fixture(name);
    await assert.rejects(wrong(source, text), RangeError);
    await assert.rejects(readChronoPsorArchive(source, text), RangeError);
    const a = await read(source, text);
    assert.equal(a.solverType, "CUSTOM");
    assert.equal(a.objectId, id % 2 ? 1000000001 : null);
    assert.equal(a.verbose, id === 1 || id === 2);
    const rewrite = await write(source, a);
    assert.deepEqual(JSON.parse(rewrite), JSON.parse(text));
    assert.deepEqual(await read(source, rewrite), a);
    if (process.env.CHRONO_LUMPED_REWRITE_DIR)
        await writeFile(join(process.env.CHRONO_LUMPED_REWRITE_DIR, name), rewrite);

    const row = { jacobian: [[0, 1], [1, 0.5], [2, -1]], compliance: 0.125, bias: 0.25, lambda: -0.25 };
    let actual;
    if (psor) {
        const o = a.options;
        assert.equal(o.warmStart, id >= 2);
        const r = await solveLumpedPsor(source, mass, rhs, [row], o);
        assert.equal(r.violationHistory, undefined);
        assert.deepEqual([r.iterations, o.maxIterations, o.tolerance, o.omega, o.sharpness], data.slice(10));
        actual = [r.maxViolation, ...r.velocity, ...r.lambda];
        for (const edit of [{ omega: 2 }, { maxIterations: 0 }, { recordViolation: true }])
            await assert.rejects(write(source, { ...a, options: { ...o, ...edit } }), RangeError);
    } else {
        assert.equal(a.options, undefined);
        actual = [0, ...await solveLumped(source, mass, rhs), row.lambda];
    }
    assert.equal(actual.length, 5);
    actual.forEach((x, k) => assert.ok(Math.abs(x - data[k + 5]) < 1e-13));
    for (const edit of [{ objectId: 0 }, { solverType: "PSOR" }, { verbose: 1 }, { diagonal_M: [1] }])
        await assert.rejects(write(source, { ...a, ...edit }), RangeError);
    if (id !== 1) continue;
    for (const [from, to] of [["ChSolverLumped", "ChSolver"], ["CUSTOM", "PSOR"], ["1000000001", "0"],
        ['"verbose"', '"diagonal_M":[1],"verbose"'], ['"verbose"', '"verbose":true,"verbose"'],
        ['"verbose"', '"record_violation":false,"verbose"']]) {
        const invalid = text.replace(from, to);
        assert.notEqual(invalid, text);
        await assert.rejects(read(source, invalid), RangeError);
    }
}
await assert.rejects(lumpedSolverInfo(source, "PSOR"), RangeError);
await assert.rejects(readLumpedPsorArchive(source, await fixture("solver-psor-archive-0.json")), RangeError);

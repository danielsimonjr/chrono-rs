// The Wasm twin of tests/fmi_winch.rs: tests/fmi-winch.csv against createExternalFmu with the winch units.
// Tolerance, declared before the comparison: 1e-14 of max(1, |value|); texts, integers and counts exactly.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createExternalFmu, fmi2ArchiveVariables } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(process.argv[2]));
const table = (await readFile(new URL("./fmi-winch.csv", import.meta.url), "utf8")).trim().split("\n").map(l => l.split(",").map(Number));
const rows = (kind, version) => table.filter(r => r[0] === kind && r[1] === version).map(r => r.slice(2));
const text = codes => String.fromCharCode(...codes);
let count = 0, worst = 0;
for (const v of [2, 3]) {
    const load = options => createExternalFmu(module, `winch${v}`, options);
    // Texts and lists.
    const fmu = await load({ verbose: true, file: "winch.fmu" });
    ["state", "real", "int", "input"].forEach((k, i) => assert.equal(fmu.list(k).join("\n") + "\n", text(rows(1, v)[i].slice(1))));
    assert.equal(fmu.log, text(rows(2, v)[0]));
    assert.equal(fmu.printFmuVariables(), text(rows(3, v)[0]));
    assert.equal((await load()).log, "");
    // Steps.
    fmu.setInitialCondition("x", -0.25);
    fmu.setIntParameterValue("gear", 4);
    fmu.setStringParameterValue("label", "drum");
    fmu.setRealInputFunction("u", { amplitude: 2, rate: 5, shift: 0.3 });
    fmu.initialize();
    for (const [step, ...expected] of rows(4, v)) {
        fmu.step(0.01);
        const values = [fmu.states()[0], fmu.getRealVariable("der(x)"), fmu.getIntVariable("gear"), fmu.getIntVariable("turns"),
            fmu.getRealVariable("u"), ...fmu.getVecVariable("offset")];
        assert.equal(values.length, expected.length);
        values.forEach((x, i) => { worst = Math.max(worst, Math.abs(x - expected[i]) / Math.max(1, Math.abs(expected[i]))); count++; });
        if (step === 3) fmu.setVecVariable("offset", [0.1, -0.7, 1.3]);
        if (step === 6) fmu.setIntVariable("gear", -2.9);
        if (step === 9) fmu.setVecVariable("offset", [-5, 1e-3, 0.25]);
    }
    for (const [value, gear] of rows(5, v)) {
        fmu.setIntVariable("gear", value);
        assert.equal(fmu.getIntVariable("gear"), gear);
    }
    // SetDebugLogging: as compiled, a call with false is ignored; by default it stops the messages.
    const categories = ["logEvents", "logStatus"];
    const quirks = await load({ compiledQuirks: true });
    let calls = 0;
    for (const [on, reached] of rows(6, v)) {
        assert.equal(quirks.setDebugLogging(on === 1, categories), true);
        assert.equal(calls += on, reached);
    }
    assert.equal(quirks.debugCategories().join("\n") + "\n", text(rows(7, v)[0]));
    const plain = await load();
    assert.equal(plain.setDebugLogging(true, categories), true);
    assert.deepEqual(plain.debugCategories(), categories);
    assert.equal(plain.setDebugLogging(false), false);
    assert.deepEqual(plain.debugCategories(), []);
    // Refused calls keep the unit.
    plain.initialize();
    plain.setVecVariable("offset", [1, 2, 3]);
    for (const value of [2147483648, -2147483649, NaN, Infinity, 1e300]) assert.throws(() => plain.setIntVariable("gear", value), RangeError);
    for (const name of ["x", "nope", "label", "turns"]) assert.throws(() => plain.setIntVariable(name, 1), RangeError);
    for (const name of ["x", "nope", "label"]) assert.throws(() => plain.getIntVariable(name), RangeError);
    assert.throws(() => plain.getVecVariable("nope"), RangeError);
    for (const bad of [[7, 8, NaN], [7, 8, Infinity], [7, 8]]) assert.throws(() => plain.setVecVariable("offset", bad), RangeError);
    assert.throws(() => plain.setVecVariable("nope", [0, 0, 0]), RangeError);
    assert.throws(() => plain.setDebugLogging(true, ["a\nb"]), RangeError);
    assert.throws(() => plain.setDebugLogging(true, ["a".repeat(4097)]), RangeError);
    assert.deepEqual([plain.getVecVariable("offset"), plain.getIntVariable("gear"), plain.debugCategories()], [[1, 2, 3], 3, []]);
    await assert.rejects(load({ verbose: true, file: "a".repeat(4097) }), RangeError);
}
// Row 8: ChOutputFMU::out_ref writes the members of a shared object for its first pointer only.
{
    const real = (name, value) => ({ name, type: "real", value });
    const leaf = (name, id) => ({ name, type: "shared", id, value: [real("a", 1), real("b", 2)] });
    const { values } = await fmi2ArchiveVariables(module, [leaf("one", 1), leaf("again", 1), leaf("two", 2),
        { name: "none", type: "shared", id: 0, value: [] },
        { name: "holder", type: "object", value: [real("before", 3), leaf("leaf", 1), real("after", 4)] }]);
    const names = [...values.keys()].filter(n => n !== "time");
    assert.equal(names.join("\n") + "\n", text(table.at(-1).slice(1)));
    for (const id of [-1, 0.5, 2 ** 32, undefined]) await assert.rejects(fmi2ArchiveVariables(module, [leaf("one", id)]), RangeError);
}
assert.equal(count, 192);
assert.ok(worst <= 1e-14, `${worst}`);
console.log(`fmi-winch: ${count} values, largest relative error ${worst.toExponential(1)}`);

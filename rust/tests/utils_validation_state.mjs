// Replay utils-validation-state.csv and utils-seat-plot.txt (utils::ChValidation, its data path and
// ChISO2631_Vibration_SeatCushionLogger::GeneratePlotFile) through Wasm.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createDataPaths, createSeatLogger, createValidation } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const local = name => readFile(new URL(name, import.meta.url), "utf8");
const rows = (await local("utils-validation-state.csv")).trim().split("\n").map(l => l.split(","));
const files = rows.filter(r => r[0] === "file").map(r => r[2].replaceAll(";", "\n"));
const paths = await createDataPaths(module);
const cases = [await createValidation(module), await createValidation(module)];
const state = v => [v.numColumns(), v.numRows(), v.simHeaders(), v.simData(), v.referenceHeaders(), v.referenceData(),
    v.norms("L2"), v.norms("RMS"), v.norms("INF")];
assert.deepEqual(state(cases[0]), [0, 0, [], [], [], [], [], [], []]);
assert.equal(cases[0].process(files[0], files[1]), true);
assert.equal(cases[1].process(files[0]), true);
const counts = {};
for (const [kind, first, ...r] of rows) {
    counts[kind] = (counts[kind] ?? 0) + 1;
    const v = cases[first];
    if (kind === "norm") assert.equal(v?.normTypeName?.(["L2", "RMS", "INF"][first]) ??
        cases[0].normTypeName(["L2", "RMS", "INF"][first]), r[0]);
    else if (kind === "path") {
        if (first === "1") paths.setValidationDataPath("ref");
        if (first === "2") paths.setValidationDataPath("x/y/");
        assert.equal(paths.getValidationDataPath(), r[0]);
        assert.equal(paths.getValidationDataFile("a/b.txt"), r[1]);
    } else if (kind === "empty") assert.deepEqual([first, ...r].map(Number), [0, 0, 0, 0, 0]);
    else if (kind === "size") assert.deepEqual([v.numColumns(), v.numRows()], r.map(Number));
    else if (kind === "header") assert.equal((r[0] === "0" ? v.simHeaders() : v.referenceHeaders())[r[1]], r[2]);
    else if (kind === "data") {
        assert.deepEqual((r[0] === "0" ? v.simData() : v.referenceData())[r[1]], r.slice(2).map(Number));
    }
}
assert.deepEqual(counts, { norm: 3, path: 3, empty: 1, file: 2, size: 2, header: 9, data: 9 });
assert.throws(() => paths.setValidationDataPath("a\0b"), RangeError);
assert.equal(paths.getValidationDataPath(), "x/y/");
// A rejected table keeps the earlier result.
const before = state(cases[0]);
for (const bad of [["t x\n0 a\n"], ["", null], [[[0, 1], [2]]], [files[0], "t x\n0 1\n"], [files[0], [[0, 9], [1, 1], [2, 2]]]]) {
    assert.equal(cases[0].process(...bad), false);
    assert.deepEqual(state(cases[0]), before);
}
assert.throws(() => cases[0].normTypeName("L3"), RangeError);
assert.throws(() => cases[0].norms("L3"), RangeError);
// Columns have empty headers.
assert.equal(cases[0].process([[0, 1], [3, 4]]), true);
assert.deepEqual([cases[0].simHeaders(), cases[0].norms("L2"), cases[0].referenceData()], [["", ""], [5], []]);

const plot = await createSeatLogger(module, 0.02, { plot: true });
const drive = () => {
    for (let i = 0; i < 60; i++) {
        const t = i * 0.02;
        plot.add(10, [2 * Math.sin(9 * t) - 0.2, 1.5 * Math.sin(21 * t + 0.3), 3 * Math.sin(14 * t) + 0.5 * Math.cos(37 * t)]);
    }
};
drive();
const expected = await local("utils-seat-plot.txt");
assert.equal(plot.generatePlotFile("seat rail, 50 Hz"), expected);
for (const bad of ["it's", "a\nb", "x".repeat(4097), 3]) assert.throws(() => plot.generatePlotFile(bad), RangeError);
plot.reset();
drive();
assert.equal(plot.generatePlotFile("seat rail, 50 Hz"), expected);
const plain = await createSeatLogger(module, 0.02);
assert.throws(() => plain.generatePlotFile("a"), RangeError);
// The largest plot, in one instance: 2^17 samples, then one above.
const { exports: wasm } = await WebAssembly.instantiate(module);
assert.equal(wasm.ride_plot_init(0.001), 1);
for (let i = 0; i < 1 << 17; i++) assert.equal(wasm.ride_sample(1, -1.23456 * i, -1e-7 * i, 1e5 + i), 3);
assert.equal(wasm.ride_sample(1, 0, 0, 0), 0);
wasm.mesh_reserve?.(0);
assert.ok(wasm.ride_plot() > 0);
const mebibytes = wasm.memory.buffer.byteLength / 2 ** 20;
assert.ok(mebibytes < 96, `${mebibytes} MiB`);
console.log(`utils_validation_state: ${rows.length} rows and the plot file equal to C++; largest plot ${mebibytes} MiB`);

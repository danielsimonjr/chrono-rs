// Replay of precice-adapter.csv (src/tests/rust/precice-adapter.sh) through Wasm.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { readPrecicePoints, tracePreciceAdapter } from "../web/chrono.mjs";

const wasm = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(process.argv[3] ?? new URL("precice-adapter.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 236);
const file = name => readFile(new URL(`precice/${name}`, import.meta.url), "utf8");
const [serial, implicit, multi, addedMass, yaml] = await Promise.all(
    ["serial.xml", "implicit.xml", "multi.xml", "added-mass.xml", "solid.yaml"].map(file));
const TOLERANCE = 1e-12;  // as in precice_adapter.rs
const ramp = { direction: [0, 2, 0], y0: 0.5, slope: 3 };
const fluid = { participant: "Fluid", bodies: 1, step: 1 };
const cases = [
    { xml: serial, initialData: true },
    { xml: implicit, yaml, step: 0.05, end: 0.2, iterations: 3, frame: ramp, compiledQuirks: true },
    { xml: addedMass, bodies: 2, step: 0.1, end: 0.2 },
    { xml: addedMass, ...fluid, end: 0.2, initialData: true },
    { xml: serial, ...fluid, readTime: "end" },
    { xml: multi, readTime: "end" },
    { xml: serial, participant: "Ghost" },
    { xml: serial, interfaces: false },
    { xml: addedMass, participant: "Both", interfaces: false },
    { xml: addedMass, participant: "Twice", interfaces: false },
];
// Error codes in the order of precice::Error.
const UNKNOWN = 2, MISSING = 3, ADDED_MASS = 4, READ_TIME = 5, GRAVITY = 6;
const codes = [null, null, null, null, READ_TIME, READ_TIME, UNKNOWN, MISSING, ADDED_MASS, ADDED_MASS];
// The probe writes reports 30 and 31 natively only; Wasm compares every other event.
for (const [id, options] of cases.entries()) {
    const expected = rows.filter(r => r[0] === id && r[1] !== 30 && r[1] !== 31 && r[1] !== 99);
    const { rows: trace, error } = await tracePreciceAdapter(wasm, options);
    assert.equal(error, codes[id], `case ${id}`);
    assert.equal(trace.length, expected.length, `case ${id}`);
    for (const [k, row] of trace.entries()) {
        const e = expected[k].slice(1);
        assert.equal(row.length, e.length, `case ${id}: ${row} vs ${e}`);
        row.forEach((v, j) => assert.ok(Math.abs(v - e[j]) <= TOLERANCE * Math.max(1, Math.abs(e[j])),
            `case ${id}: ${row} vs ${e}`));
    }
}
// Case 10: the C++ fails at the first step; the port rejects the solver at initialization.
const still = await tracePreciceAdapter(wasm, { xml: serial, gravity: false, frame: ramp });
assert.deepEqual(still, { rows: [], error: GRAVITY });
// Limits: 2000 passes (three sub-steps per window here) and four bodies. The largest accepted run stays far
// below 96 MiB of Wasm memory.
assert.equal((await tracePreciceAdapter(wasm, { xml: serial, end: 66, step: 0.04 })).error, null);
await assert.rejects(tracePreciceAdapter(wasm, { xml: serial, end: 67, step: 0.04 }));
await assert.rejects(tracePreciceAdapter(wasm, { xml: serial, bodies: 5 }));
await assert.rejects(tracePreciceAdapter(wasm, { xml: serial, step: 0 }));
const raw = (await WebAssembly.instantiate(wasm, {})).exports;
const text = new TextEncoder().encode([addedMass, "", "Solid"].join("\0"));
const put = () => {
    const at = raw.input_buffer(text.length) >>> 0; // may grow memory
    new Uint8Array(raw.memory.buffer, at, text.length).set(text);
};
put();
// Two windows of 1000 steps each with four bodies of added mass: 2000 passes.
assert.ok(raw.precice_trace(0.1, 0.2, 1, 0.0001, 4, 6, 0, 0, 0, 0, 0) > 0);
assert.ok(raw.memory.buffer.byteLength < 96 * 2 ** 20, `${raw.memory.buffer.byteLength}`);
put();
assert.equal(raw.precice_trace(0.1, 0.2, 1, 0.0001, 5, 6, 0, 0, 0, 0, 0), 0);
assert.equal(raw.precice_trace(0.1, 0.20001, 1, 0.0001, 4, 6, 0, 0, 0, 0, 0), 0);
// ReadPoints and SetVerticesToData (rows 13 of the generator: 2D, 3D, points.txt).
const helpers = rows.filter(r => r[0] === 13);
assert.deepEqual(await readPrecicePoints(wasm, "2\n1 2 0\n-3 4.5 0\n", { dimensions: 2 }), helpers[0].slice(2));
assert.deepEqual(await readPrecicePoints(wasm, "2\n1 2 3\n-4 5 6.5\n"), helpers[1].slice(2));
assert.deepEqual(await readPrecicePoints(wasm, await file("points.txt")), helpers[2].slice(2));
// The last line has no line end: the C++ stream throws at end of file (row 99).
const unterminated = await file("points-unterminated.txt");
assert.equal(helpers[3][1], 99);
await assert.rejects(readPrecicePoints(wasm, unterminated, { compiledQuirks: true }), RangeError);
assert.equal((await readPrecicePoints(wasm, unterminated)).length, 6);
for (const bad of ["2\n1 2 3\n7 8\n", "1\n1 nan 3\n", "1048576\n"]) await assert.rejects(readPrecicePoints(wasm, bad), RangeError);
await assert.rejects(readPrecicePoints(wasm, "0\n", { dimensions: 4 }), RangeError);
assert.deepEqual(await readPrecicePoints(wasm, "0\n"), []);
console.log(`precice-adapter: ${cases.length} cases replayed`);

// src/tests/rust/core-checkpoint.sh optionally passes fresh C++ input and a
// destination for rereading this Wasm serialization through ChCheckpointASCII.
import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { readChronoCheckpoint, writeChronoCheckpoint } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"
));
const read = text => readChronoCheckpoint(module, text);
const write = state => writeChronoCheckpoint(module, state);
const original = await readFile(process.argv[3] ?? new URL("core-checkpoint.txt", import.meta.url), "utf8");
const csv = await readFile(new URL("core-checkpoint.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
const state = await read(original);
assert.equal(rows.length, 4);
assert.equal(state.bodies.length, rows.length);
assert.equal(state.shafts.length, 2);
function close(actual, expected) {
    assert.equal(actual.length, expected.length);
    for (const [i, value] of actual.entries()) {
        assert.ok(Math.abs(value - expected[i]) < 4e-15, `${value} vs ${expected[i]}`);
    }
}
for (const [i, row] of rows.entries()) {
    const body = state.bodies[i];
    assert.equal(state.time, row[0]);
    assert.deepEqual(body.position, row.slice(1, 4));
    assert.deepEqual(body.orientation, row.slice(4, 8));
    assert.deepEqual(body.velocity, row.slice(8, 11));
    assert.deepEqual(body.orientationRate, row.slice(11, 15));
    close(body.angularVelocity, row.slice(15, 18));
    if (i < 2) assert.deepEqual(state.shafts[i], row.slice(21, 23));
}
const text = await write(state);
assert.deepEqual(await read(text), state);
if (process.argv[4]) await writeFile(process.argv[4], text);
const raw = state.bodies.map(({ angularVelocity, ...rest }) => rest);
assert.deepEqual(await read(await write({ ...state, bodies: raw })), state);
const fromSpin = state.bodies.map(({ orientationRate, ...rest }) => rest);
const regenerated = await read(await write({ time: 0, bodies: fromSpin }));
assert.deepEqual(regenerated.shafts, []);
for (const [i, body] of regenerated.bodies.entries()) {
    close(body.orientationRate, state.bodies[i].orientationRate);
    close(body.angularVelocity, state.bodies[i].angularVelocity);
}

const empty = { time: 0, bodies: [], shafts: [] };
assert.deepEqual(await read(await write(empty)), empty);
assert.deepEqual(await read("COMPONENT\r\n0\r\n1 1\r\n-1.5 2.25 \r\n1 0\r\n"),
    { ...empty, shafts: [[-1.5, 2.25]] });
for (const bad of [
    "", null, original.replace("COMPONENT", "SYSTEM"), original.replace("COMPONENT", "COMPONENT 1"),
    original.replace("30 26", "30 25"), original.replace("30 26", "30 26 1"),
    original.replace("30 26", "100001 100001"), original.replace("-0.25", "NaN"),
    original.replace("-0.25 0 0 1", "-0.25 0 0 0"), original.replace("-9.5 0 0 0 0", "-9.5 1 0 0 0"),
    original.replace("12.5 -3.75", "12.5"), original.replace("12.5", "Infinity"),
    original.trimEnd().slice(0, -3), original + "1 0\n",
]) await assert.rejects(read(bad), RangeError);
const first = state.bodies[0];
for (const bad of [
    null, {}, { ...state, version: 2 }, { ...state, time: NaN },
    { ...state, shafts: [[1, 2, 3]] }, { ...state, shafts: [[1, Infinity]] },
    ...[
        { orientation: [2, 0, 0, 0] }, { position: [1, 2] }, { velocity: [0, 0, NaN] },
        { angularVelocity: [0, 1, 0] }, { orientationRate: [1, 0, 0, 0] },
        { angularVelocity: Array(3).fill(Number.MAX_VALUE) },
        { orientationRate: undefined, angularVelocity: undefined },
    ].map(update => ({ ...state, bodies: [{ ...first, ...update }] })),
]) await assert.rejects(write(bad), RangeError);

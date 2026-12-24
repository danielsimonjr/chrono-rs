// Compare ChFunctionPositionXYZFunctions and ChFunctionRotationAxis aliases
// before and after an edit, Setup, retiming and a full C++ JSON reload.
import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { join } from "node:path";
import { loadSequenceArchive } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const [input, output] = process.argv.slice(3);
const read = name => readFile(input ? join(input, name) : new URL(name, import.meta.url), "utf8");
const json = await read("sequence-xyz.json");
const csv = await read(input ? "cpp.csv" : "sequence-xyz.csv");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 80);

const version = "_version_ChFunctionPositionXYZFunctions";
const expected = JSON.parse(json);
assert.equal(expected.positions[0][version], undefined);
// The C++ writer repeats the base tag, which is clustered away. Its reader
// still requires this missing concrete version on the first definition.
expected.positions[0][version] = 0;
let graph = await loadSequenceArchive(module, json);
assert.deepEqual(JSON.parse(graph.toJson()), expected);
const [seq, square, ramp] = [1000000002, 1000000003, 1000000004];
for (let phase = 0; phase < 5; ++phase) {
    if (phase === 1) graph.setRampSlope(ramp, -.75);
    if (phase === 2) graph.setup();
    if (phase === 3) graph.setDuration(1, .75);
    const text = graph.toJson();
    if (output && (phase === 0 || phase === 3)) {
        await writeFile(join(output, phase === 0 ? "sequence-xyz.json" : "edited.json"), text);
    }
    graph = await loadSequenceArchive(module, text);
    assert.equal(graph.toJson(), text);
    assert.deepEqual(graph.axes, [[1, 0, 0], [0, .6, -.8]]);
    assert.deepEqual(graph.functionIds, [square, ramp, square]);
    assert.deepEqual(graph.rampIds, [ramp]);
    assert.deepEqual(graph.positionIds, [[seq, ramp, square], [square, seq, ramp], [seq, ramp, square]]);
    for (const row of rows.slice(phase * 16, (phase + 1) * 16)) {
        assert.equal(row.length, 58);
        assert.equal(row[0], phase);
        const t = row[1];
        assert.deepEqual(graph.eventTimes(), row.slice(2, 6));
        const values = [...graph.sample(t), graph.weight(t)];
        const positions = graph.positions(t);
        assert.deepEqual(positions[0], positions[2]);
        for (const p of positions) values.push(...p.position, ...p.velocity, ...p.acceleration);
        for (const r of graph.rotations(t)) values.push(...r.rotation, ...r.angularVelocity, ...r.angularAcceleration);
        assert.equal(values.length, 52);
        values.forEach((v, i) => {
            const expected = row[6 + i];
            assert.ok(Math.abs(v - expected) < (i === 3 ? 1e-8 : 1e-13),
                `phase ${phase} at ${t} field ${i}: ${v} vs ${expected}`);
        });
    }
}

const before = graph.toJson();
const origin = graph.positions(0);
for (const x of [Infinity, NaN, "0", null]) assert.throws(() => graph.positions(x), RangeError);
assert.throws(() => graph.setRampSlope(seq, -1), RangeError);
assert.throws(() => graph.setDuration(1, 0), RangeError);
assert.equal(graph.toJson(), before);
assert.deepEqual(graph.positions(0), origin);
for (const change of [
    p => { p[0][version] = 1; },
    p => { p[1][version] = 0; },
    p => { delete p[0]._version_N6chrono18ChFunctionPositionE; },
    p => { p[0].py._reference_ID = square; },
    p => { p[1].py._reference_ID = ramp; },
    p => { p[2]._reference_ID = seq; },
    p => { p[1].pz._type = "ChFunctionConst"; },
    p => { p[1].extra = 1; },
    p => { p.reverse(); },
    p => { p.length = 0; },
    p => { while (p.length <= 4096) p.push(p[2]); },
]) {
    const bad = JSON.parse(json);
    change(bad.positions);
    await assert.rejects(loadSequenceArchive(module, JSON.stringify(bad)), RangeError);
}

// The rotation command can own the sequence. A position can supply an
// independent scalar law as well as refer to it on another command.
const swapped = JSON.parse(json);
const [first, second] = swapped.positions;
[first.px, swapped.commands[0].fangle] = [swapped.commands[0].fangle, first.px];
first.py = { _type: "ChFunctionRamp", _object_ID: 1000000008, m_y0: 2, m_ang_coeff: .25 };
second.pz = { _type: "ChFunctionRamp", _reference_ID: 1000000008 };
const other = await loadSequenceArchive(module, JSON.stringify(swapped));
assert.deepEqual(other.rampIds, [ramp, 1000000008]);
const rotation = other.rotations(.25);
other.setRampSlope(1000000008, -4);
assert.equal(other.positions(.25)[0].position[1], 1);
assert.equal(other.positions(.25)[1].velocity[2], -4);
assert.deepEqual(other.rotations(.25), rotation);
other.setDuration(1, .75);
assert.equal(other.end, 2.25);
const old = await loadSequenceArchive(module, await readFile(new URL("sequence-motion.json", import.meta.url), "utf8"));
assert.deepEqual(old.positionIds, []);
assert.deepEqual(old.positions(0), []);

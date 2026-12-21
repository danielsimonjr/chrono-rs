import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { loadSequenceArchive } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const json = await readFile(new URL("sequence-edit.json", import.meta.url), "utf8");
const csv = await readFile(new URL("sequence-edit.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 51);
const sequence = await loadSequenceArchive(module, json);
assert.deepEqual(sequence.functionIds, [1000000001, 1000000002, 1000000001]);
assert.deepEqual([sequence.start, sequence.end], [-.5, 2]);

for (let phase = 0; phase < 3; phase++) {
    if (phase === 1) sequence.setRampSlope(sequence.functionIds[2], 3.25);
    if (phase === 2) sequence.setup();
    const text = sequence.toJson();
    const copy = await loadSequenceArchive(module, text);
    assert.deepEqual(copy.functionIds, sequence.functionIds);
    assert.equal(copy.toJson(), text);
    for (const [stage, x, y, v, a, jerk, weight] of rows.slice(17 * phase, 17 * phase + 17)) {
        assert.equal(stage, phase);
        const actual = sequence.sample(x);
        assert.deepEqual(copy.sample(x), actual);
        assert.equal(copy.weight(x), weight);
        [y, v, a, jerk].forEach((expected, i) => {
            assert.ok(Math.abs(actual[i] - expected) < (i === 3 ? 1e-8 : 1e-13),
                `stage ${stage} at ${x}, derivative ${i}: ${actual[i]} vs ${expected}`);
        });
    }
}

const original = sequence.toJson();
for (const id of [0, -1, .5, 1000000002, 2 ** 32 + 1000000001]) {
    assert.throws(() => sequence.setRampSlope(id, 4), RangeError);
}
assert.throws(() => sequence.setRampSlope(1000000001, Infinity), RangeError);
assert.throws(() => sequence.sample(NaN), RangeError);
assert.equal(sequence.toJson(), original);
for (const edit of [
    nodes => { nodes[2].fx._reference_ID = 1000000002; },
    nodes => { nodes[0].duration = 0; },
    nodes => { nodes[1].t_start += 1; },
    nodes => { nodes[0].fx._version_ChFunctionRamp = 1; },
]) {
    const doc = JSON.parse(json);
    edit(doc.sequence.m_functions);
    await assert.rejects(loadSequenceArchive(module, JSON.stringify(doc)), RangeError);
}

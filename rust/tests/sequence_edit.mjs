import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { loadSequenceArchive } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
async function replay(file, middle, ramp) {
    const json = await readFile(new URL(file.replace(".csv", ".json"), import.meta.url), "utf8");
    const csv = await readFile(new URL(file, import.meta.url), "utf8");
    const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
    assert.equal(rows.length, 51);
    const sequence = await loadSequenceArchive(module, json);
    assert.deepEqual(sequence.functionIds, [1000000001, middle, 1000000001]);
    assert.deepEqual(sequence.rampIds, [ramp]);
    assert.deepEqual([sequence.start, sequence.end], [-.5, 2]);

    for (let phase = 0; phase < 3; phase++) {
        if (phase === 1) sequence.setRampSlope(sequence.rampIds[0], 3.25);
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

    return { json, sequence };
}

const nested = await replay("sequence-operator.csv", 1000000003, 1000000003);
// The ramp stays editable even if it appears only inside the operator.
const graph = JSON.parse(nested.json);
graph.sequence.m_functions[1].fx = { _type: "ChFunctionConst", _reference_ID: 1000000004 };
const indirect = await loadSequenceArchive(module, JSON.stringify(graph));
assert.ok(!indirect.functionIds.includes(1000000003));
assert.deepEqual(indirect.rampIds, [1000000003]);
const oldValue = indirect.sample(0)[0];
indirect.setRampSlope(indirect.rampIds[0], 1);
assert.notEqual(indirect.sample(0)[0], oldValue);

graph.sequence.m_functions[0].fx.m_second_fun = { _type: "ChFunctionOperator", _reference_ID: 1000000001 };
await assert.rejects(loadSequenceArchive(module, JSON.stringify(graph)), RangeError);
const quotient = await loadSequenceArchive(module, nested.json.replace("MUL", "DIV"));
const before = quotient.toJson();
assert.throws(() => quotient.setRampSlope(1000000003, -1.25), RangeError);
assert.equal(quotient.toJson(), before);

const { json, sequence } = await replay("sequence-edit.csv", 1000000002, 1000000001);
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

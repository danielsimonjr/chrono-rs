// Replay Chrono's front, interior and tail edits and optionally export each phase for C++.
import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { join } from "node:path";
import { loadSequenceArchive } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const json = await readFile(new URL("sequence-motion.json", import.meta.url), "utf8");
const csv = await readFile(new URL("sequence-splice.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 168);
let graph = await loadSequenceArchive(module, json);
const [square, ramp] = graph.functionIds;
for (let phase = 0; phase < 12; ++phase) {
    switch (phase) {
        case 1: graph.remove(0); break;
        case 2: case 8: case 11:
            graph = await loadSequenceArchive(module, graph.toJson());
            break;
        case 3: graph.insertShared(0, square, .25, 3); break;
        case 4: graph.insertShared(2, ramp, .75, .25, [true, true, true]); break;
        case 5: graph.remove(1); break;
        case 6: graph.insertShared(3, square, .375, 4, [true, false, true]); break;
        case 7: graph.setRampSlope(ramp, 3.25); graph.remove(3); break;
        case 9: graph.setup(); break;
        case 10: graph.remove(0); graph.remove(1); break;
    }
    const text = graph.toJson();
    if (process.argv[3]) await writeFile(join(process.argv[3], phase + ".json"), text);
    const copy = await loadSequenceArchive(module, text);
    assert.equal(copy.toJson(), text);
    assert.deepEqual(graph.rampIds, [ramp]);
    for (const row of rows.slice(14 * phase, 14 * phase + 14)) {
        assert.equal(row.length, 41);
        const [stage, t, start, n] = row;
        assert.equal(stage, phase);
        assert.equal(graph.start, start);
        const times = graph.eventTimes();
        assert.equal(times.length, n + 1);
        assert.equal(graph.end, times[n]);
        assert.equal(graph.functionIds.length, n);
        for (let i = 0; i < n; i++) {
            const j = 4 + 3 * i;
            assert.equal(graph.functionIds[i], row[j] ? square : ramp);
            assert.deepEqual(times.slice(i, i + 2), row.slice(j + 1, j + 3));
        }
        assert.deepEqual(graph.rotations(t), copy.rotations(t));
        const actual = [...graph.sample(t), graph.weight(t)];
        for (const command of graph.rotations(t)) {
            actual.push(...command.rotation, ...command.angularVelocity, ...command.angularAcceleration);
        }
        assert.equal(actual.length, 25);
        actual.forEach((value, i) => {
            const expected = row[i + 16];
            assert.ok(Math.abs(value - expected) < (i === 3 ? 1e-8 : 1e-13),
                `phase ${phase} at ${t}, field ${i}: ${value} vs ${expected}`);
        });
    }
}

// Only the ramp remains reachable. Invalid edits must preserve the saved gap.
const before = graph.toJson();
for (const i of [-1, .5, "0", 2, 2 ** 32]) {
    assert.throws(() => graph.insertShared(i, ramp, 1), RangeError);
    assert.throws(() => graph.remove(i), RangeError);
}
assert.throws(() => graph.remove(0), RangeError);
for (const id of [0, square, ramp + 2 ** 32, "1", -1]) {
    assert.throws(() => graph.insertShared(0, id, .5), RangeError);
}
for (const args of [[0], [-1], [NaN], [Infinity], [Number.MAX_VALUE], [.5, NaN],
    [.5, 1, null], [.5, 1, [true]], [.5, 1, [true, false, 1]], [.5, 1, Array(3)]]) {
    assert.throws(() => graph.insertShared(0, ramp, ...args), RangeError);
}
assert.equal(graph.toJson(), before);
graph.insertShared(1, ramp, .5);
graph.setDuration(1, .25);
assert.deepEqual(graph.eventTimes(), [-.5, .25, .5]);
// An edit can also fail during Setup, after moving the first definition.
const singular = await loadSequenceArchive(module, json.replace("MUL", "DIV"));
const saved = singular.toJson();
assert.throws(() => singular.insertShared(0, square, .625), RangeError);
assert.equal(singular.toJson(), saved);
assert.deepEqual(singular.functionIds, [square, ramp, square]);
assert.deepEqual(singular.eventTimes(), [-.5, .5, 1, 2]);

const operator = await loadSequenceArchive(module,
    await readFile(new URL("sequence-operator.json", import.meta.url), "utf8"));
// Inserting a nested operator ahead of its parent migrates the class version.
operator.insertShared(0, 1000000002, .25);
const nodes = JSON.parse(operator.toJson()).sequence.m_functions;
assert.equal(nodes[0].fx._version_ChFunctionOperator, 0);
assert.equal(nodes[1].fx._version_ChFunctionOperator, undefined);
assert.equal(nodes[1].fx.m_first_fun._reference_ID, 1000000002);
operator.remove(0);
operator.remove(0);
operator.remove(1);
operator.setup();
assert.equal(operator.end, 0);
assert.deepEqual(operator.eventTimes(), [-.5, 0]);

console.log("Shared sequence insertion and removal passed (12 phases, 168 C++ samples)");

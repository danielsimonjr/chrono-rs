import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { loadSequenceArchive } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const json = await readFile(new URL("sequence-motion.json", import.meta.url), "utf8");
const csv = await readFile(new URL("sequence-motion.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 64);

let graph = await loadSequenceArchive(module, json);
for (let phase = 0; phase < 4; phase++) {
    if (phase === 1) graph.setRampSlope(graph.rampIds[0], 3.25);
    if (phase === 2) graph.setDuration(1, .75);
    if (phase === 3) {
        const text = graph.toJson();
        graph = await loadSequenceArchive(module, text);
        assert.equal(graph.toJson(), text);
    }
    assert.deepEqual(graph.axes, [[0, 0, 1], [.6, -.8, 0]]);
    assert.deepEqual(graph.functionIds, [1000000003, 1000000004, 1000000003]);
    assert.deepEqual(graph.rampIds, [1000000004]);
    for (const row of rows.slice(16 * phase, 16 * phase + 16)) {
        assert.equal(row.length, 31);
        const [stage, t, start, , , end] = row;
        assert.equal(stage, phase);
        assert.deepEqual(graph.eventTimes(), row.slice(2, 6));
        assert.equal(graph.start, start);
        assert.equal(graph.end, end);
        const actual = [...graph.sample(t), graph.weight(t)];
        for (const command of graph.rotations(t)) {
            actual.push(...command.rotation, ...command.angularVelocity, ...command.angularAcceleration);
        }
        assert.equal(actual.length, row.length - 6);
        actual.forEach((v, i) => {
            const expected = row[6 + i];
            assert.ok(Math.abs(v - expected) < (i === 3 ? 1e-8 : 1e-13),
                `phase ${phase} at ${t}, field ${i}: ${v} vs ${expected}`);
        });
    }
}

const before = graph.toJson();
for (const i of [-1, 1.5, 3, "0", 2 ** 32]) assert.throws(() => graph.setDuration(i, .5), RangeError);
for (const d of [0, -1, NaN, Infinity, Number.MIN_VALUE, Number.MAX_VALUE, ".5"]) {
    assert.throws(() => graph.setDuration(1, d), RangeError);
}
assert.throws(() => graph.rotations(NaN), RangeError);
assert.equal(graph.toJson(), before);
for (const change of [
    commands => { commands[1].fangle._reference_ID = 1000000004; },
    commands => { commands[1].fangle._type = "ChFunctionRamp"; },
    commands => { commands[1].axis.z = 1; },
    commands => { commands[0].axis.extra = 1; },
    commands => { commands.reverse(); },
    commands => { commands.length = 0; },
]) {
    const doc = JSON.parse(json);
    change(doc.commands);
    await assert.rejects(loadSequenceArchive(module, JSON.stringify(doc)), RangeError);
}
const standalone = await loadSequenceArchive(module, await readFile(new URL("sequence-edit.json", import.meta.url), "utf8"));
assert.deepEqual(standalone.axes, []);
assert.deepEqual(standalone.rotations(0), []);
standalone.setDuration(0, .25);
assert.deepEqual(standalone.eventTimes(), [-.5, -.25, .25, 1.25]);
assert.equal(graph.toJson(), before);
console.log("Shared sequence motion replay passed (64 samples, two commands)");

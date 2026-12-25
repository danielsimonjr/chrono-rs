// Replay the C++ histories from src/tests/rust/core-setpoint.sh.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSetpoint } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"
));
const csv = await readFile(new URL("core-setpoint.csv", import.meta.url), "utf8");
const histories = await Promise.all(["scalar", "position", "rotation"].map(
    kind => createSetpoint(module, kind)
));
// The table holds the compiled GetPos, without the factor one half.
histories[1].setCompiledQuirks(true);
const modes = ["zero", "first", "second", "override"];
const counts = [0, 0, 0];
for (const [line, text] of csv.trim().split("\n").entries()) {
    const row = text.split(",").map(Number);
    assert.equal(row.length, 25);
    const [kind, op, s, t, mode] = row;
    const history = histories[kind];
    const value = kind === 0 ? row[5] : row.slice(5, kind === 1 ? 8 : 9);
    const velocity = kind === 0 ? row[9] : row.slice(9, 12);
    const acceleration = kind === 0 ? row[12] : row.slice(12, 15);
    counts[kind]++;
    switch (op) {
        case 0: break;
        case 1: history.set(value, s); break;
        case 2: history.setWithDerivatives(value, velocity, acceleration); break;
        case 3: history.reset(s); break;
        case 4: history.setMode(modes[s]); break;
        case 5: history.update(s, x => (x - 0.25) * x + 0.125); break;
        default: assert.fail("Unknown operation");
    }
    assert.equal(history.mode(), modes[mode]);
    const sample = history.sample(t);
    for (const [key, offset, width] of [
        ["value", 15, kind === 2 ? 4 : 3], ["velocity", 19, 3], ["acceleration", 22, 3],
    ]) {
        const actual = kind === 0 ? [sample[key]] : sample[key];
        assert.equal(actual.length, kind === 0 ? 1 : width);
        for (const [i, x] of actual.entries()) {
            const expected = row[offset + i];
            assert.ok(Math.abs(x - expected) < 2e-13, `row ${line + 1} ${key}: ${x} vs ${expected}`);
        }
    }
}
assert.deepEqual(counts, [13, 29, 28]);
const [scalar, position, rotation] = histories;
assert.equal(rotation.sample(0.5).velocity[0], 8e-18);
await assert.rejects(createSetpoint(module, "unknown"), RangeError);
for (const history of histories) {
    assert.throws(() => history.setMode("quadratic"), RangeError);
    assert.throws(() => history.reset(Infinity), RangeError);
    assert.throws(() => history.sample(NaN), RangeError);
}
const other = await createSetpoint(module);
assert.deepEqual(other.sample(0), { value: 0, velocity: 0, acceleration: 0 });
assert.equal(scalar.sample(0).value, 2);
other.set(0.5, 1);
// ChFunctionSetpoint::Update(x) is empty: another argument changes nothing.
const held = other.sample(1);
assert.deepEqual(other.sample(7), held);
assert.deepEqual(other.sample(1), held);
assert.throws(() => other.update(NaN, () => assert.fail()), RangeError);
assert.throws(() => other.update(2, () => Infinity), RangeError);
assert.throws(() => other.setMode("first"), RangeError);
assert.throws(() => other.set(Number.MAX_VALUE, 1.5), RangeError);
other.set(2, 2);
assert.deepEqual(other.sample(3), { value: 2, velocity: 1.5, acceleration: 1 });
position.reset();
position.setMode("second");
position.set([1, 0, 0], 1);
assert.throws(() => position.set([0, 1], 3), RangeError);
assert.throws(() => position.set([Number.MAX_VALUE, 0, 0], 1.5), RangeError);
assert.throws(() => position.sample(Number.MAX_VALUE), RangeError);
position.set(new Float64Array([0, 1, 0]), 1);
assert.deepEqual(position.sample(2).value, [0, 3, 0]);
position.setCompiledQuirks(false);
assert.deepEqual(position.sample(2).value, [0, 2.5, 0]);
assert.throws(() => position.setCompiledQuirks(1), RangeError);
rotation.reset();
rotation.set([0, 1, 0, 0], 0);
assert.throws(() => rotation.setMode("second"), RangeError);
assert.throws(() => rotation.set([1, 1, 0, 0], 1), RangeError);
assert.throws(() => rotation.set([1, 0, 0, 0], Number.MIN_VALUE), RangeError);
rotation.set([1, 0, 0, 0], 1);
assert.equal(rotation.sample(1).velocity[0], -Math.PI);

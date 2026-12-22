import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("system-state.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 28);
function near(actual, expected) {
    assert.equal(actual.length, expected.length);
    actual.forEach((v, i) => assert.ok(Math.abs(v - expected[i]) < 3e-14, v + " vs " + expected[i]));
}
const sys = await createSystem(module);
function setup(limited) {
    sys.reset();
    sys.addBody();
    sys.addBody({ fixed: true, position: [2, 4, 8] });
    sys.addBody();
    if (limited) sys.setSpeedLimits(2, { linear: 0.75, angular: 1.25 });
}
for (const row of rows) {
    assert.equal(row.length, 98);
    const [model, stage, mode, time] = row;
    if (!stage) setup(model % 2 === 1);
    if (stage % 2) sys.stateScatterPacked(row.slice(4, 30), time);
    else sys.stateScatter(row.slice(4, 18), row.slice(18, 30), time);
    if (mode === 1) sys.stateScatterAcceleration(row.slice(30, 42));
    if (mode === 2) sys.stateScatterDerivative(Array(12).fill(-32).concat(row.slice(30, 42)));
    const state = sys.stateGather();
    const packed = sys.stateGatherPacked();
    assert.equal(state.time, time);
    assert.equal(packed.time, time);
    assert.equal(sys.time, time);
    near(state.x, row.slice(42, 56));
    near(state.v, row.slice(56, 68));
    near(packed.y, row.slice(42, 68));
    near(sys.stateGatherAcceleration(), row.slice(68, 80));
    near(sys.state(1).position, [2, 4, 8]);
    for (let i = 0; i < 3; ++i) {
        const start = 80 + 6 * i;
        near(sys.state(i).angularVelocity, row.slice(start, start + 3));
        near(sys.angularAcceleration(i), row.slice(start + 3, start + 6));
    }
    const checkpoint = sys.checkpoint();
    assert.ok(Buffer.from(checkpoint).includes("QD02"));
    sys.restore(checkpoint);
    assert.deepEqual(sys.checkpoint(), checkpoint);
}

setup(false);
const original = sys.stateGather();
const dx = new Float64Array(12);
dx[0] = 0.25;
dx[8] = -0.375;
dx[10] = 1.1;
const x = sys.stateIncrement(original.x, dx);
assert.deepEqual(sys.stateGather(), original);
sys.stateScatter(x, original.v, 0.125);
const before = sys.checkpoint();
const invalid = x.slice();
invalid[0] = 1;
invalid.fill(0, 10);
const a = new Float64Array(12).fill(1);
a[9] = NaN;
for (const attempt of [
    () => sys.stateScatter(invalid, original.v, 2),
    () => sys.stateScatter(x, original.v, -1),
    () => sys.stateScatter(x, original.v.slice(1), 2),
    () => sys.stateScatterPacked(original.x, 2),
    () => sys.stateScatterAcceleration(a),
    () => sys.stateScatterDerivative(new Float64Array(23)),
    () => sys.stateIncrement(original.x, original.x),
]) {
    assert.throws(attempt, RangeError);
    assert.deepEqual(sys.checkpoint(), before);
}
sys.step(0.01);
assert.ok(!Buffer.from(sys.checkpoint()).includes("QD02"));
for (const id of [0, 2]) sys.setFixed(id, true);
sys.stateScatter([], [], 0);
near(sys.stateGatherPacked().y, []);
near(sys.stateGatherAcceleration(), []);
near(sys.stateIncrement([], []), []);

import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createStateLayout } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("core-state.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 18);
function near(actual, expected) {
    assert.equal(actual.length, expected.length);
    actual.forEach((v, i) => assert.ok(Math.abs(v - expected[i]) < 2e-14, v + " vs " + expected[i]));
}
const create = (velocitySize, bodyOffsets) => createStateLayout(module, { velocitySize, bodyOffsets });
const layouts = await Promise.all([create(2), create(8, [0]), create(14, new Uint32Array([0, 6]))]);
for (const row of rows) {
    const [bodies, nv] = row.splice(0, 2);
    const layout = layouts[bodies];
    const nx = layout.positionSize;
    assert.equal(nx, nv + bodies);
    assert.equal(layout.velocitySize, nv);
    const take = n => row.splice(0, n);
    const x = take(nx), v = take(nv), dy = take(2 * nv);
    const dx = dy.slice(0, nv);
    const plus = take(nx), minus = take(nx), packed = take(nx + nv), recovered = take(nv);
    const state = layout.setup();
    const tangent = layout.setupPacked();
    assert.equal(state.x.values.length, nx);
    assert.equal(state.v.values.length, nv);
    assert.equal(state.a.values.length, nv);
    assert.equal(tangent.y.values.length, nx + nv);
    assert.equal(tangent.dy.values.length, 2 * nv);
    state.x.assign(x);
    const delta = layout.delta(dx);
    const y = layout.pack(x, v);
    const unpacked = layout.split(y);
    near(unpacked.x, x);
    near(unpacked.v, v);
    near(state.x.increment(delta).values, plus);
    near(state.x.decrement(delta).values, minus);
    near(delta.plusState(state.x).values, plus);
    near(delta.minusState(state.x).values, minus);
    const copy = state.x.clone();
    copy.incrementAssign(delta);
    near(copy.values, plus);
    copy.assign(x);
    copy.decrementAssign(delta);
    near(copy.values, minus);
    near(state.x.values, x);
    near(layout.increment(y, dy), packed);
    near(layout.getIncrement(plus, x), recovered);
    near(layout.getIncrement(packed, y), dy);
    function raw(build, input) {
        const value = build();
        assert.equal(value.values.length, 1);
        value.setZero(nx + 1, layout);
        near(value.values, Array(nx + 1).fill(0));
        value.assign(input);
        const rhs = Array(input.length).fill(0.375);
        const scaled = value.scaled(-1.25);
        for (const result of [value.plusVector(rhs), value.minusVector(rhs), value.negated(), scaled]) {
            near(result.values, take(input.length));
            assert.equal(result.integrable, layout);
        }
        return scaled.values;
    }
    raw(layout.state, x);
    const scaled = raw(layout.delta, dx);
    delta.scaleAssign(-1.25);
    near(delta.values, scaled);
    assert.equal(row.length, 0);
}
const mixed = await create(15, [1, 8]);
const state = layouts[0].state();
state.setZero(17, mixed);
const x = state.values;
x[4] = x[12] = 1;
state.assign(x);
const inc = Array.from({ length: 15 }, (_, i) => i * 0.03);
const next = state.increment(mixed.delta(inc)).values;
near(mixed.getIncrement(next, x), inc);
near([next[0], next[8], next[16]], [0, inc[7], inc[14]]);
const empty = await create(0);
near(empty.increment([], []), []);
for (const invalid of [[1, 6], [8, 0], [10], [-1], [0.5], [NaN]]) {
    await assert.rejects(create(15, invalid), RangeError);
}
for (const size of [-1, 2.5, 2 ** 40, NaN]) await assert.rejects(create(size), RangeError);
const big = mixed.delta(Array(15).fill(Number.MAX_VALUE));
for (const attempt of [
    () => mixed.pack(x, []), () => mixed.split(x), () => mixed.increment(x, inc.slice(1)),
    () => mixed.getIncrement(x, []), () => state.setZero(2 ** 40), () => state.assign([NaN]),
    () => state.assign(new Array(2)), () => state.decrementAssign(mixed.delta()),
    () => state.incrementAssign(mixed.state(inc)), () => state.plusVector([1]),
    () => big.scaleAssign(2), () => big.scaleAssign(), () => state.incrementAssign(big),
]) {
    assert.throws(attempt, RangeError);
}
near(state.values, x);
near(big.values, Array(15).fill(Number.MAX_VALUE));
assert.equal(state.integrable, mixed);

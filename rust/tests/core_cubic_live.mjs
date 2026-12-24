// Live endpoint sequence from src/tests/rust/core-cubic-live.sh.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createCubicSpline } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(process.argv[3] ?? new URL("core-cubic-live.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(s => s.split(",").map(Number));
let index = 0;
for (const [t, y] of [
    [[-1, 2], [3, -1]],
    [[-2, -0.75, 0, 0.25, 1.375, 2.5], [1, -3, 0.125, 4, -1, 2]],
]) {
    const spline = await createCubicSpline(module, t, y);
    y.fill(0); // Wasm retains the original samples.
    for (let phase = 0; phase <= 10; ++phase) {
        const [, , side, kind, value] = rows[index];
        const condition = { type: ["default", "first", "second"][kind], value };
        if (side === 0) spline.setLeftBC(condition);
        else if (side === 1) spline.setRightBC(condition);
        else assert.equal(phase, 0);
        for (let query = 0; query < 6; ++query) {
            const row = rows[index++];
            assert.deepEqual(row.slice(0, 2), [t.length, phase]);
            const s = spline.evaluate(row[5]);
            [s.value, s.first, s.second].forEach((v, j) => {
                assert.ok(Math.abs(v - row[6+j]) < 1e-12, `row ${index} component ${j}`);
            });
        }
    }
}
assert.equal(index, rows.length);

const independent = await createCubicSpline(module, [0, 0.5, 2], [0, 0.125, 8], { independent: true });
independent.setRightBC({ type: "second", value: 12 });
independent.setLeftBC({ type: "default", value: 7 });
assert.ok(Math.abs(independent.evaluate(2).second - 12) < 1e-13);
independent.setLeftBC({ type: "second", value: 0 });
assert.deepEqual(independent.evaluate(1), { value: 1, first: 3, second: 6 });

const live = await createCubicSpline(module, [0, 4], [1, 4]);
live.setLeftBC({ type: "default", value: 2 });
const saved = live.evaluate(1);
for (const invalid of [null, "first", { type: "default", value: NaN }, { type: "first", value: Infinity },
    { type: "second", value: 0, typo: 1 }]) {
    assert.throws(() => live.setLeftBC(invalid), RangeError);
}
assert.throws(() => live.setRightBC({ type: "first", value: Number.MAX_VALUE }), RangeError);
assert.throws(() => live.setLeftBC({ type: "second", value: Number.MAX_VALUE }), RangeError);
assert.deepEqual(live.evaluate(1), saved);
live.setRightBC({ type: "second", value: -10 });
assert.equal(live.evaluate(4).second, 2);
live.setLeftBC();
assert.equal(live.evaluate(4).second, 0);

import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createFunctionOperator } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const make = (...args) => createFunctionOperator(module, ...args);
const first = t => t * t - 0.25, second = t => 0.5 * t + 1.25;
const operators = [];
for (const kind of ["add", "sub", "mul", "div", "pow", "max", "min", "modulo", "abs", "compose"]) {
    operators.push(await make(kind, first, kind === "pow" ? () => 2 : second));
}
operators.push(await make("mirror", first, undefined, { axis: 0.5 }));
operators.push(await make("repeat", first, undefined, { start: -0.25, width: 1.5, shift: 0.25 }));
operators.push(await make("derivative", first));
const csv = await readFile(new URL("core-operator.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n");
assert.equal(rows.length, 104);
for (const row of rows) {
    const [code, x, ...expected] = row.split(",").map(Number);
    const result = operators[code].sample(x);
    assert.equal(result.length, 4);
    expected.forEach((v, i) => assert.ok(Math.abs(result[i] - v) <= 1e-12 * Math.max(1, Math.abs(v)), row));
}
const slope = await make("derivative", t => 3 * t + 1, undefined, { derivative: () => 3 });
assert.deepEqual(slope.sample(1), [3, 0, 0, 0]);
assert.equal((await make("compose", operators[0], slope))(4), first(3) + second(3));
await assert.rejects(make("repeat", first, undefined, { width: 0 }));
await assert.rejects(make("add", first));
await assert.rejects(make("missing", first, second));
assert.throws(() => operators[3](-2.5));
assert.throws(() => operators[0](NaN));
const invalid = await make("abs", () => Infinity);
assert.throws(() => invalid(0));

import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createBSplineBasis } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("core-basis.csv", import.meta.url), "utf8");
const lines = csv.trim().split("\n");
assert.equal(lines.length, 31);
for (const line of lines) {
    const [degree, count, u, first, ...values] = line.split(",").map(Number);
    const knots = values.splice(0, count + degree + 1);
    const basis = await createBSplineBasis(source, { degree, count, knots });
    const output = basis.evaluate(u, degree);
    assert.equal(output.first, first);
    assert.equal(output.rows.length, degree + 1);
    const weights = output.rows.flat();
    assert.equal(weights.length, values.length);
    assert.ok(weights.every((x, i) => x === values[i]), line);
    assert.deepEqual(basis.evaluate(u).rows, [output.rows[0]]);
}

const linear = await createBSplineBasis(source, { degree: 1, count: 2 });
const custom = await createBSplineBasis(source, { degree: 1, count: 2, knots: new Float64Array([0, 0, 2, 2]) });
assert.deepEqual(custom.evaluate(1), { first: 0, rows: [[0.5, 0.5]] });
assert.deepEqual(linear.evaluate(0.25, 3).rows, [[0.75, 0.25], [-1, 1], [0, 0], [0, 0]]);
for (const invalid of [
    { degree: -1, count: 2 }, { degree: 1.5, count: 3 }, { degree: 1, count: 1 },
    { degree: 1, count: 2 ** 32 + 2 }, { degree: 1, count: 2, knots: [] },
    { degree: 1, count: 2, knots: [0, 1, 0, 2] }, { degree: 1, count: 2, knots: [0, 0, 1, NaN] },
]) await assert.rejects(createBSplineBasis(source, invalid), RangeError);
for (const args of [[NaN], [Infinity], [0, -1], [0, 1.5], [0, 1025], [0, 2 ** 32]])
    assert.throws(() => linear.evaluate(...args), RangeError);

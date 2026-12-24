import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createBasis } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("core-basis3.csv", import.meta.url), "utf8");
const probe = [0.25, -2, 1.5];
function near(actual, expected) {
    assert.equal(actual.length, expected.length);
    actual.forEach((v, i) => assert.ok(Math.abs(v - expected[i]) < 1e-13, `${v} vs ${expected[i]}`));
}
let rejected = 0;
const rows = csv.trim().split("\n");
assert.equal(rows.length, 57);
for (const line of rows) {
    const r = line.split(",").map(Number);
    assert.equal(r.length, 28);
    const options = {
        axis: ["x", "y", "z"][r[0]],
        direction: r.slice(2, 5),
        suggestion: r[1] ? undefined : r.slice(5, 8),
    };
    if (!r[27]) {
        // Chrono returns a nonorthogonal matrix after severe cancellation.
        await assert.rejects(createBasis(module, options), RangeError);
        rejected++;
        continue;
    }
    const basis = await createBasis(module, options);
    near(basis.axes.flat(), r.slice(8, 17));
    near(basis.quaternion, r.slice(17, 21));
    near(basis.transform(probe), r.slice(21, 24));
    near(basis.inverseTransform(probe), r.slice(24, 27));
    near(basis.inverseTransform(basis.transform(probe)), probe);
}
assert.equal(rejected, 3);
const options = { axis: "x", direction: [1, 0, 0] };
for (const change of [
    { axis: "w" }, { direction: [] }, { direction: [NaN, 0, 1] },
    { suggestion: [0, Infinity, 0] }, { direction: [Number.MAX_VALUE, 0, 0] },
]) {
    await assert.rejects(createBasis(module, { ...options, ...change }), RangeError);
}
const basis = await createBasis(module, options);
assert.throws(() => basis.transform([1]), RangeError);
assert.throws(() => basis.inverseTransform([1, 2, NaN]), RangeError);
near(basis.transform(probe), probe);
console.log("54 Chrono direction bases matched, 3 nonorthogonal matrices rejected");

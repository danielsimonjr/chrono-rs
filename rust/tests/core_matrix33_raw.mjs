// ChMatrix33 coefficient operations on general finite inputs.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMbdMatrices, symmetricEigen } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const m = await createMbdMatrices(module);
async function fixture(file) {
    const csv = await readFile(new URL(file, import.meta.url), "utf8");
    return csv.trim().split("\n").map(line => line.split(",").map(Number));
}
function matrix(row, start) {
    return [start, start + 3, start + 6].map(i => row.slice(i, i + 3));
}
function near(actual, expected) {
    assert.equal(actual.length, expected.length);
    actual.forEach((x, i) => assert.ok(Math.abs(x - expected[i]) < 1e-13,
        "output " + i + " = " + x + " vs " + expected[i]));
}

const rows = await fixture("core-matrix33-raw.csv");
assert.equal(rows.length, 9);
for (const r of rows) {
    assert.equal(r.length, 68);
    const input = matrix(r, 8);
    near(m.fromRawQuaternion(Float64Array.from(r.slice(4, 8))).flat(), r.slice(17, 26));
    near(m.fromRawAngleAxis(r[0], r.slice(1, 4)).flat(), r.slice(26, 35));
    near(m.rawQuaternion(input), r.slice(35, 39));
    for (const [i, operation] of [[39, () => m.rawRodrigues(input)], [43, () => m.rawAngles("ZXZ", input)]]) {
        if (r[i]) near(operation(), r.slice(i + 1, i + 4));
        else assert.throws(operation, RangeError);
    }
    for (const [i, name] of [[47, "ZXY"], [50, "ZYX"], [53, "XYZ"]]) {
        near(m.rawAngles(name, input), r.slice(i, i + 3));
    }
    const { values, vectors } = m.selfAdjointEigen(input);
    near(values, r.slice(56, 59));
    // Compare reconstructed tensors to account for sign and repeated moments.
    const tensor = q => m.multiply(m.multiply(q, m.diagonal(values)), m.transpose(q)).flat();
    near(m.multiply(m.transpose(vectors), vectors).flat(), m.scale(1).flat());
    near(tensor(vectors), tensor(matrix(r, 59)));
}
const basis = await fixture("core-basis3.csv");
assert.equal(basis.length, 57);
for (const r of basis) {
    const raw = m.fromRawAxis("xyz"[r[0]], r.slice(2, 5), r[1] ? undefined : r.slice(5, 8));
    near(m.transpose(raw).flat(), r.slice(8, 17));
    near(m.rawQuaternion(raw), r.slice(17, 21));
    const probe = [.25, -2, 1.5];
    near(m.multiply(raw, probe), r.slice(21, 24));
    near(m.multiply(m.transpose(raw), probe), r.slice(24, 27));
}

const lower = [[1, 2, 3], [0, -1, 8], [0, 0, 5]];
assert.deepEqual(m.selfAdjointEigen(lower).values, [-1, 1, 5]);
await assert.rejects(symmetricEigen(module, lower), RangeError);
for (const invalid of [
    () => m.fromRawAngleAxis(1, [0, 0, NaN]),
    () => m.fromRawQuaternion([Number.MAX_VALUE, 0, 0, 0]),
    () => m.fromRawAxis("q", [1, 2, 3]),
    () => m.fromRawAxis("x", [1, 2, 3], []),
    () => m.rawAngles("ABC", lower), () => m.quaternion(lower),
    () => m.rawQuaternion([[1, 2], [3, 4]]),
    () => m.selfAdjointEigen([[1, Infinity, 3], ...lower.slice(1)]),
]) assert.throws(invalid, RangeError);

const { exports: wasm } = await WebAssembly.instantiate(module);
const start = wasm.mesh_values(9);
new Float64Array(wasm.memory.buffer, start, 9).set(lower.flat());
for (const mode of [40, 41, 42, 43, 44, 46, 52, 56]) {
    assert.equal(wasm.mbd_operator(mode), 0);
    assert.deepEqual(Array.from(new Float64Array(wasm.memory.buffer, start, 9)), lower.flat());
}
assert.equal(wasm.mbd_operator(45), 12);

import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createTensorTools } from "../web/chrono.mjs";

const api = await createTensorTools(await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("core-tensor.csv", import.meta.url), "utf8");
const rotation = [[0.36, -0.8, 0.48], [0.48, 0.6, 0.64], [-0.8, 0, 0.6]];
const strain = [0.125, -0.25, 0.0625, 0.5, -0.75, 0.25];
const rows = csv.trim().split("\n");
assert.equal(rows.length, 8);
for (const line of rows) {
    const row = line.split(",").map(Number);
    const s = row.slice(0, 6);
    const t = api.analyze(s);
    assert.deepEqual(api.analyze(t.engineering, true), t);
    assert.deepEqual(api.fromMatrix(t.matrix), s);
    assert.deepEqual(api.fromMatrix(t.matrix, true), t.engineering);
    const actual = [...t.voigt, ...t.matrix.flat(), ...t.engineering, ...t.deviator,
        ...t.invariants, ...t.deviatoricInvariants, t.vonMises, t.mean, t.octahedralShear,
        ...t.principal, ...api.rotate(s, rotation), ...api.rotate(t.engineering, rotation, true),
        api.work(s, strain)];
    assert.equal(row.length, 52);
    assert.equal(actual.length, row.length);
    actual.forEach((x, i) => assert.ok(Math.abs(x - row[i]) < 1e-12, `column ${i} ${x} vs ${row[i]}`));
    t.matrix.forEach((r, i) => t.principal.forEach((lambda, j) => {
        const x = r.reduce((sum, a, k) => sum + a * t.directions[k][j], 0);
        assert.ok(Math.abs(x - lambda * t.directions[i][j]) < 1e-12);
    }));
}
assert.throws(() => api.analyze([1, 2, 3]), RangeError);
assert.throws(() => api.analyze([...strain.slice(0, 5), NaN]), RangeError);
assert.throws(() => api.fromMatrix(rotation), RangeError);
assert.throws(() => api.rotate(strain, [...rotation].reverse()), RangeError);
assert.throws(() => api.work(strain, []), RangeError);

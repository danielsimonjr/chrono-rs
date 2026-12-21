// Replay src/tests/rust/core-tensor-ops.sh for stress and both strain conventions.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createTensorTools } from "../web/chrono.mjs";

const tools = await createTensorTools(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(process.argv[3] ?? new URL("core-tensor-ops.csv", import.meta.url), "utf8");
const rotation = [[0.36, -0.8, 0.48], [0.48, 0.6, 0.64], [-0.8, 0, 0.6]];
const rows = csv.trim().split("\n").map(s => s.split(",").map(Number));
assert.equal(rows.length, 36);
function close(actual, expected) {
    assert.equal(actual.length, expected.length);
    actual.forEach((a, i) => assert.ok(Math.abs(a - expected[i]) < 1e-12, `${a} vs ${expected[i]}`));
}
let undefinedRoots = 0;
for (const [index, r] of rows.entries()) {
    assert.equal(r.length, 62);
    assert.deepEqual(r.slice(0, 2), [Math.floor(index / 12), index % 12]);
    const [kind, , row, column, replacement] = r;
    const eng = kind === 2;
    const initial = new Float64Array(r.slice(5, 11));
    const edited = tools.withComponent(initial, row, column, replacement, eng);
    assert.deepEqual(Array.from(initial), r.slice(5, 11));
    assert.deepEqual(edited, r.slice(11, 17));
    const t = tools.analyze(edited, eng);
    assert.deepEqual(t.voigt, r.slice(17, 23));
    for (const [k, [i,j]] of [[0,0], [1,1], [2,2], [1,2], [0,2], [0,1]].entries()) {
        assert.equal(tools.component(edited, i, j, eng), r[17+k]);
        assert.equal(tools.component(edited, j, i, eng), r[17+k]);
    }
    const upper = t.matrix.map(row => row.slice());
    upper[1][0] = 77;
    upper[2][0] = -12;
    upper[2][1] = 88;
    assert.deepEqual(tools.fromUpperTriangle(upper, eng), edited);
    assert.throws(() => tools.fromMatrix(upper, eng), RangeError);
    close([...tools.deviator(edited, eng), t.trace, t.octahedralNormal, t.octahedralShear, t.vonMises,
        ...t.invariants, ...t.deviatoricInvariants], r.slice(23, 39));
    const principal = tools.principalValues(edited, eng);
    assert.deepEqual(principal, [t.principal[2], t.principal[0], t.principal[1]]);
    if (r[39]) close(principal, r.slice(40, 43));
    else {
        // C++ closed-form divisions are undefined for hydrostatic tensors.
        ++undefinedRoots;
        assert.ok(r[1] < 2);
        assert.deepEqual(principal, [r[17], r[17], r[17]]);
    }
    close(t.principal, r.slice(43, 46));
    // Compare subspace projectors to allow arbitrary vector signs and
    // different orthonormal bases within a repeated eigenspace.
    for (let axis = 0; axis < 3; ++axis) {
        for (let i = 0; i < 3; ++i) {
            for (let j = 0; j < 3; ++j) {
                let actual = 0, expected = 0;
                for (let k = 0; k < 3; ++k) {
                    if (Math.abs(r[43+k] - r[43+axis]) < 1e-12) {
                        actual += t.directions[i][k] * t.directions[j][k];
                        expected += r[46+3*i+k] * r[46+3*j+k];
                    }
                }
                close([actual], [expected]);
            }
        }
    }
    const rotated = tools.rotate(edited, rotation, eng);
    close(rotated, r.slice(55, 61));
    const u = tools.analyze(rotated, eng);
    close([tools.work(t.voigt, t.engineering), tools.work(u.voigt, u.engineering)], [r[61], r[61]]);
}
assert.equal(undefinedRoots, 6);
assert.deepEqual(tools.principalValues([1e300, -1e300, 0, 0, 0, 0]), [1e300, -1e300, 0]);
const zero = Array(6).fill(0);
for (const index of [-1, 3, 1.1, Infinity, NaN, 2**32 + 1, "0"]) {
    assert.throws(() => tools.component(zero, index, 0), RangeError);
    assert.throws(() => tools.withComponent(zero, 0, index, 1), RangeError);
}
assert.throws(() => tools.withComponent(zero, 0, 1, Number.MAX_VALUE, true), RangeError);
assert.throws(() => tools.fromUpperTriangle([[0], [1], [2]]), RangeError);
assert.throws(() => tools.principalValues(zero, 1), RangeError);
assert.throws(() => tools.deviator([0]), RangeError);

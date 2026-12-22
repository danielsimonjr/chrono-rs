// Replays field-deformation.csv (ChFEModelDeformation on Tetrahedron4 and
// Hexahedron8 field elements) through WebAssembly. Tolerance 1e-12
// relative to the largest entry of each vector or matrix, as in
// field_deformation.rs.
const TOLERANCE = 1e-12;
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createFieldStressMaterial } from "../web/chrono.mjs";

const path = process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm";
const { element } = await createFieldStressMaterial(await readFile(path));
const rows = (await readFile(new URL("field-deformation.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 12);
const materials = {
    1: { kind: "stvenant", young: 2e5, poisson: 0.3, density: 7800 },
    2: { kind: "neohookean", young: 1e6, poisson: 0.45, density: 1200 },
    3: { kind: "parallel", a: { kind: "neohookean", young: 1e6, poisson: 0.45 },
        b: { kind: "visconewton", volumetric: 150, deviatoric: 40 } },
};
const points = v => Array.from({ length: v.length / 3 }, (_, i) => v.slice(3 * i, 3 * i + 3));
let compared = 0, worst = 0;
const compare = (actual, expected, what) => {
    const scale = Math.max(Number.MIN_VALUE, ...expected.map(Math.abs));
    actual.forEach((a, i) => {
        const error = Math.abs(a - expected[i]) / scale;
        assert.ok(error <= TOLERANCE, `${what}: ${a} vs ${expected[i]}`);
        worst = Math.max(worst, error);
        compared += 1;
    });
};
for (const row of rows) {
    const n = row[0];
    const at = k => row.slice(3 + 3 * n * k, 3 + 3 * n * (k + 1));
    const r = element(materials[row[1]], points(at(0)), points(at(1)), points(at(2)), { k: 1.3, r: 0.7, m: 2.1 });
    compare(r.loads, at(3), `loads ${n} ${row[1]}`);
    compare(r.jacobian.flat(), row.slice(3 + 12 * n), `jacobian ${n} ${row[1]}`);
}
// Rejections: wrong node count, inverted reference, order above the limit.
const ref = [[1, 0, 0], [0, 1, 0], [0, 0, 1], [0, 0, 0]], zero = ref.map(() => [0, 0, 0]);
const neo = materials[2];
assert.throws(() => element(neo, ref.slice(0, 3), ref.slice(0, 3), zero.slice(0, 3)));
assert.throws(() => element(neo, [ref[1], ref[0], ref[2], ref[3]], ref, zero));
assert.throws(() => element(neo, ref, ref, zero, { order: 6 }));
assert.ok(element(neo, ref, ref, zero, { order: 5 }).loads.every(f => Math.abs(f) < 1e-9));
const cube = [[-1, -1, -1], [1, -1, -1], [1, 1, -1], [-1, 1, -1], [-1, -1, 1], [1, -1, 1], [1, 1, 1], [-1, 1, 1]];
const still = cube.map(() => [0, 0, 0]);
assert.equal(element(neo, cube, cube, still, { order: 10 }).loads.length, 24);
assert.throws(() => element(neo, cube, cube, still, { order: 11 }));
console.log(`field-deformation: ${compared} values compared through WebAssembly, largest scaled error ${worst.toExponential(2)}`);

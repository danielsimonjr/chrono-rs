// Replays field-deformation.csv (ChFEModelDeformation on Tetrahedron4 and
// Hexahedron8 field elements) through WebAssembly. Tolerances relative to
// the largest entry of each vector or matrix, as in field_deformation.rs:
// 1e-12, and 4e-6 for the Ogden Jacobian (forward-difference tangent).
const TOLERANCE = 1e-12;
const DIFFERENCE = 4e-6;
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createFieldStressMaterial } from "../web/chrono.mjs";

const path = process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm";
const { element, ogdenEquivalent } = await createFieldStressMaterial(await readFile(path));
const rows = (await readFile(new URL("field-deformation.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 56);
const materials = {
    1: { kind: "stvenant", young: 2e5, poisson: 0.3, density: 7800 },
    2: { kind: "neohookean", young: 1e6, poisson: 0.45, density: 1200 },
    3: { kind: "parallel", a: { kind: "neohookean", young: 1e6, poisson: 0.45 },
        b: { kind: "visconewton", volumetric: 150, deviatoric: 40 } },
};
const points = v => Array.from({ length: v.length / 3 }, (_, i) => v.slice(3 * i, 3 * i + 3));
let compared = 0, worst = 0, worstDifference = 0;
const compare = (actual, expected, what, tolerance = TOLERANCE) => {
    const scale = Math.max(Number.MIN_VALUE, ...expected.map(Math.abs));
    actual.forEach((a, i) => {
        const error = Math.abs(a - expected[i]) / scale;
        assert.ok(error <= tolerance, `${what}: ${a} vs ${expected[i]}`);
        if (tolerance === TOLERANCE) worst = Math.max(worst, error); else worstDifference = Math.max(worstDifference, error);
        compared += 1;
    });
};
for (const row of rows) {
    const [n, kind, , order, k, r, m] = row;
    const at = i => row.slice(7 + 3 * n * i, 7 + 3 * n * (i + 1));
    const material = kind === 4 ? { kind: "ogden", ...(({ terms, kappa }) => ({ terms, kappa }))(ogdenEquivalent(1e6, 0.3)) } : materials[kind];
    const out = element(material, points(at(0)), points(at(1)), points(at(2)), { k, r, m, order });
    compare(out.loads, at(3), `loads ${n} ${kind}`);
    compare(out.jacobian.flat(), row.slice(7 + 12 * n), `jacobian ${n} ${kind} ${order} ${k} ${r} ${m}`,
        kind === 4 && k !== 0 ? DIFFERENCE : TOLERANCE);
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
console.log(`field-deformation: ${compared} values compared through WebAssembly, largest scaled error ${worst.toExponential(2)}, Ogden Jacobian ${worstDifference.toExponential(2)}`);

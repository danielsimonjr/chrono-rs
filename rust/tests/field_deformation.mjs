// Replays field-deformation.csv (ChFEModelDeformation on Tetrahedron4 and
// Hexahedron8 field elements) through WebAssembly. Tolerances relative to
// the largest entry of each vector or matrix, as in field_deformation.rs:
// 1e-12, and for the Ogden Jacobian (forward-difference tangent) 1e-12
// plus k Σ_p |w det J| Σ_ij |B_ia| 64 ε σ / h_j |B_jb| per entry.
const TOLERANCE = 1e-12;
const DIFFERENCE_ULPS = 64;
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createFieldStressMaterial, createQuadrature } from "../web/chrono.mjs";

const path = process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm";
const bytes = await readFile(path);
const { element, evaluate, ogdenEquivalent } = await createFieldStressMaterial(bytes);
const { lineRule, tetrahedronRule } = await createQuadrature(bytes);
const signs = [[-1, -1, -1], [1, -1, -1], [1, 1, -1], [-1, 1, -1], [-1, -1, 1], [1, -1, 1], [1, 1, 1], [-1, 1, 1]];
// Bound of each Jacobian entry from the forward-difference tangent, as in field_deformation.rs.
function differenceBounds(material, X, x, k, order) {
    const n = X.length, size = 3 * n, bound = new Array(size * size).fill(0);
    let rule;
    if (n === 4) rule = (order || 1) === 1 ? [[1 / 6, [0.25, 0.25, 0.25]]]
        : tetrahedronRule(order).map(p => [p[3] / 6, p.slice(0, 3)]);
    else {
        const line = lineRule(order || 2);
        rule = line.flatMap(a => line.flatMap(b => line.map(c => [a[1] * b[1] * c[1], [a[0], b[0], c[0]]])));
    }
    for (const [weight, [a, b, c]] of rule) {
        const dnde = n === 4 ? [[1, 0, 0], [0, 1, 0], [0, 0, 1], [-1, -1, -1]]
            : signs.map(s => [s[0] * (1 + s[1] * b) * (1 + s[2] * c) / 8, s[1] * (1 + s[0] * a) * (1 + s[2] * c) / 8,
                s[2] * (1 + s[0] * a) * (1 + s[1] * b) / 8]);
        const grad = P => [0, 1, 2].map(r => [0, 1, 2].map(q => P.reduce((t, p, i) => t + p[r] * dnde[i][q], 0)));
        const J = grad(X), Jx = grad(x);
        const det = J[0][0] * (J[1][1] * J[2][2] - J[1][2] * J[2][1]) - J[0][1] * (J[1][0] * J[2][2] - J[1][2] * J[2][0])
            + J[0][2] * (J[1][0] * J[2][1] - J[1][1] * J[2][0]);
        const cof = (i, j) => J[(j + 1) % 3][(i + 1) % 3] * J[(j + 2) % 3][(i + 2) % 3] - J[(j + 1) % 3][(i + 2) % 3] * J[(j + 2) % 3][(i + 1) % 3];
        const Jinv = [0, 1, 2].map(i => [0, 1, 2].map(j => cof(i, j) / det));
        const F = [0, 1, 2].map(r => [0, 1, 2].map(q => Jx[r][0] * Jinv[0][q] + Jx[r][1] * Jinv[1][q] + Jx[r][2] * Jinv[2][q]));
        const cg = (i, j) => F[0][i] * F[0][j] + F[1][i] * F[1][j] + F[2][i] * F[2][j];
        const e = evaluate(material, F);
        const sigma = Math.max(...e.stress.map(Math.abs), ...e.C.flat().map(Math.abs));
        const column = [cg(0, 0), cg(1, 1), cg(2, 2), 2 * cg(1, 2), 2 * cg(0, 2), 2 * cg(0, 1)]
            .map(v => DIFFERENCE_ULPS * Number.EPSILON * sigma / (Math.abs(v) > 1e-8 ? 1e-6 * Math.abs(v) : 1e-6));
        const B = dnde.flatMap(g => {
            const d = [0, 1, 2].map(q => Jinv[0][q] * g[0] + Jinv[1][q] * g[1] + Jinv[2][q] * g[2]);
            return [0, 1, 2].map(r => {
                const [f0, f1, f2] = F[r];
                return [d[0] * f0, d[1] * f1, d[2] * f2, d[1] * f2 + d[2] * f1, d[0] * f2 + d[2] * f0, d[0] * f1 + d[1] * f0].map(Math.abs);
            });
        });
        const factor = Math.abs(k * weight * det);
        const left = B.map(row => row.reduce((t, v) => t + v, 0));
        const right = B.map(row => row.reduce((t, v, j) => t + v * column[j], 0));
        for (let p = 0; p < size; p++) for (let q = 0; q < size; q++) bound[p * size + q] += factor * left[p] * right[q];
    }
    return bound;
}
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
        worst = Math.max(worst, error);
        compared += 1;
    });
};
const compareBounded = (actual, expected, bounds, what) => {
    const scale = Math.max(Number.MIN_VALUE, ...expected.map(Math.abs));
    actual.forEach((a, i) => {
        const limit = TOLERANCE * scale + bounds[i];
        assert.ok(Math.abs(a - expected[i]) <= limit, `${what}: ${a} vs ${expected[i]}`);
        worstDifference = Math.max(worstDifference, Math.abs(a - expected[i]) / limit);
        compared += 1;
    });
};
for (const row of rows) {
    const [n, kind, , order, k, r, m] = row;
    const at = i => row.slice(7 + 3 * n * i, 7 + 3 * n * (i + 1));
    const material = kind === 4 ? { kind: "ogden", ...(({ terms, kappa }) => ({ terms, kappa }))(ogdenEquivalent(1e6, 0.3)) } : materials[kind];
    const out = element(material, points(at(0)), points(at(1)), points(at(2)), { k, r, m, order });
    compare(out.loads, at(3), `loads ${n} ${kind}`);
    const what = `jacobian ${n} ${kind} ${order} ${k} ${r} ${m}`;
    if (kind === 4 && k !== 0)
        compareBounded(out.jacobian.flat(), row.slice(7 + 12 * n), differenceBounds(material, points(at(0)), points(at(1)), k, order), what);
    else compare(out.jacobian.flat(), row.slice(7 + 12 * n), what);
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
console.log(`field-deformation: ${compared} values compared through WebAssembly, largest scaled error ${worst.toExponential(2)}, Ogden Jacobian at ${worstDifference.toFixed(3)} of its bound`);

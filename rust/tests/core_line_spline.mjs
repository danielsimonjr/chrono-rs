import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createBSplineBasis, createLineBSpline, createNurbs } from "../web/chrono.mjs";

// Replays core-line-spline.csv: defaults, SetClosed, knot maps and layout of
// ChLineBSpline and ChLineNurbs. 1e-12 relative to max(1, |value|).
const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("core-line-spline.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 73);
const near = (a, b) => assert.ok(Math.abs(a - b) <= 1e-12 * Math.max(1, Math.abs(b)), `${a} vs ${b}`);

const points = [[0, 0, 0], [1, 1, 0], [1, 2, 1], [2, 1, 3], [4, 2, -1], [5, 0, 1]];
const knots = [-2, -2, -2, -2, 1, 1, 4, 4, 4, 4];
const closing = await createLineBSpline(module, { degree: 3, points, knots });
const reopening = await createLineBSpline(module, { degree: 3, points, knots });
closing.setClosed(true);
reopening.setClosed(true);
reopening.setClosed(false);
const arc = { degree: 2, points: [[1, 0, 0], [1, 1, 0], [0, 1, 0.5], [-1, 1, 1]],
    knots: [0, 0, 0, 0.5, 2, 2, 2], weights: [1, 0.5, 2, 1] };
const curves = [await createLineBSpline(module), await createLineBSpline(module, { degree: 3, points, knots }),
    closing, reopening, await createNurbs(module), await createNurbs(module, arc),
    await createNurbs(module, { ...arc, closed: true })];
for (const r of rows) {
    const curve = curves[r[1]];
    if (r[0] === 0) {
        const t = r[2];
        if (r[1] >= 4 && (t < 0 || t > 1)) {
            // NURBS samples are defined on [0,1]; C++ extrapolates. The rational
            // basis of ChBasisToolsNurbs, summed as ChLineNurbs does, gives them.
            assert.throws(() => curve.evaluate(t), RangeError);
            const def = r[1] === 4 ? { degree: 1, points: [[-1, 0, 0], [1, 0, 0]], knots: [0, 0, 1, 1], weights: [1, 1] } : arc;
            const basis = await createBSplineBasis(module, { degree: def.degree, count: def.points.length, knots: def.knots });
            const { first, rows: [R, dR] } = basis.rational(curve.knotFromU(t), def.weights, 1);
            const sum = row => [0, 1, 2].map(k => row.reduce((a, x, i) => a + x * def.points[first + i][k], 0));
            [...sum(R), ...sum(dR)].forEach((x, j) => near(x, r[3 + j]));
            continue;
        }
        [...curve.evaluate(t), ...curve.tangent(t)].forEach((x, j) => near(x, r[3 + j]));
    } else if (r[0] === 1) {
        near(curve.uFromKnot(r[2]), r[3]);
        near(curve.knotFromU(r[2]), r[4]);
    } else {
        const { degree, pointCount, closed, complexity, knots } = curve.layout();
        assert.deepEqual([degree, pointCount, Number(closed), complexity], r.slice(2, 6));
        near(curve.sampledLength(1), r[6]);
        assert.deepEqual(curve.nearest([0.3, 0.6, 0.25]), { parameter: r[7], converged: Boolean(r[8]) });
        assert.deepEqual(knots, r.slice(9));
    }
}

// Rejections leave the curve unchanged.
const before = curves[1].layout();
assert.throws(() => curves[1].setClosed(1), RangeError);
assert.throws(() => curves[1].knotFromU(NaN), RangeError);
assert.throws(() => curves[1].uFromKnot(Infinity), RangeError);
assert.deepEqual(curves[1].layout(), before);
await assert.rejects(createLineBSpline(module, { degree: 3 }), RangeError);
await assert.rejects(createNurbs(module, { ...arc, closed: "yes" }), RangeError);
console.log("core-line-spline Wasm replay passed");

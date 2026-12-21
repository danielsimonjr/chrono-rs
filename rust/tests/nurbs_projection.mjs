// Compare knot derivatives, one-sided curvature and the bounded ChLine search.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createNurbs } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("nurbs-projection.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
const cubic = await createNurbs(module, {
    degree: 3,
    points: [[1, 2, -1], [1, 3, -1], [1, 3, -2], [1, 4, -2], [1, 5, -2], [2, 5, -1], [3, 5, -2]],
    knots: [-2, -2, -2, -2, 1, 1, 1, 6, 6, 6, 6],
    weights: [1, 1, 1, 1, 5 / 3, 0.625, 1.25],
});
const circle = await createNurbs(module, {
    degree: 2,
    points: [[1, 0, 0], [1, 1, 0], [0, 1, 0], [-1, 1, 0], [-1, 0, 0]],
    knots: [0, 0, 0, 0.5, 0.5, 1, 1, 1],
    weights: [1, Math.SQRT1_2, 1, Math.SQRT1_2, 1],
});
function near(value, expected, tol = 1e-12) {
    assert.ok(Number.isFinite(value) && Math.abs(value - expected) < tol,
        `expected ${expected}, received ${value}`);
}
assert.equal(rows.length, 44);
for (const [i, r] of rows.entries()) {
    assert.equal(r.length, 17);
    assert.equal(r[0], Math.floor(i / 22));
    const curve = [cubic, circle][r[0]];
    curve.secondDerivative(r[1]).forEach((x, j) => near(x, r[2 + j]));
    near(curve.curvature(r[1]), r[5]);
    const target = r.slice(6, 9);
    const hit = curve.project(target, r[9]);
    near(hit.parameter, r[10], 1e-14);
    assert.equal(hit.converged, Boolean(r[11]));
    assert.deepEqual(curve.nearest(target, r[9]), { parameter: hit.parameter, converged: hit.converged });
    hit.point.forEach((x, j) => near(x, r[12 + j]));
    near(hit.distance, r[15]);
    near(hit.curvature, r[16]);
}
near(cubic.curvature(0.375), 0.15 * Math.SQRT2);
near(cubic.curvature(0.375 - 1e-10), 2 / 3, 1e-9);
near(circle.curvature(0.5), 1);

const point = await createNurbs(module, { degree: 2, points: Array(3).fill([0, 0, 0]), weights: [1, 2, 3] });
assert.equal(point.curvature(0.5), null);
assert.deepEqual(point.project([0, 1, 0]), {
    parameter: 0, converged: true, point: [0, 0, 0], distance: 1, curvature: null,
});
const line = await createNurbs(module, { degree: 1, points: [[0, 0, 0], [1, 0, 0]], weights: [1, 2] });
near(line.secondDerivative(0)[0], -4);
assert.equal(line.curvature(0), 0);
for (const t of [-1, 1.1, NaN, Infinity, "0"]) {
    assert.throws(() => cubic.secondDerivative(t), RangeError);
    assert.throws(() => cubic.curvature(t), RangeError);
}
for (const tol of [-1, NaN, Infinity, "0"]) {
    assert.throws(() => cubic.project([1, 2, 3], tol), RangeError);
}
for (const invalid of [[1, 2], [0, 1, Infinity], [0, "0", 1]]) {
    assert.throws(() => cubic.project(invalid), RangeError);
}

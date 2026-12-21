// Compare signed rotations and body-local rates against ChFunctionRotationBSpline.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createRotationSpline } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("core-orientation.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
const identity = [1, 0, 0, 0];
const controls = [identity, [0.8, 0.6, 0, 0], [0.5, 0.5, 0.5, -0.5], [-0.6, 0, 0.8, 0], [0.8, 0, 0, -0.6]];
const curves = [
    { degree: 1, rotations: [identity, [-0.6, 0, 0, 0.8]] },
    { degree: 3, rotations: controls },
    { degree: 2, rotations: controls, knots: new Float64Array([-2, -2, -2, -1, 2, 3, 3, 3]) },
    { degree: 3, rotations: controls, closed: true },
    { degree: 1, rotations: [controls[1], [-0.8, -0.6, 0, 0], [0.8, 0, 0.6, 0]] },
];
assert.equal(rows.length, curves.length * 12);
for (const [id, options] of curves.entries()) {
    const spline = await createRotationSpline(module, options);
    const ramp = x => -0.25 + 1.5 * x;
    for (const row of rows.slice(id * 12, (id + 1) * 12)) {
        assert.deepEqual([row[0], row.length], [id, 12]);
        const t = row[1];
        const result = id === 2 ? spline.evaluate(t, ramp) : spline.evaluate(t);
        assert.deepEqual(result.rotation, spline.orientation(id === 2 ? ramp(t) : t));
        const values = [...result.rotation, ...result.angularVelocity, ...result.angularAcceleration];
        assert.equal(values.length, 10);
        values.forEach((v, i) => {
            const tol = i < 4 ? 1e-14 : i < 7 ? 1e-10 : 1e-6;
            assert.ok(Math.abs(v - row[i + 2]) < tol, `case ${id} at ${t}, component ${i}: ${v} vs ${row[i + 2]}`);
        });
    }
}
for (const invalid of [{ degree: 0 }, { degree: 2 }, { closed: 1 }, { knots: [0, 0, 0, 0] },
    { rotations: [identity, [2, 0, 0, 0]] }, { rotations: [identity, [0, 1, 0]] },
    { rotations: [identity, [0, 1, 0, NaN]] }, { typo: 1 }]) {
    await assert.rejects(createRotationSpline(module, { ...curves[0], ...invalid }), RangeError);
}
const spline = await createRotationSpline(module, curves[0]);
assert.throws(() => spline.orientation(Infinity), RangeError);
assert.throws(() => spline.evaluate(NaN), RangeError);
assert.throws(() => spline.evaluate(1, x => x > 1 ? Infinity : x), RangeError);
assert.ok(spline.orientation(1)[0] < 0);

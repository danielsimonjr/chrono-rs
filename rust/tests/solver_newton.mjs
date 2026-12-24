// Replays solver-newton.sh through the Wasm module, like solver_newton.rs.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { newtonRaphson, numericalJacobian } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const systems = [
    { n: 2, f: ([x, y]) => [x * x + y * y - 4, x * y - 1], j: ([x, y]) => [[2 * x, 2 * y], [y, x]] },
    { n: 3, f: ([x, y, z]) => [x * x * x + y - 3, y * y * y + z - 5, z * z * z + x - 7 + 0.5 * x * y * z],
        j: ([x, y, z]) => [[3 * x * x, 1, 0], [0, 3 * y * y, 1], [1 + 0.5 * y * z, 0.5 * x * z, 3 * z * z + 0.5 * x * y]] },
    { n: 6, f: x => x.map((v, i) => (3 - 2 * v) * v - (x[i - 1] ?? 0) - 2 * (x[i + 1] ?? 0) + 1),
        j: x => x.map((v, i) => x.map((_, k) => (i === k ? 3 - 4 * v : i === k + 1 ? -1 : i + 1 === k ? -2 : 0))) },
];
let count = 0, worst = 0;
// The tolerances of solver_newton.rs.
function close(got, expected, tolerance = 1e-12) {
    assert.equal(got.length, expected.length);
    got.forEach((v, i) => {
        const error = Math.abs(v - expected[i]) / Math.max(1, Math.abs(expected[i]));
        assert.ok(error <= tolerance, `${v} and ${expected[i]}`);
        count++;
        if (tolerance === 1e-12) worst = Math.max(worst, error);
    });
}
for (const line of (await readFile(new URL("solver-newton.csv", import.meta.url), "utf8")).trim().split("\n")) {
    const v = line.split(",").map(Number), { n, f, j } = systems[v[1]];
    if (v[0] === 0) {
        close((await numericalJacobian(f, v.slice(3, 3 + n), v[2])).flat(), v.slice(3 + n));
        continue;
    }
    const options = { jacobian: v[2] ? j : undefined, maxIterations: v[3], tolerance: v[4] }, start = v.slice(5, 5 + n);
    const got = await newtonRaphson(module, f, start, { ...options, compiledQuirks: true });
    close([got.residual, ...got.x], v.slice(5 + n));
    const documented = await newtonRaphson(module, f, start, options);
    assert.deepEqual(documented.x, got.x);
    assert.equal(documented.residual, Math.max(...f(got.x).map(Math.abs)));
    assert.equal(documented.converged, documented.residual <= v[4]);
}
for (const bad of [() => newtonRaphson(module, () => [1], [1, 2]), () => newtonRaphson(module, () => [NaN], [1]),
    () => newtonRaphson(module, x => x, []), () => newtonRaphson(module, x => x, [1], { tolerance: -1 }),
    () => newtonRaphson(module, x => x, [1], { jacobian: () => [1, 2] }), () => numericalJacobian(() => [NaN], [1])])
    await assert.rejects(async () => bad());
// A singular Jacobian: the basic solution of colPivHouseholderQr, as in solver_newton.rs and the compiled C++.
{
    const f = ([x, y, z]) => [x + 2 * y + 3 * z - 1, 2 * x + 4 * y + 6 * z - 2, x - y + z * z - 0.5];
    const j = ([, , z]) => [[1, 2, 3], [2, 4, 6], [1, -1, 2 * z]];
    const options = { jacobian: j, tolerance: 1e-12, compiledQuirks: true };
    close([...(await newtonRaphson(module, f, [0, 0, 1], { ...options, maxIterations: 1 })).x], [0, -0.3571428571428571, 0.57142857142857129], 1e-14);
    close([...(await newtonRaphson(module, f, [0, 0, 1], { ...options, maxIterations: 6 })).x], [0, -0.25, 0.5], 1e-14);
}
console.log(`solver_newton.mjs: ${count} values, largest relative error ${worst}`);

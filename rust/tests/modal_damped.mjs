import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createModalEigen } from "../web/chrono.mjs";
import { constraintResidual, frobenius, mul, norm, reader, times, worstSpan } from "./common/modal.mjs";

// Same file and declared tolerances as modal_damped.rs: eigenvalues within 1e3 tol of the largest
// magnitude, the frequency and damping helpers within 1e-14 relative, cluster subspaces within
// 1e4 tol plus 100 times the equation residual of Chrono's vectors, equations within 1e3 tol.
const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const modal = await createModalEigen(module);
const lines = (await readFile(new URL("modal-damped.csv", import.meta.url), "utf8")).trim().split("\n");
assert.equal(lines.length, 16);

// Relative residual of (lambda^2 M + lambda R + K) u + Cq' mu = 0 for the state [u; lambda u; mu].
const residual = (sys, lambda, x) => {
    const n = sys.size, u = x.slice(0, n), mu = x.slice(2 * n);
    const mu_u = times(sys.mass, u, n), ru = times(sys.damping, u, n), ku = times(sys.stiffness, u, n);
    const forces = times(sys.jacobian, mu, n, true);
    const l2 = mul(lambda, lambda);
    const total = ku.map((k, i) => {
        const a = mul(l2, mu_u[i]), b = mul(lambda, ru[i]);
        return [k[0] + a[0] + b[0] + forces[i][0], k[1] + a[1] + b[1] + forces[i][1]];
    });
    const l = Math.hypot(...lambda);
    const scale = (l * l * frobenius(sys.mass) + l * frobenius(sys.damping) + frobenius(sys.stiffness)) * norm(u)
        + frobenius(sys.jacobian) * norm(mu);
    return constraintResidual(sys.jacobian, sys.constraints, u, norm(total) / scale);
};

let worstValue = 0, worstVector = 0, worstResidual = 0;
for (const line of lines) {
    const row = reader(line);
    const id = row.next();
    row.next();
    const scale = row.next() !== 0, positionsOnly = row.next() !== 0, tol = row.next();
    const requests = row.requests();
    const n = row.next(), m = row.next();
    const system = { size: n, constraints: m, mass: row.sparse(), damping: row.sparse(), stiffness: row.sparse(), jacobian: row.sparse() };
    const count = row.next();
    const options = { requests, scaleConstraints: scale, positionsOnly, tolerance: tol };
    if (count < 0) {
        assert.throws(() => modal.dampedModes(system, options), RangeError, `case ${id}`);
        continue;
    }
    const result = modal.dampedModes(system, options);
    assert.equal(result.eigenvalues.length, count, `case ${id}`);
    const reference = row.complex(count);
    const helpers = Array.from({ length: count }, () => [row.next(), row.next(), row.next()]);
    const vectors = row.vectors(count);
    const magnitude = Math.max(1e-300, ...reference.map(z => Math.hypot(...z)));
    result.eigenvalues.forEach((a, i) => {
        const d = Math.hypot(a[0] - reference[i][0], a[1] - reference[i][1]) / (tol * magnitude);
        worstValue = Math.max(worstValue, d);
        assert.ok(d <= 1e3, `case ${id}`);
    });
    // The helpers are computed from the eigenvalues found, which agree with Chrono's to 1e3 tol.
    result.eigenvalues.forEach((a, i) => {
        const natural = Math.hypot(...a) / (2 * Math.PI), damped = a[1] / (2 * Math.PI);
        const ratio = a[0] === 0 && a[1] === 0 ? 0 : -a[0] / Math.hypot(...a);
        const close = (x, y, why) => assert.ok(Math.abs(x - y) <= 1e-14 * Math.max(Math.abs(y), 1), `case ${id}: ${why} ${x} vs ${y}`);
        close(result.naturalFrequencies[i], natural, "natural frequency");
        close(result.dampedFrequencies[i], damped, "damped frequency");
        close(result.dampingRatios[i], ratio, "damping ratio");
        const [hn, hd, hr] = helpers[i], c = reference[i];
        assert.ok(Math.abs(Math.hypot(...c) / (2 * Math.PI) - hn) <= 1e-14 * Math.max(Math.abs(hn), 1), `case ${id}`);
        assert.ok(Math.abs(c[1] / (2 * Math.PI) - hd) <= 1e-14 * Math.max(Math.abs(hd), 1), `case ${id}`);
        assert.ok(Math.abs((c[0] === 0 && c[1] === 0 ? 0 : -c[0] / Math.hypot(...c)) - hr) <= 1e-14, `case ${id}`);
    });
    let theirs = 0;
    if (!positionsOnly) {
        result.eigenvalues.forEach((l, i) => {
            assert.equal(result.vectors[i].length, 2 * n + m);
            const [equation, constraint] = residual(system, l, result.vectors[i]);
            worstResidual = Math.max(worstResidual, equation, constraint);
            assert.ok(equation <= 1e3 * tol && constraint <= 1e3 * tol, `case ${id}: residuals ${equation} ${constraint}`);
        });
        theirs = Math.max(...reference.map((l, i) => residual(system, l, vectors[i])[0]));
    }
    const { left, start, end } = worstSpan(reference, magnitude, result.vectors, vectors, n);
    worstVector = Math.max(worstVector, left / tol);
    assert.ok(left <= 1e4 * tol + 100 * theirs, `case ${id}: cluster ${start}..${end} left ${left}`);
}
console.log(`worst eigenvalue difference ${worstValue.toExponential(3)} tol, subspace ${worstVector.toExponential(3)} tol, residual ${worstResidual.toExponential(3)}`);
const one = { size: 2, mass: [[0, 0, 1], [1, 1, 1]], damping: [[0, 0, 0.1], [1, 1, 0.1]],
    stiffness: [[0, 0, 2], [0, 1, -1], [1, 0, -1], [1, 1, 2]] };
assert.equal(modal.dampedModes(one, { requests: [[1, 1]], positionsOnly: true }).eigenvalues.length, 1);
assert.throws(() => modal.dampedModes(one, { requests: [[1, NaN]] }), RangeError);
assert.throws(() => modal.dampedModes(one, { requests: [[1, 1]], tolerance: 0 }), RangeError);

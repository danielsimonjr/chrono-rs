import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createModalEigen } from "../web/chrono.mjs";
import { constraintResidual, frobenius, mul, norm, reader, times, worstSpan } from "./common/modal.mjs";

// Same file and declared tolerances as modal_krylov.rs: eigenvalues within 100 tol, cluster
// subspaces within 1e4 tol plus 100 times the equation residual of Chrono's vectors, equations
// of the system within 1e3 tol.
const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const modal = await createModalEigen(module);
const lines = (await readFile(new URL("modal-krylov.csv", import.meta.url), "utf8")).trim().split("\n");
assert.equal(lines.length, 17);

// Relative residual of (K + lambda M) u + Cq' mu = 0 and of Cq u = 0 for the vector [u; mu].
const residual = (sys, lambda, x) => {
    const n = sys.size, u = x.slice(0, n), mu = x.slice(n);
    const ku = times(sys.stiffness, u, n), mu_u = times(sys.mass, u, n), mt = times(sys.jacobian, mu, n, true);
    const total = ku.map((k, i) => { const l = mul(lambda, mu_u[i]); return [k[0] + l[0] + mt[i][0], k[1] + l[1] + mt[i][1]]; });
    const scale = (frobenius(sys.stiffness) + Math.hypot(...lambda) * frobenius(sys.mass)) * norm(u) + frobenius(sys.jacobian) * norm(mu);
    return constraintResidual(sys.jacobian, sys.constraints, u, norm(total) / scale);
};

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
        assert.throws(() => modal.undampedModes(system, options), RangeError, `case ${id}`);
        continue;
    }
    const result = modal.undampedModes(system, options);
    assert.equal(result.eigenvalues.length, count, `case ${id}`);
    const reference = row.complex(count);
    const vectors = row.vectors(count);
    const magnitude = Math.max(1e-300, ...reference.map(z => Math.hypot(...z)));
    result.eigenvalues.forEach((a, i) => assert.ok(Math.hypot(a[0] - reference[i][0], a[1] - reference[i][1]) / magnitude <= 100 * tol, `case ${id}`));
    let theirs = 0;
    if (!positionsOnly) {
        result.eigenvalues.forEach((l, i) => {
            const [equation, constraint] = residual(system, l, result.vectors[i]);
            assert.ok(equation <= 1e3 * tol && constraint <= 1e3 * tol, `case ${id}: residuals ${equation} ${constraint}`);
        });
        theirs = Math.max(...reference.map((l, i) => residual(system, l, vectors[i])[0]));
    }
    const { left, start, end } = worstSpan(reference, magnitude, result.vectors, vectors, n);
    assert.ok(left <= 1e4 * tol + 100 * theirs, `case ${id}: cluster ${start}..${end} left ${left}`);
}
const one = { size: 2, mass: [[0, 0, 1], [1, 1, 1]], stiffness: [[0, 0, 2], [0, 1, -1], [1, 0, -1], [1, 1, 2]] };
assert.equal(modal.undampedModes(one, { requests: [[1, 1]], positionsOnly: true }).eigenvalues.length, 1);
assert.throws(() => modal.undampedModes(one, { requests: [[1, NaN]] }), RangeError);
assert.throws(() => modal.undampedModes(one, { requests: [[1, 1]], tolerance: 0 }), RangeError);
assert.throws(() => modal.undampedModes({ size: 2, mass: [[0, 0, 1]], stiffness: [[0, 0, 1]] }, { requests: [[1, 1]] }), RangeError);

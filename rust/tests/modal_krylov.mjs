import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createModalEigen } from "../web/chrono.mjs";

// Same file and declared tolerances as modal_krylov.rs: eigenvalues within 100 tol, cluster
// subspaces within 1e4 tol plus 100 times the equation residual of Chrono's vectors, equations
// of the system within 1e3 tol.
const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const modal = await createModalEigen(module);
const lines = (await readFile(new URL("modal-krylov.csv", import.meta.url), "utf8")).trim().split("\n");
assert.equal(lines.length, 17);

// Complex vectors are arrays of [re, im].
const mul = (a, b) => [a[0] * b[0] - a[1] * b[1], a[0] * b[1] + a[1] * b[0]];
const dotc = (a, b) => a.reduce((s, x, i) => { const p = mul([x[0], -x[1]], b[i]); return [s[0] + p[0], s[1] + p[1]]; }, [0, 0]);
const norm = a => Math.sqrt(a.reduce((s, x) => s + x[0] * x[0] + x[1] * x[1], 0));
const frob = t => Math.sqrt(t.reduce((s, e) => s + e[2] * e[2], 0));
const times = (t, x, rows, transposed = false) => {
    const y = Array.from({ length: rows }, () => [0, 0]);
    for (const [i, j, v] of t) { const [r, c] = transposed ? [j, i] : [i, j]; y[r][0] += v * x[c][0]; y[r][1] += v * x[c][1]; }
    return y;
};
const residual = (sys, lambda, x) => {
    const n = sys.size, u = x.slice(0, n), mu = x.slice(n);
    const ku = times(sys.stiffness, u, n), mu_u = times(sys.mass, u, n), mt = times(sys.jacobian, mu, n, true);
    const total = ku.map((k, i) => { const l = mul(lambda, mu_u[i]); return [k[0] + l[0] + mt[i][0], k[1] + l[1] + mt[i][1]]; });
    const scale = (frob(sys.stiffness) + Math.hypot(...lambda) * frob(sys.mass)) * norm(u) + frob(sys.jacobian) * norm(mu);
    const cu = times(sys.jacobian, u, sys.constraints);
    return [norm(total) / scale, norm(cu) / Math.max(norm(u) * frob(sys.jacobian), 1e-300)];
};

for (const line of lines) {
    const v = line.split(",").map(Number);
    let at = 0;
    const next = () => v[at++];
    const sparse = () => Array.from({ length: next() }, () => [next(), next(), next()]);
    const id = next();
    next();
    const scale = next() !== 0, positionsOnly = next() !== 0, tol = next();
    const requests = Array.from({ length: next() }, () => [next(), next()]);
    const n = next(), m = next();
    const system = { size: n, constraints: m, mass: sparse(), damping: sparse(), stiffness: sparse(), jacobian: sparse() };
    const count = next();
    const options = { requests, scaleConstraints: scale, positionsOnly, tolerance: tol };
    if (count < 0) {
        assert.throws(() => modal.undampedModes(system, options), RangeError, `case ${id}`);
        continue;
    }
    const result = modal.undampedModes(system, options);
    assert.equal(result.eigenvalues.length, count, `case ${id}`);
    const reference = Array.from({ length: count }, () => [next(), next()]);
    const vectors = Array.from({ length: count }, () => Array.from({ length: next() }, () => [next(), next()]));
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
    for (let start = 0; start < count;) {
        let end = start + 1;
        while (end < count && Math.hypot(reference[end][0] - reference[start][0], reference[end][1] - reference[start][1]) <= 1e-6 * magnitude) end++;
        const basis = [];
        for (const x of result.vectors.slice(start, end)) {
            let w = x.slice(0, n);
            for (let pass = 0; pass < 2; ++pass) for (const b of basis) {
                const d = dotc(b, w);
                w = w.map((z, i) => { const p = mul(d, b[i]); return [z[0] - p[0], z[1] - p[1]]; });
            }
            const nw = norm(w);
            basis.push(w.map(z => [z[0] / nw, z[1] / nw]));
        }
        for (const x of vectors.slice(start, end)) {
            let w = x.slice(0, n);
            const nx = norm(w);
            for (const b of basis) {
                const d = dotc(b, w);
                w = w.map((z, i) => { const p = mul(d, b[i]); return [z[0] - p[0], z[1] - p[1]]; });
            }
            assert.ok(norm(w) / nx <= 1e4 * tol + 100 * theirs, `case ${id}: cluster ${start}..${end}`);
        }
        start = end;
    }
}
const one = { size: 2, mass: [[0, 0, 1], [1, 1, 1]], stiffness: [[0, 0, 2], [0, 1, -1], [1, 0, -1], [1, 1, 2]] };
assert.equal(modal.undampedModes(one, { requests: [[1, 1]], positionsOnly: true }).eigenvalues.length, 1);
assert.throws(() => modal.undampedModes(one, { requests: [[1, NaN]] }), RangeError);
assert.throws(() => modal.undampedModes(one, { requests: [[1, 1]], tolerance: 0 }), RangeError);
assert.throws(() => modal.undampedModes({ size: 2, mass: [[0, 0, 1]], stiffness: [[0, 0, 1]] }, { requests: [[1, 1]] }), RangeError);

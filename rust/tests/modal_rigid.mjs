import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createModalEigen } from "../web/chrono.mjs";

// Same file and tolerances as modal_rigid.rs: scale factors 1e-13 relative, solves and
// constraint forces 1e-9 of the largest entry, subspaces 1e-8, frequencies as the native test.
const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const modal = await createModalEigen(module);
const lines = (await readFile(new URL("modal-rigid.csv", import.meta.url), "utf8")).trim().split("\n");
assert.equal(lines.length, 13);

let worstClose = 0, worstFrequency = 0, worstElastic = 0, worstSubspace = 0, worstMassless = 0;
const close = (a, b, tol) => {
    assert.equal(a.length, b.length);
    const scale = b.reduce((s, x) => Math.max(s, Math.abs(x)), 1e-300);
    a.forEach((x, i) => {
        worstClose = Math.max(worstClose, Math.abs(x - b[i]) / scale / tol);
        assert.ok(Math.abs(x - b[i]) <= tol * scale, `${x} vs ${b[i]}`);
    });
};
const dot = (a, b) => a.reduce((s, x, i) => s + x * b[i], 0);

for (const line of lines) {
    const v = line.split(",").map(Number);
    let at = 0;
    const next = () => v[at++];
    const vector = () => Array.from({ length: next() }, next);
    const sparse = () => Array.from({ length: next() }, () => [next(), next(), next()]);
    const id = next(), n = next(), m = next();
    const system = { size: n, constraints: m, mass: sparse(), damping: sparse(), stiffness: sparse(), jacobian: sparse() };
    const masses = next(), mean = next();
    const dscale = vector(), cscale = vector(), solution = vector(), multipliers = vector();
    const f = Array.from({ length: n }, (_, i) => Math.sin(i + 1));
    const p = modal.modalProblem(system, { shift: -0.1 * mean, lambda: 0.3 * mean, force: f, shape: f });
    assert.equal(p.numMasses, masses);
    assert.ok(Math.abs(p.meanStiffness / mean - 1) < 1e-13);
    close(p.coordinateScales, dscale, 1e-13);
    close(p.constraintScales, cscale, 1e-13);
    close(p.solution.slice(0, n), solution.slice(0, n), 1e-9);
    // Constraint force of the scaled Jacobian: s_i C_ij d_j mu_i.
    const force = mu => {
        const out = new Array(n).fill(0);
        for (const [i, j, c] of system.jacobian) out[j] += p.constraintScales[i] * c * p.coordinateScales[j] * mu[i];
        return out;
    };
    close(force(p.multipliers), force(multipliers), 1e-9);

    const r = modal.rigidBodyModes(system);
    const count = next(), error = next();
    const freqs = vector();
    assert.equal(r.count, count, `case ${id}`);
    assert.equal(r.frequencies.length, freqs.length);
    // First elastic frequency: 1e-5 relative; the later estimates carry the roundoff of the dominant mode: 1e-3.
    r.frequencies.forEach((a, i) => {
        const relative = Math.abs(a - freqs[i]) / Math.max(Math.abs(freqs[i]), 1e-3);
        if (i === count) worstElastic = Math.max(worstElastic, relative); else worstFrequency = Math.max(worstFrequency, relative);
        assert.ok(relative <= (i === count ? 1e-5 : 1e-3), `case ${id} frequency ${i}`);
    });
    assert.ok(error === 0 || (r.roundingError < 10 * error && error < 10 * r.roundingError));
    const scaled = Array.from({ length: count }, vector);
    const modes = Array.from({ length: count }, vector);
    // Free chains have the constant rigid mode: ours must be within a factor of two of the deviation of Chrono.
    if ([0, 2, 7, 9, 10].includes(id)) {
        const sine = c => {
            const mean = c.reduce((a, b) => a + b, 0) / c.length;
            return Math.sqrt(dot(c.map(x => x - mean), c.map(x => x - mean)) / dot(c, c));
        };
        assert.ok(sine(r.modes[0]) <= 2 * Math.max(sine(modes[0]), 1e-9), `case ${id}`);
    }
    for (const [reference, mine] of [[scaled, r.scaledModes], [modes, r.modes]]) {
        const basis = [];
        for (const c of mine) {
            const w = [...c];
            for (let pass = 0; pass < 2; ++pass) for (const b of basis) { const d = dot(w, b); w.forEach((x, i) => { w[i] = x - d * b[i]; }); }
            const norm = Math.sqrt(dot(w, w));
            basis.push(w.map(x => x / norm));
        }
        for (const c of reference) {
            const w = [...c];
            for (const b of basis) { const d = dot(w, b); w.forEach((x, i) => { w[i] = x - d * b[i]; }); }
            // A massless coordinate limits the accuracy of the mode in both programs.
            const left = Math.sqrt(dot(w, w)) / Math.sqrt(dot(c, c));
            if (id === 7) worstMassless = Math.max(worstMassless, left); else worstSubspace = Math.max(worstSubspace, left);
            assert.ok(left <= (id === 7 ? 2e-4 : 1e-8), `case ${id}`);
        }
    }
}
console.log(`worst relative scale or solve difference ${worstClose.toExponential(3)} of its tolerance; first elastic frequency ${worstElastic.toExponential(3)}, later frequencies ${worstFrequency.toExponential(3)}; subspace ${worstSubspace.toExponential(3)}, massless case ${worstMassless.toExponential(3)}`);
assert.throws(() => modal.rigidBodyModes({ size: 2, mass: [[0, 0, 1]], stiffness: [[0, 0, 1]] }), RangeError);
assert.throws(() => modal.rigidBodyModes({ size: 2, mass: [[2, 0, 1]], stiffness: [] }), RangeError);
assert.throws(() => modal.rigidBodyModes({ size: 0, mass: [], stiffness: [] }), RangeError);
assert.throws(() => modal.modalProblem({ size: 1, mass: [[0, 0, 1]], stiffness: [[0, 0, 1]] },
    { shift: 1, lambda: 0, force: [1], shape: [1] }), RangeError);

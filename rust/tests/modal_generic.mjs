import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createModalEigen } from "../web/chrono.mjs";

// Same file and declared tolerances as modal_generic.rs: eigenvalue 100 tol |lambda - sigma| +
// 1e-12 |lambda|, sine of the angle to Chrono's eigenvector 1e4 tol, residual 100 tol (|A| + |lambda| |B|) |v|.
const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
// The instance of createModalEigen, to read the size of its memory.
const instances = [];
const instantiate = WebAssembly.instantiate;
WebAssembly.instantiate = async (...args) => {
    const result = await instantiate(...args);
    instances.push(result.exports ?? result.instance.exports);
    return result;
};
const modal = await createModalEigen(module);
WebAssembly.instantiate = instantiate;
const memoryBytes = () => instances[0].memory.buffer.byteLength;
const lines = (await readFile(new URL("modal-generic.csv", import.meta.url), "utf8")).trim().split("\n");
assert.equal(lines.length, 17);

const abs = ([re, im]) => Math.hypot(re, im);
const sub = (a, b) => [a[0] - b[0], a[1] - b[1]];
const mul = (a, b) => [a[0] * b[0] - a[1] * b[1], a[0] * b[1] + a[1] * b[0]];
const times = (entries, v, n) => {
    const y = Array.from({ length: n }, () => [0, 0]);
    for (const [i, j, x] of entries) {
        y[i][0] += x * v[j][0];
        y[i][1] += x * v[j][1];
    }
    return y;
};
const frobenius = entries => Math.sqrt(entries.reduce((s, e) => s + e[2] * e[2], 0));
const sine = (a, b) => {
    let re = 0, im = 0, na = 0, nb = 0;
    a.forEach((x, k) => {
        const y = b[k];
        re += x[0] * y[0] + x[1] * y[1];
        im += x[0] * y[1] - x[1] * y[0];
        na += x[0] * x[0] + x[1] * x[1];
        nb += y[0] * y[0] + y[1] * y[1];
    });
    return Math.sqrt(Math.max(0, 1 - (re * re + im * im) / (na * nb)));
};

let worstValue = 0, worstVector = 0;
for (const line of lines) {
    const v = line.split(",").map(Number);
    let at = 0;
    const next = () => v[at++];
    const id = next(), lanczos = next() === 1, sort = next() === 1, numModes = next();
    const shift = [next(), next()], tolerance = next(), size = next();
    const matrix = () => Array.from({ length: next() }, () => [next(), next(), next()]);
    const a = matrix(), b = matrix();
    const count = next();
    const options = { numModes, shift, sort, tolerance, solver: lanczos ? "lanczos" : "krylov" };
    if (count < 0) {
        assert.throws(() => modal.genericModes({ size, a, b }, options), `case ${id}`);
        continue;
    }
    const values = Array.from({ length: count }, () => [next(), next()]);
    const vectors = Array.from({ length: count }, () => Array.from({ length: size }, () => [next(), next()]));
    assert.equal(at, v.length);
    const result = modal.genericModes({ size, a, b }, options);
    assert.equal(result.eigenvalues.length, count, `case ${id}`);
    const [na, nb] = [frobenius(a), frobenius(b)];
    result.eigenvalues.forEach((lambda, k) => {
        let j = k;
        if (!sort)
            j = values.reduce((best, x, i) => abs(sub(x, lambda)) < abs(sub(values[best], lambda)) ? i : best, 0);
        const reference = values[j];
        const tolValue = 100 * tolerance * abs(sub(reference, shift)) + 1e-12 * abs(reference);
        const error = abs(sub(lambda, reference));
        worstValue = Math.max(worstValue, error / tolValue);
        assert.ok(error <= tolValue, `case ${id} mode ${k}`);
        const x = result.vectors[k];
        const angle = sine(x, vectors[j]);
        worstVector = Math.max(worstVector, angle / (1e4 * tolerance));
        assert.ok(angle <= 1e4 * tolerance, `case ${id} mode ${k}: sine ${angle}`);
        const ax = times(a, x, size), bx = times(b, x, size);
        const residual = Math.sqrt(ax.reduce((s, y, i) => s + abs(sub(y, mul(lambda, bx[i]))) ** 2, 0));
        const length = Math.sqrt(x.reduce((s, z) => s + abs(z) ** 2, 0));
        assert.ok(residual <= 100 * tolerance * (na + abs(lambda) * nb) * length, `case ${id} mode ${k}`);
    });
}
console.log(`worst fractions of the tolerance: eigenvalue ${worstValue.toExponential(3)}, vector ${worstVector.toExponential(3)}`);

// Rejections: a shift on an eigenvalue, a complex shift for the Lanczos method, wrong sizes.
const one = { size: 2, b: [[0, 0, 1], [1, 1, 1]], a: [[0, 0, 2], [0, 1, -1], [1, 0, -1], [1, 1, 2]] };
assert.throws(() => modal.genericModes(one, { numModes: 1, shift: [1, 0] }));
assert.throws(() => modal.genericModes(one, { numModes: 1, shift: [3, 0], solver: "lanczos" }));
assert.throws(() => modal.genericModes(one, { numModes: 1, shift: [0, 1], solver: "lanczos" }), RangeError);
assert.throws(() => modal.genericModes(one, { numModes: -1 }), RangeError);
// Bounded work: a size above 1000 or more than 100 modes is rejected (a diagonal problem of size
// 2000 with 2000 modes ran for minutes). The largest accepted problem, an arrow matrix of size
// 1000 whose factors fill in, with 100 modes, stays below 96 MiB of Wasm memory.
const diagonal = n => ({ size: n, a: Array.from({ length: n }, (_, i) => [i, i, i + 1]),
    b: Array.from({ length: n }, (_, i) => [i, i, 1]) });
assert.throws(() => modal.genericModes(diagonal(2000), { numModes: 2000 }), RangeError);
assert.throws(() => modal.genericModes(diagonal(1001), { numModes: 1 }), RangeError);
assert.throws(() => modal.genericModes(diagonal(1000), { numModes: 101 }), RangeError);
const arrow = diagonal(1000);
for (let i = 1; i < 1000; ++i) arrow.a.push([0, i, 0.01], [i, 0, 0.01]);
for (const solver of ["krylov", "lanczos"]) {
    const largest = modal.genericModes(arrow, { numModes: 100, shift: [0.5, 0], solver });
    assert.equal(largest.eigenvalues.length, 100);
}
// Kinds 2 to 4 (undampedModes, lanczosModes, dampedModes) solve the augmented problem: its size (size +
// constraints, or 2 size + constraints when damped) is at most 400 and all requests together ask for
// at most 100 modes (an arrow stiffness of size 1000 took 55 s undamped, minutes damped). The largest
// accepted problems have an arrow stiffness that fills the factors.
const arrowSystem = (n, m = 0) => {
    const system = { size: n, constraints: m, mass: Array.from({ length: n }, (_, i) => [i, i, 1]),
        stiffness: Array.from({ length: n }, (_, i) => [i, i, i + 1]),
        damping: Array.from({ length: n }, (_, i) => [i, i, 0.01]),
        jacobian: Array.from({ length: m }, (_, i) => [i, 2 * i + 1, 1]) };
    for (let i = 1; i < n; ++i) system.stiffness.push([0, i, 0.01], [i, 0, 0.01]);
    return system;
};
for (const [kind, n, m] of [["undampedModes", 390, 10], ["lanczosModes", 390, 10], ["dampedModes", 195, 10]]) {
    // The bound is on the size: the largest accepted augmented problem has exactly 400 unknowns.
    const augmented = (kind === "dampedModes" ? 2 * n : n) + m;
    assert.equal(augmented, 400, kind);
    const modes = modal[kind](arrowSystem(n, m), { requests: [[60, 0.5 / (2 * Math.PI)], [40, 3 / (2 * Math.PI)]] });
    assert.ok(modes.eigenvalues.length >= 1, kind);
    console.log(`largest ${kind}: ${augmented} unknowns, ${modes.eigenvalues.length} modes`);
    assert.throws(() => modal[kind](arrowSystem(n + 1, m), { requests: [[1, 0.5]] }), RangeError);
    assert.throws(() => modal[kind](arrowSystem(n, m), { requests: [[60, 0.5], [41, 3]] }), RangeError);
    assert.throws(() => modal[kind](arrowSystem(4), { requests: [[100000, 0.5]] }), RangeError);
    assert.throws(() => modal[kind](arrowSystem(4), { requests: [[1, 0.5]], maxIterations: 1e6 + 1 }), RangeError);
}
assert.ok(memoryBytes() < 96 * 2 ** 20, `${memoryBytes()} bytes`);
console.log(`largest generic problem: ${(memoryBytes() / 2 ** 20).toFixed(1)} MiB`);
const both = modal.genericModes(one, { numModes: 2, shift: [2.9, 0], sort: false });
assert.ok(Math.abs(both.eigenvalues[0][0] - 3) < 1e-12 && Math.abs(both.eigenvalues[1][0] - 1) < 1e-12);
console.log("modal_generic.mjs: all checks passed");

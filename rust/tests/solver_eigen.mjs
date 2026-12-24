// Replays solver-eigen.sh through the Wasm module with the tolerances of solver_eigen.rs.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { countNonZerosForEachRow, createEigenOperator, createEigenSolver, createModalProblem, eigenPencil, maxEigenResidual, permutationOrder,
    placeMatrix } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const load = name => readFile(new URL(name, import.meta.url), "utf8");
const TAU = 2 * Math.PI, CLOSED = 1e-11, VALUES = 1e-8, VECTORS = 1e-6;

class Row {
    constructor(values) { this.values = values; this.at = 1; }
    next() { return this.values[this.at++]; }
    flag() { return this.next() !== 0; }
    list(n, read = () => this.next()) { return Array.from({ length: n }, read); }
    complex() { return [this.next(), this.next()]; }
    vector(n) { return this.list(n, () => this.complex()); }
    matrix() { return this.list(this.next(), () => this.list(3)); }
    modes() {
        const count = this.next(), eigenvalues = this.vector(Math.max(count, 0)), size = this.next();
        const vectors = this.list(Math.max(count, 0), () => this.vector(size));
        return count < 0 ? null : { eigenvalues, vectors };
    }
    end() { assert.equal(this.at, this.values.length); }
}
const table = (await load("solver-eigen.csv")).trim().split("\n").map(l => l.split(",").map(Number));
const rows = kind => table.filter(l => l[0] === kind).map(l => new Row(l));
const systems = new Map(rows(0).map(l => {
    const s = l.next(), size = l.next(), constraints = l.next();
    const [mass, damping, stiffness, jacobian] = l.list(4, () => l.matrix());
    l.end();
    return [s, { size, constraints, mass, damping, stiffness, jacobian }];
}));

const abs = ([a, b]) => Math.hypot(a, b);
const sub = ([a, b], [c, d]) => [a - c, b - d];
function close(got, expected, what) {
    got = got.flat(3);
    expected = expected.flat(3);
    assert.equal(got.length, expected.length, what);
    const size = expected.reduce((m, v) => Math.max(m, Math.abs(v)), 1);
    got.forEach((v, k) => assert.ok(Math.abs(v - expected[k]) <= CLOSED * size, `${what}: ${v} and ${expected[k]}`));
}
function sameMatrix(got, expected, what) {
    assert.deepEqual(got.map(e => e.slice(0, 2)), expected.map(e => e.slice(0, 2)), what);
    close(got.map(e => e[2]), expected.map(e => e[2]), what);
}
const trial = n => Array.from({ length: n }, (_, i) => [Math.cos(0.7 * i), Math.sin(0.3 * i)]);
const norm = x => Math.sqrt(x.reduce((s, z) => s + z[0] ** 2 + z[1] ** 2, 0));
function distance(x, vectors) {
    const basis = [];
    const project = v => {
        for (const q of [...basis, ...basis]) {
            let re = 0, im = 0;
            q.forEach(([a, b], i) => { re += a * v[i][0] + b * v[i][1]; im += a * v[i][1] - b * v[i][0]; });
            v = v.map(([c, d], i) => [c - re * q[i][0] + im * q[i][1], d - re * q[i][1] - im * q[i][0]]);
        }
        return v;
    };
    for (const v of vectors) {
        const w = project(v), size = norm(w);
        basis.push(w.map(z => [z[0] / size, z[1] / size]));
    }
    return norm(project(x)) / norm(x);
}
let count = 0, worstValue = 0, worstVector = 0;
function sameModes(got, expected, copies, what) {
    assert.equal(got.eigenvalues.length, expected.eigenvalues.length, what);
    const free = got.eigenvalues.slice();
    expected.eigenvalues.forEach((lambda, k) => {
        const limit = VALUES * Math.max(1, abs(lambda)), errors = free.map(l => abs(sub(l, lambda)));
        const best = Math.min(...errors);
        free.splice(errors.indexOf(best), 1);
        assert.ok(best <= limit, `${what}: ${lambda} by ${best}`);
        const group = got.vectors.filter((_, i) => abs(sub(got.eigenvalues[i], lambda)) <= 10 * limit);
        assert.equal(group[0].length, expected.vectors[k].length, what);
        const angle = group.length < copies ? 0 : distance(expected.vectors[k], group);
        assert.ok(angle <= VECTORS, `${what}: vector of ${lambda} by ${angle}`);
        count++;
        worstValue = Math.max(worstValue, best);
        worstVector = Math.max(worstVector, angle);
    });
}
const methods = ["krylov", "lanczos"];
const solver = async (method, options = {}) => {
    const s = await createEigenSolver(module, { method: methods[method], ...options });
    s.setTolerance(1e-10);
    return s;
};

// Pencils and residuals.
for (const kind of [1, 2]) for (const l of rows(kind)) {
    const system = systems.get(l.next()), scaleConstraints = l.flag(), scaling = l.next();
    const pencil = await eigenPencil(module, system, { damped: kind === 2, scaleConstraints });
    close([pencil.scaling], [scaling], "scaling");
    sameMatrix(pencil.a, l.matrix(), "A");
    sameMatrix(pencil.b, l.matrix(), "B");
    l.end();
}
for (const l of rows(3)) {
    const system = systems.get(l.next()), n = system.size, m = system.constraints;
    const modes = size => ({ eigenvalues: [0, 1, 2].map(j => [-0.4 * (j + 1), 0.3 * j]),
        vectors: [0, 1, 2].map(j => Array.from({ length: size }, (_, i) => [Math.cos(0.7 * i + j), Math.sin(0.3 * i * j)])) });
    const pencil = await eigenPencil(module, system);
    close([await maxEigenResidual(module, pencil, modes(n + m)), await maxEigenResidual(module, system, modes(n + m)),
        await maxEigenResidual(module, system, modes(2 * n + m), { damped: true })], l.list(3), "residuals");
    await assert.rejects(maxEigenResidual(module, pencil, modes(n)));
}

// Solves.
for (const l of rows(4)) {
    const method = l.next(), s = l.next(), scaleConstraints = l.flag(), positionsOnly = l.flag();
    const requests = l.list(l.next(), () => [l.next(), l.next() / TAU]), expected = l.modes(), system = systems.get(s);
    l.end();
    const what = `solveUndampedGeneralized ${method} ${s}`, copies = s === 11 ? 2 : 1;
    const eigen = await solver(method), options = { requests, scaleConstraints, positionsOnly };
    if (!expected) {
        assert.throws(() => eigen.solveUndampedGeneralized(system, options), what);
        continue;
    }
    const got = eigen.solveUndampedGeneralized(system, options);
    sameModes(got, expected, copies, what);
    if (!positionsOnly) assert.ok(await maxEigenResidual(module, system, got) < 1e-8);
    if (requests.length === 1) sameModes(eigen.solveUndamped(system, options), expected, copies, what);
}
for (const l of rows(5)) {
    const method = l.next(), s = l.next(), damped = l.flag(), uniquify = l.flag(), clip = l.next();
    const requests = l.list(l.next(), () => [l.next(), l.complex()]), expected = l.modes();
    l.end();
    const pencil = await eigenPencil(module, systems.get(s), { damped, scaleConstraints: false });
    const got = (await solver(method)).solveEigenProblem(pencil, requests, { uniquify, clip });
    sameModes(got, expected, s === 11 ? 2 : 1, `solveEigenProblem ${method} ${s}`);
    if (!clip) assert.ok(await maxEigenResidual(module, pencil, got) < 1e-8);
}

// Operators and the Krylov-Schur counters.
for (const l of rows(6)) {
    const system = systems.get(l.next()), shift = l.complex(), n = system.size, m = system.constraints;
    const pencil = await eigenPencil(module, system, { scaleConstraints: false }), u = trial(n), lambda = [-0.2, 0.1];
    const check = (got, what) => close(got, l.vector(got.length), what);
    const generic = await createEigenOperator(module, pencil, { kind: "shiftInvert", shift });
    check(generic.apply(trial(n + m)), "shiftInvert");
    assert.throws(() => generic.apply(u));
    assert.throws(() => generic.multipliers(lambda, u));
    const linear = await createEigenOperator(module, system, { shift });
    check(linear.apply(u), "constrained");
    check(linear.multipliers(lambda, u), "multipliers");
    const quadratic = await createEigenOperator(module, system, { kind: "quadratic", shift, g: 1.5 });
    check(quadratic.apply(trial(2 * n)), "quadratic");
    check(quadratic.multipliers(lambda, u), "quadratic multipliers");
    const constrained = await createEigenOperator(module, system, { kind: "system", factors: [shift, [0, 0], [2, 0]] });
    const { positions, multipliers } = constrained.apply(u);
    check(positions, "positions");
    check(multipliers, "system multipliers");
    l.end();
}
const diagonal = values => values.map((v, i) => [i, i, v]);
await assert.rejects(createEigenOperator(module, { size: 2, a: diagonal([1, 2]), b: diagonal([1, 1]) }, { kind: "shiftInvert", shift: [1, 0] }));
for (const l of rows(7)) {
    const s = l.next(), system = systems.get(s), shift = l.complex();
    const requested = l.next(), subspace = l.next(), rigid = l.flag(), maxIterations = l.next();
    const [converged, found, iterations, missed, complete] = l.list(5), values = l.vector(found);
    l.end();
    const op = await createEigenOperator(module, system, { shift });
    // The rigid-body mode of the free chain with equal masses.
    const leftOut = rigid ? [Array.from({ length: system.size }, () => [1 / Math.sqrt(system.size), 0])] : [];
    const got = op.largestEigenvalues(trial(system.size), { count: requested, subspace, maxIterations, tolerance: 1e-8, leftOut });
    assert.deepEqual([Number(got.converged), got.eigenvalues.length, got.iterations, got.missed], [converged, found, iterations, missed]);
    assert.ok(Math.abs(got.completeMagnitude / complete - 1) < (converged ? 1e-6 : 0.05));
    got.eigenvalues.forEach((v, k) => assert.ok(abs(sub(v, values[k])) <= 1e-7 * abs(values[k])));
    assert.throws(() => op.largestEigenvalues(trial(system.size), { count: 5, subspace: 3 }));
}

// Modal problems and rigid-body shifts.
for (const l of rows(8)) {
    const system = systems.get(l.next()), p = await createModalProblem(module, system, { scaleConstraints: l.flag() });
    assert.deepEqual([p.numCoordinates(), p.numConstraints(), p.numMasses()], l.list(3));
    close([p.frequencyLimit()], [l.next()], "frequencyLimit");
    for (const name of ["massMatrix", "stiffnessMatrix", "constraintJacobian", "scaledDamping"]) sameMatrix(p[name](), l.matrix(), name);
    assert.equal(p.isFactorized(0.3), l.flag());
    p.factorize(0.3);
    assert.deepEqual([p.isFactorized(0.3), p.isFactorized(0.4), p.shift()], [l.flag(), l.flag(), l.next()]);
    p.clearFactorization();
    assert.equal(p.isFactorized(0.3), l.flag());
    l.end();
}
for (const l of rows(9)) {
    const s = l.next(), p = await createModalProblem(module, systems.get(s)), r = p.findRigidBodyModes();
    const [modes, first, rounding, n] = l.list(4), near = (a, b, f) => a < f * b && b < f * a;
    assert.equal(r.count, modes);
    assert.ok(Math.abs(r.firstElasticFrequency / first - 1) < 1e-5 && near(r.roundingError, rounding, 10));
    l.list(n);
    for (let k = 0; k < 3; k++) {
        const [w2, distance, shift] = l.list(3);
        assert.ok(near(r.shiftDistance(w2), distance, 10) && Math.abs(r.shift(w2) - shift) <= 1e-5 * Math.max(shift, 1e-3));
    }
    assert.ok(Math.abs(p.shift() / l.next() - 1) < 1e-5);
    l.end();
}

// Settings, timers, text.
{
    const [, tolerance, iterations, verbose, changed, limit] = rows(10)[0].values;
    let ns = 0n;
    const s = await createEigenSolver(module, { now: () => (ns += 1000n) });
    assert.deepEqual([s.tolerance(), s.maxIterations(), Number(s.isVerbose())], [tolerance, iterations, verbose]);
    for (const bad of [() => s.setTolerance(0), () => s.setMaxIterations(0), () => s.setVerbose(1), () => s.setMaxIterations(2e6)]) assert.throws(bad);
    s.setTolerance(changed);
    s.setMaxIterations(limit);
    assert.deepEqual([s.tolerance(), s.maxIterations()], [changed, limit]);
    const system = systems.get(1), requests = [[4, 0.3 / TAU]], micro = v => Math.round(v * 1e6);
    assert.equal(s.rigidBodyModes(), null);
    s.solveUndamped(system, { requests });
    assert.deepEqual(Object.values(s.times()).map(micro), [0, 1, 1, 1]);
    s.solveUndampedGeneralized(system, { requests });
    assert.deepEqual(Object.values(s.times()).map(micro), [1, 2, 2, 2]);
    for (const part of (await load("solver-eigen.txt")).split("@@ ").slice(1)) {
        const [name, ...lines] = part.split("\n"), [method, id] = name.split(" ").map(Number);
        const eigen = await solver(method);
        eigen.setVerbose(true);
        eigen.solveUndamped(systems.get(id), { requests: id === 1 ? [[3, 0.5 / TAU], [3, 0.9 / TAU]] : requests, positionsOnly: true });
        assert.equal(eigen.log(), lines.join("\n"));
        assert.equal(eigen.rigidBodyModes().count, Number(id === 3));
    }
    for (const l of rows(11)) {
        const eigen = await solver(l.next()), values = l.vector(4);
        close(eigen.naturalFrequencies(values), l.list(4), "naturalFrequencies");
    }
    const lanczos = await solver(1);
    assert.throws(() => lanczos.solveQuadratic(system, { requests }));
    const pencil = { size: 9, a: system.stiffness, b: system.mass };
    assert.throws(() => lanczos.solveEigenProblem(pencil, [[2, [0, 1]]]));
    assert.throws(() => lanczos.solveEigenProblem(pencil, [[101, [0, 0]]]));
    assert.throws(() => s.solveEigenProblem(pencil, [[2, [0, 0]]], { clip: 10 }));
    s.setSortRitzPairs(false);
    const far = s.solveEigenProblem(pencil, [[3, [3, 0]]]).eigenvalues.map(z => abs(sub(z, [3, 0])));
    assert.deepEqual(far, far.slice().sort((a, b) => a - b));
    const damped = s.solveQuadratic(system, { requests });
    assert.ok(await maxEigenResidual(module, system, damped, { damped: true }) < 1e-7);
}
console.log(`solver_eigen.mjs: ${count} modes, eigenvalues within ${worstValue}, vectors within ${worstVector}`);

// The static helpers, as in solver_eigen.rs: counts, a placed block, sorted indices, and refused calls.
{
    const q = { rows: 2, cols: 3, entries: [[0, 0, 1], [0, 2, 2], [1, 1, 3]] };
    assert.deepEqual(await countNonZerosForEachRow(module, q, [1, 1, 1, 1, 1], 2), [1, 1, 3, 2, 1]);
    assert.deepEqual(await countNonZerosForEachRow(module, q, [1, 2, 1, 1, 1], 1, { transposed: true }), [1, 3, 2, 2, 1]);
    await assert.rejects(countNonZerosForEachRow(module, q, [0, 0, 0, 0, 0], 4));
    const target = { rows: 3, cols: 3, entries: [[0, 0, 5], [2, 2, 7], [1, 2, 9]] };
    const h = { rows: 2, cols: 2, entries: [[0, 0, 1], [1, 1, 2], [0, 1, -3]] };
    assert.deepEqual((await placeMatrix(module, target, h, 1, 1, 2)).entries, [[0, 0, 5], [1, 1, 2], [1, 2, -6], [2, 2, 4]]);
    await assert.rejects(placeMatrix(module, target, h, 2, 1));
    await assert.rejects(placeMatrix(module, target, h, 0, 0, NaN));
    assert.deepEqual(await permutationOrder(module, [3, 1, 2, 1]), [1, 3, 2, 0]);
    console.log("ChGeneralizedEigenSolverBase helpers: counts, placement and order match");
}

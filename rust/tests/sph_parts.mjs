// Single functions of the SPH solver through WebAssembly against the kernels of the C++ solver
// (src/tests/rust/sph-parts.sh): the CSV of sph_parts.rs.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSph } from "../web/chrono.mjs";
import { neighbors, replay, rows } from "./common/sph_replay.mjs";

const module = await WebAssembly.compile(await readFile(process.argv[2]));
const sph = await createSph(module);
const data = rows(await readFile(new URL("sph-parts.csv", import.meta.url), "utf8"));
const tagged = tag => data.filter(r => r[0] === tag).map(r => r.slice(1));
// Relative to max(1, |reference|), as in the native replay.
const main = replay(1e-11);
const KERNELS = ["quadratic", "cubic", "quintic", "wendland"];
const rejects = (f, what) => assert.throws(f, undefined, what);

const SIZE = 24;
const scene = c => {
    const [, kernel, h, hMultiplier, d0Multiplier, restDensity, , minDistance, period, dt, omega, k, n, tau0, muMax] =
        tagged(70)[c];
    const parameters = { kernel: KERNELS[kernel], h, hMultiplier, d0Multiplier, restDensity, minDistance, periods: [period, 0, 0], dt, omega,
        sweeps: 2, law: { k, n, tau0, muMax }, compiledQuirks: true };
    const markers = tagged(71).filter(r => r[0] === c).map(r => ({
        position: r.slice(2, 5), velocity: r.slice(5, 8), density: r[8], pressure: r[9], viscosity: r[10], code: r[11],
        tauDiagonal: r.slice(12, 15), tauOffDiagonal: r.slice(15, 18), predicted: r.slice(18, 21), vectorRhs: r.slice(21, 24), rhs: r[SIZE],
    }));
    const lists = neighbors(sph, markers, parameters);
    const matrix = lists.list.map((j, e) => lists.start.includes(e) ? 5 : (j % 3 - 1) / 10);
    return { parameters, markers, lists, matrix };
};

for (let c = 0; c < 3; c++) {
    const { parameters, markers, lists, matrix } = scene(c);
    const out = sph.implicitKernels(parameters, markers, lists, matrix);
    const plain = sph.implicitKernels({ ...parameters, law: null, compiledQuirks: false }, markers, lists, matrix);
    const each = (tag, f) => {
        const own = tagged(tag).filter(r => r[0] === c);
        assert.ok(own.length > 0);
        for (const r of own) f(out.markers[r[1]], r.slice(2), r[1]);
    };
    each(72, (m, r, i) => {
        assert.equal(m.sum === null, markers[i].code === -2);
        main.all(m.sum ? [m.sum.density, m.sum.volume] : [markers[i].density, 1e-3], r, "calcRho_kernel");
    });
    const entries = tagged(73).filter(r => r[0] === c);
    assert.equal(entries.length, out.entries.length);
    entries.forEach((r, e) => {
        const { gradient, laplacian, value } = out.entries[e];
        main.all([...gradient, laplacian, value], r.slice(2), "Function_Gradient_Laplacian_Operator");
    });
    each(74, (m, r) => main.all([...m.tensors.G, ...m.tensors.normal], r, "calcNormalizedRho_Gi_fillInMatrixIndices"));
    each(75, (m, r) => main.all(m.A, r, "calc_A_tensor"));
    each(76, (m, r) => {
        assert.equal(m.L !== null, r[0] === 1);
        if (m.L) main.all(m.L, r.slice(1), "calc_L_tensor");
    });
    each(77, (m, r, i) => main.all([plain.markers[i].flow.viscosity, m.flow.viscosity, m.flow.strainRate, m.flow.shearStress], r,
        "Viscosity_correction"));
    each(78, ({ update: u }, r) => {
        assert.equal(u.meanVelocity !== null, r[3] === 1);
        main.all([u.density, u.pressure, u.viscosity, r[3], ...(u.meanVelocity ?? [0, 0, 0]), ...u.xsph], r, "UpdateDensity");
    });
    assert.ok(out.markers.some((m, i) => Math.abs(m.update.density - plain.markers[i].update.density) > 1e-3));
    each(79, (m, r, i) => main.all([markers[i].code <= -2 ? -7 : m.initial.pressure, ...m.initial.velocity], r, "Initialize_Variables"));
    each(80, (m, r) => main.all([...m.vectorSolution, m.solution], r.slice(0, 4), "Jacobi_SOR_Iter"));
    const largest = k => Math.max(...tagged(80).filter(r => r[0] === c).map(r => r[k]));
    main.all([out.vectorResidual, out.residual], [largest(6), largest(7)], "Update_AND_Calc_Res");
    const fluid = markers.filter(m => m.code < 0).length;
    main.all([out.meanRhs, out.leastPressure, out.densityError * fluid * 1000], tagged(81)[c].slice(1), "reductions");
    each(82, (m, r) => main.all([m.constrainedRhs, m.clampedPressure], r, "my_Functor"));
}

// The other forms of Function_Gradient_Laplacian_Operator.
{
    const forms = [{}, { gradientType: 1, laplacianType: 1 }, { gradientType: 2, laplacianType: 2 }, { gradientType: 3 }, { corrected: true }];
    const seen = [0, 0, 0, 0, 0];
    for (let c = 0; c < 3; c++) {
        const { parameters, markers, lists, matrix } = scene(c);
        const result = forms.map(f => sph.implicitOperators(parameters, markers, lists, f));
        for (const [own, f, e, finite, ...row] of tagged(92)) {
            if (own !== c) continue;
            const entry = result[f][e];
            assert.equal(entry !== null, finite === 1);
            if (!entry) continue;
            seen[f]++;
            main.all([...entry.gradient, entry.laplacian], row, "Function_Gradient_Laplacian_Operator");
        }
        const plain = sph.implicitKernels(parameters, markers, lists, matrix).entries;
        result[0].forEach((entry, e) => assert.deepEqual(entry, { gradient: plain[e].gradient, laplacian: plain[e].laplacian }));
        rejects(() => sph.implicitOperators(parameters, markers, lists, { gradientType: 4 }));
        rejects(() => sph.implicitOperators(parameters, markers, lists, { laplacianType: 3 }));
        rejects(() => sph.implicitOperators(parameters, markers.slice(1), lists));
    }
    assert.ok(seen.slice(1).every(n => n > 1000));
}

{
    const { parameters, markers, lists, matrix } = scene(0);
    const run = (p = {}, m = markers, l = lists, a = matrix) => sph.implicitKernels({ ...parameters, ...p }, m, l, a);
    const before = JSON.stringify(run());
    rejects(() => run({ h: 0 }), "kernel length");
    rejects(() => run({ kernel: "gauss" }), "kernel name");
    rejects(() => run({ sweeps: 1001 }), "sweeps");
    rejects(() => run({ numFluid: markers.length + 1 }), "fluid count");
    rejects(() => run({ numFluid: 0 }), "no fluid");
    rejects(() => run({ law: { k: 1, n: 1, tau0: 1, muMax: 0 } }), "viscosity cap");
    rejects(() => run({}, markers.slice(1)), "markers");
    rejects(() => run({}, markers, { ...lists, list: lists.list.map(() => 0) }), "lists");
    rejects(() => run({}, markers, lists, matrix.slice(1)), "matrix");
    assert.equal(JSON.stringify(run()), before);
}

// The largest block: 2^14 markers with 2^17 list entries; one entry or marker more is refused.
{
    const own = await WebAssembly.instantiate(module, {});
    const w = own.exports, n = 16384, m = 131072;
    const fill = (n, m) => {
        const size = 18 + 23 * n + n + 1 + 2 * m, at = w.mesh_values(size) >>> 0;
        assert.ok(at > 0);
        const v = new Float64Array(w.memory.buffer, at, size);
        v.set([1, 0.012, 2, 1.2, 1000, 0.01, 0, 0, 0, 1e-3, 1, 1, n, 0, 0, 1, 0, 1]);
        const start = Array.from({ length: n + 1 }, (_, i) => Math.floor(i * m / n));
        for (let i = 0; i < n; i++) {
            v.set([i % 32 * 0.01, (i >> 5) % 32 * 0.01, (i >> 10) * 0.01, 0, 0, 0, 1000, 0, 0.001, -1], 18 + 23 * i);
            for (let e = start[i]; e < start[i + 1]; e++) {
                v[18 + 24 * n + 1 + e] = (i + e - start[i]) % n;
                v[18 + 24 * n + 1 + m + e] = 1;
            }
        }
        v.set(start, 18 + 23 * n);
        return w.sph_isph_kernels(n, 0);
    };
    assert.equal(fill(n, m), 73 * n + 5 * m + 5);
    assert.ok(w.memory.buffer.byteLength < 96 * 2 ** 20, `${w.memory.buffer.byteLength}`);
    assert.equal(fill(n, m + 1), 0);
    assert.equal(fill(n + 1, m), 0);
}

for (const r of tagged(83)) {
    const parameters = { kernel: KERNELS[r[0]], h: r[1], markerMass: r[2], volume0: 8e-6, restDensity: 1000, soundSpeed: 10 };
    const pair = { G: r.slice(3, 12), L: r.slice(12, 21), separation: r.slice(21, 24), fA: r[24], fB: r[25], densityB: r[26] };
    const { gradient, laplacian } = sph.pairOperators(parameters, pair);
    main.all([...gradient, ...laplacian], r.slice(27), "GradientOperator and LaplacianOperator");
    rejects(() => sph.pairOperators(parameters, { ...pair, densityB: 0 }));
    rejects(() => sph.pairOperators(parameters, { ...pair, G: [1] }));
}
for (const r of tagged(84)) {
    const parameters = {
        kernel: KERNELS[r[0]], viscosity: ["laminar", "unilateral", "bilateral"][r[1]], deltaSph: r[2] === 1, h: r[3], markerMass: r[4], soundSpeed: r[5],
        densityDelta: r[6], minDistance: r[7], artificialViscosity: r[8], d0: r[9], restDensity: 1700, shearModulus: 1e5, bulkModulus: 1e5, poisson: 0,
        muS: 0, mu2: 0, i0: 0, diameter: 0,
    };
    const marker = k => ({ velocity: r.slice(k, k + 3), density: r[k + 3], pressure: r[k + 4], code: r[k + 5], tauDiagonal: r.slice(k + 6, k + 9),
        tauOffDiagonal: r.slice(k + 9, k + 12) });
    const pair = sph.crmPairRate(parameters, r.slice(10, 13), marker(13), marker(25), 0.01);
    main.all([...pair.acceleration, pair.densityRate, pair.maxVelocityDifference], r.slice(37), "CrmCalcDvDt_D");
    rejects(() => sph.crmPairRate(parameters, [0, 0, 0], marker(13), marker(25)));
}

let dropped = 0, complex = 0;
for (const [a, b, c, d, ...x] of tagged(85)) {
    main.all(sph.cubicSolve(a, b, c, d, { compiledQuirks: true }), x, "CubicSolve");
    const roots = sph.cubicSolve(a, b, c, d);
    if (!roots) { complex++; continue; }
    if (x.every(v => v === 0)) dropped++;
    // The cosines carry an error in proportion to the largest root: the terms of the polynomial at that size.
    const top = Math.max(...roots.map(Math.abs));
    const size = Math.abs(a * top ** 3) + Math.abs(b * top * top) + Math.abs(c * top) + Math.abs(d);
    for (const y of roots) assert.ok(Math.abs(((a * y + b) * y + c) * y + d) < 1e-14 * size);
}
assert.ok(complex === 2 && dropped > 15);
assert.equal(sph.cubicSolve(0, 1, 1, 1), null);
rejects(() => sph.cubicSolve(1, NaN, 1, 1));
for (const r of tagged(86)) {
    const p = r.slice(0, 3), q = r.slice(3, 6), dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    main.all(sph.cubicEigen(p, q, { compiledQuirks: true }), r.slice(6), "CubicEigen");
    const v = sph.cubicEigen(p, q);
    assert.ok(Math.abs(dot(v, p)) < 1e-14 && Math.abs(dot(v, q)) < 1e-14);
}
assert.equal(sph.cubicEigen([1, 2, 3], [2, 4, 6]), null);
for (const r of tagged(87)) main.close(sph.modifyPressure(r[0], r.slice(1, 4), r.slice(4, 7), r.slice(7, 10)), r[10], "modifyPressure");

// Copies between the original and the sorted arrays.
{
    const { markers } = scene(0), n = markers.length, index = tagged(90), order = index.map(r => r[1]);
    sph.indexOfIndex(order, index[0][4], index[0][5]).forEach((x, k) => assert.deepEqual([x.index, Number(x.wall)], index[k].slice(2, 4)));
    const columns = [m => m.position, m => m.velocity, m => [m.density, m.pressure, m.viscosity, m.code], m => m.tauDiagonal, m => m.tauOffDiagonal];
    const sorted = columns.map(f => sph.reorderMarkers(order, markers.map(f)));
    for (const r of tagged(88)) {
        const got = sorted.slice(0, r[0] === 1 ? 5 : 3).flatMap(s => s[r[1]]);
        assert.deepEqual(got, r.slice(3, 3 + got.length));
    }
    const codes = sorted[2].map(s => s[3]), expected = tagged(89);
    const groups = ["fluid", "solid", "boundary", "nonFluid", "nonSolid", "nonBoundary", "all"];
    const arrays = sorted.map((s, c) => s.map(v => v.map((x, k) => c === 2 && k === 3 ? x : 2 * x)));
    arrays.push(order.map((_, k) => [k, k + 1, k + 2, k + 3]), order.map((_, k) => [-k, -k - 1, -k - 2, -k - 3]));
    groups.forEach((group, g) => {
        let at = 2;
        for (const s of arrays) {
            const original = s.map(v => v.map(() => -1)), width = s[0].length;
            const out = sph.copySortedToOriginal(group, { codes, order, sorted: s, original, active: n - 5 });
            out.forEach((v, i) => main.all(v, expected[g * n + i].slice(at, at + width), `${group} ${i}`));
            at += width;
        }
    });
    const original = sorted[0];
    rejects(() => sph.copySortedToOriginal("walls", { codes, order, sorted: sorted[0], original }));
    rejects(() => sph.copySortedToOriginal("all", { codes, order, sorted: sorted[0], original, active: n + 1 }));
    rejects(() => sph.copySortedToOriginal("all", { codes, order: order.map(() => n), sorted: sorted[0], original }));
    rejects(() => sph.reorderMarkers(order.map(() => n), original));
    rejects(() => sph.reorderMarkers(order, original.slice(1)));
    rejects(() => sph.indexOfIndex([-1], 1, 1));
}

for (const [kind, ...r] of tagged(91)) {
    const local = r.slice(24), take = (k, n) => Array.from({ length: n }, (_, j) => r.slice(k + 3 * j, k + 3 * j + 3));
    if (kind === 0) continue; // a fixed wall has no motion and no call
    const body = { rot: r.slice(0, 4), velocity: r.slice(4, 7), acceleration: r.slice(7, 10), angularVelocity: r.slice(10, 13),
        angularAcceleration: r.slice(13, 16) };
    const from = kind === 1 ? body : { nodeVelocities: take(0, kind), nodeAccelerations: take(9, kind) };
    const { velocity, acceleration } = sph.prescribedMotion(from, local, { compiledQuirks: true });
    main.all([...velocity, ...acceleration], r.slice(18, 24), "BCE_Vel_Acc");
    if (kind === 2) assert.deepEqual(sph.prescribedMotion(from, [1, 0, 0]).velocity, from.nodeVelocities[1]);
    rejects(() => sph.prescribedMotion(kind === 1 ? { ...body, rot: [1] } : { ...from, nodeVelocities: take(0, 1) }, local));
}
console.log(`sph_parts: largest error ${main.largest().toExponential(2)}`);

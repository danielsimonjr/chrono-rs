// Run from the repository root after building the Wasm module. Replays sph-crm.csv
// through the Wasm exports with the tolerance of the native replay:
// |value - reference| <= 1e-11 max(1, |reference|). Flags and counts are exact.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSph } from "../web/chrono.mjs";
import { replay, rows as parse } from "./common/sph_replay.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const sph = await createSph(module);
const rows = parse(await readFile(new URL("sph-crm.csv", import.meta.url), "utf8"));
const { close, all, largest } = replay(1e-11);
const RHEOLOGY = ["mu_of_i", "mcc"], VISCOSITY = ["laminar", "unilateral", "bilateral"];
const KERNEL = ["quadratic", "cubic", "quintic", "wendland"], LAW = ["constant", "linear", "nonlinear"];
const parameters = r => ({
    rheology: RHEOLOGY[r[2]], viscosity: VISCOSITY[r[3]], kernel: KERNEL[r[4]], deltaSph: r[5] !== 0, d0: r[6], h: r[7],
    hMultiplier: r[8], markerMass: r[9], restDensity: r[10], soundSpeed: r[11], densityDelta: r[12], minDistance: r[13],
    artificialViscosity: r[14], shearModulus: r[15], bulkModulus: r[16], poisson: r[17], muS: r[18], mu2: r[19], i0: r[20],
    diameter: r[21], cohesion: r[22], mccM: r[23], mccKappa: r[24], mccLambda: r[25], freeSurfaceThreshold: r[26],
    gravity: r.slice(27, 30), bodyForce: r.slice(30, 33),
});
const cases = [];
for (const r of rows) {
    const c = cases[r[1]];
    if (r[0] === 19) cases[r[1]] = { parameters: parameters(r), markers: [], start: [], list: [], rates: [] };
    else if (r[0] === 21) {
        c.markers.push({
            position: r.slice(3, 6), velocity: r.slice(6, 9), density: r[9], pressure: r[10], viscosity: r[11], code: r[12],
            tauDiagonal: r.slice(13, 16), tauOffDiagonal: r.slice(16, 19), consolidation: r.slice(19, 22),
        });
    }
}
// The neighbor list of a marker: the marker, then every other marker closer than the support radius.
for (const c of cases) {
    const radius = c.parameters.hMultiplier * c.parameters.h;
    c.markers.forEach((a, i) => {
        c.start.push(c.list.length);
        c.list.push(i);
        c.markers.forEach((b, j) => {
            const d = a.position.map((x, k) => x - b.position[k]);
            if (j !== i && d[0] * d[0] + d[1] * d[1] + d[2] * d[2] < radius * radius) c.list.push(j);
        });
    });
    c.start.push(c.list.length);
}

const seen = new Set();
for (const r of rows) {
    seen.add(r[0]);
    const what = `tag ${r[0]}: ${r.slice(0, 6)}`;
    if (r[0] === 20) {
        const c = cases[r[1]];
        c.computed ??= sph.crmRates(c.parameters, c.markers, c);
        const got = c.computed[r[2]];
        c.rates[r[2]] = r;
        all([...got.acceleration, got.densityRate, ...got.stressRateDiagonal, ...got.stressRateOffDiagonal, got.volumetricRate],
            r.slice(3, 14), what);
        assert.equal(got.freeSurface, r[14] === 1, what);
        all([got.positionDivergence, got.courantStep, got.accelerationStep], r.slice(15, 18), what);
    } else if (r[0] === 23) {
        const c = cases[r[1]], m = c.markers[r[2]], q = c.rates[r[2]];
        const got = sph.crmStressStep(c.parameters, {
            dt: r[3], closeToSurface: r[4] === 1, rateDiagonal: q.slice(7, 10), rateOffDiagonal: q.slice(10, 13), densityRate: q[6],
            tauDiagonal: m.tauDiagonal, tauOffDiagonal: m.tauOffDiagonal, density: m.density, pressure: m.pressure,
            consolidation: [m.consolidation[0], q[13], m.consolidation[2]],
        });
        assert.equal(got.failed, r[16] === 1, what);
        all([...got.tauDiagonal, ...got.tauOffDiagonal, got.density, got.pressure, ...got.consolidation], r.slice(5, 16), what);
    } else if (r[0] === 24) {
        const got = sph.crmStressStep(cases[r[1]].parameters, {
            dt: r[2], closeToSurface: r[3] === 1, rateDiagonal: r.slice(4, 7), rateOffDiagonal: r.slice(7, 10), densityRate: r[10],
            tauDiagonal: r.slice(11, 14), tauOffDiagonal: r.slice(14, 17), density: r[17], pressure: r[18], consolidation: r.slice(19, 22),
        });
        assert.equal(got.failed, r[33] === 1, what);
        all([...got.tauDiagonal, ...got.tauOffDiagonal, got.density, got.pressure, ...got.consolidation], r.slice(22, 33), what);
    } else if (r[0] === 26) close(sph.strainRate(r.slice(1, 4), r.slice(4, 7), r.slice(7, 10)), r[10], what);
    else if (r[0] === 27) close(sph.tensorNorm(r.slice(1, 10)), r[10], what);
    else if (r[0] === 28) close(sph.symmetricTensorNorm(r.slice(1, 4), r.slice(4, 7)), r[7], what);
    else if (r[0] === 29) close(sph.inertiaNumber(r[1], r[2], r[3], r[4]), r[5], what);
    else if (r[0] === 30) close(sph.frictionCoefficient(LAW[r[1]], r[2], { muS: r[3], mu2: r[4], i0: r[5], b: r[6] }), r[7], what);
    else if (r[0] === 31) close(sph.effectiveViscosity(r[1], r[2], r[3], r[4], { upstream: true }), r[5], what);
    else if (r[0] === 32) close(sph.herschelBulkleyStress(r[1], r[2], r[3], r[4]), r[5], what);
    else if (r[0] === 33) close(sph.herschelBulkleyViscosity(r[1], r[2], r[3], r[4], r[5]), r[6], what);
}
console.log(`largest error of ${rows.length} rows: ${largest().toExponential()}`);
assert.deepEqual([...seen].sort((a, b) => a - b), [19, 20, 21, 23, 24, 26, 27, 28, 29, 30, 31, 32, 33]);

// The documented cap: mu_I max(p, 0) / rate, at most mu_max.
assert.equal(sph.effectiveViscosity(1, 100, 0.5, 10), 10);
assert.equal(sph.effectiveViscosity(1, 4, 0.5, 10), 2);
assert.equal(sph.effectiveViscosity(1, 4, 0.5, 10, { upstream: true }), 10);

const good = cases[0].parameters;
const body = { dt: 1e-4, rateDiagonal: [0, 0, 0], rateOffDiagonal: [0, 0, 0], densityRate: 0, tauDiagonal: [-1, -1, -1], tauOffDiagonal: [0, 0, 0], density: 1700, pressure: 1, consolidation: [1000, 0, 1.5] };
assert.equal(sph.crmStressStep(good, body).failed, false);
// IsFinite of the error flag: a finite stress and rate whose sum overflows.
assert.equal(sph.crmStressStep(good, { ...body, dt: 1, rateOffDiagonal: [0, 1.7e308, 0], tauOffDiagonal: [0, 1.7e308, 0] }).failed, true);
for (const call of [
    () => sph.crmStressStep({ ...good, h: 0 }, body), () => sph.crmStressStep({ ...good, rheology: "plastic" }, body),
    () => sph.crmStressStep(good, { ...body, dt: 0 }), () => sph.crmStressStep(good, { ...body, tauDiagonal: [NaN, 0, 0] }),
    () => sph.crmStressStep(good, { ...body, closeToSurface: 1 }), () => sph.crmRates(good, [], { start: [0], list: [0] }),
    () => sph.crmRates(good, cases[0].markers, { start: [0], list: [0] }),
    () => sph.crmRates(good, cases[0].markers.slice(0, 1), { start: [0, 1], list: [5] }),
    () => sph.frictionCoefficient("cubic", 1, { muS: 1, mu2: 1, i0: 1 }), () => sph.tensorNorm([1, 2, 3]),
]) {
    assert.throws(call, RangeError);
}

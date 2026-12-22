// Run from the repository root after building the Wasm module. Replays sph-cfd.csv through the
// Wasm exports with the tolerance of the native replay: |value - reference| <= 1e-11 max(1, |reference|).
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSph } from "../web/chrono.mjs";
import { replay, rows as parse } from "./common/sph_replay.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const sph = await createSph(module);
const rows = parse(await readFile(new URL("sph-cfd.csv", import.meta.url), "utf8"));
const { close, all, largest } = replay(1e-11);
const KERNEL = ["quadratic", "cubic", "quintic", "wendland"], VISCOSITY = ["laminar", "unilateral"];
const cases = [];
for (const r of rows) {
    if (r[0] === 50) {
        cases[r[1]] = {
            parameters: {
                kernel: KERNEL[r[2]], viscosity: VISCOSITY[r[3]], deltaSph: r[4] === 1, consistentGradient: r[5] === 1,
                consistentLaplacian: r[6] === 1, h: r[7], hMultiplier: r[8], markerMass: r[9], volume0: r[10], restDensity: r[11],
                viscosityCoefficient: r[12], soundSpeed: r[13], densityDelta: r[14], minDistance: r[15], artificialViscosity: r[16],
                freeSurfaceThreshold: r[17], gravity: r.slice(18, 21), bodyForce: r.slice(21, 24), periods: r.slice(24, 27),
            },
            markers: [], start: [], list: [],
        };
    } else if (r[0] === 51) {
        cases[r[1]].markers.push({ position: r.slice(3, 6), velocity: r.slice(6, 9), density: r[9], pressure: r[10], viscosity: r[11], code: r[12] });
    }
}
// The neighbor list of a marker: the marker, then every other marker closer than the support radius,
// measured with the periodic distance.
for (const c of cases) {
    const { h, hMultiplier, minDistance, periods } = c.parameters;
    const radius = hMultiplier * h;
    c.markers.forEach((a, i) => {
        c.start.push(c.list.length);
        c.list.push(i);
        c.markers.forEach((b, j) => {
            if (j === i) return;
            const { separation: d } = sph.distance(a.position, b.position, { periods, minDistance: minDistance * h });
            if (d[0] * d[0] + d[1] * d[1] + d[2] * d[2] < radius * radius) c.list.push(j);
        });
    });
    c.start.push(c.list.length);
}
const seen = new Set();
let singular = 0;
for (const r of rows) {
    seen.add(r[0]);
    const what = `tag ${r[0]}: ${r.slice(0, 5)}`;
    const c = cases[r[1]];
    if (r[0] === 52) {
        c.rates ??= sph.cfdRates(c.parameters, c.markers, c);
        const o = c.rates[r[2]];
        [...o.acceleration, o.densityRate].forEach((x, k) => close(x, r[3 + k], what));
        assert.equal(Number(o.freeSurface), r[7], what);
        [o.positionDivergence, o.courantStep].forEach((x, k) => close(x, r[8 + k], what));
        // The generator writes -1 for the infinite step of a fluid marker without acceleration.
        if (r[10] === -1) assert.equal(o.accelerationStep, Infinity, what);
        else close(o.accelerationStep, r[10], what);
    } else if (r[0] === 53) {
        c.corrections ??= sph.cfdCorrections(c.parameters, c.markers, c);
        const o = c.corrections[r[2]];
        all(o.gradient, r.slice(3, 12), what);
        // The flag is 0 where the C++ L is NaN (a singular 6x6 system).
        assert.equal(Number(o.laplacian !== null), r[12], what);
        if (o.laplacian === null) singular += 1;
        else all(o.laplacian, r.slice(13, 22), what);
    }
}
for (const tag of [50, 51, 52, 53]) assert.ok(seen.has(tag), `no rows with tag ${tag}`);
assert.equal(singular, 6);
// Rejections: bilateral viscosity, a missing neighbor offset and an index outside the markers.
const c = cases[0];
assert.throws(() => sph.cfdRates({ ...c.parameters, viscosity: "bilateral" }, c.markers, c));
assert.throws(() => sph.cfdRates(c.parameters, c.markers, { start: c.start.slice(1), list: c.list }));
assert.throws(() => sph.cfdRates(c.parameters, c.markers, { start: c.start, list: c.list.map(() => c.markers.length) }));
// Raw exports: a marker count whose readback size overflows 32 bits is a rejection, not a trap.
const { exports: wasm } = await WebAssembly.instantiate(module);
wasm.mesh_values(8);
for (const count of [2 ** 29, 2 ** 30, 2 ** 32 - 1]) {
    assert.equal(wasm.sph_gpu_rates(count), 0);
    assert.equal(wasm.sph_gpu_shifts(count), 0);
}
console.log(`sph-cfd: ${rows.length} rows, largest error ${largest()}`);

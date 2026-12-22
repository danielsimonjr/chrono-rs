// Run from the repository root after building the Wasm module. Replays sph-shifting.csv through the
// Wasm exports with the tolerance of the native replay: |value - reference| <= 1e-11 max(1, |reference|).
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSph } from "../web/chrono.mjs";
import { replay, rows as parse } from "./common/sph_replay.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const sph = await createSph(module);
const rows = parse(await readFile(new URL("sph-shifting.csv", import.meta.url), "utf8"));
const { all, largest } = replay(1e-11);
const KERNEL = ["quadratic", "cubic", "quintic", "wendland"];
const METHOD = [null, "ppst", "xsph", "ppst_xsph", "diffusion", "diffusion_xsph"];
const cases = [];
for (const r of rows) {
    if (r[0] === 60) {
        // The reference is the compiled code, which drops the XSPH term of diffusion_xsph.
        cases[r[1]] = {
            parameters: {
                method: METHOD[r[2]], kernel: KERNEL[r[3]], h: r[4], hMultiplier: r[5], d0: r[6], markerMass: r[7], minDistance: r[8],
                xsphEps: r[9], ppstPush: r[10], ppstPull: r[11], diffusionA: r[12], afsm: r[13], afst: r[14], dt: r[15],
                periods: r.slice(19, 22), compiledQuirks: true,
            },
            markers: [], start: [], list: [],
        };
    } else if (r[0] === 61) {
        cases[r[1]].markers.push({ position: r.slice(3, 6), velocity: r.slice(6, 9), density: r[9], pressure: r[10], viscosity: r[11],
            code: r[12], positionDivergence: r[13] });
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
for (const r of rows) {
    seen.add(r[0]);
    const what = `tag ${r[0]}: ${r.slice(0, 5)}`;
    const c = cases[r[1]];
    if (r[0] === 62) {
        c.shift ??= sph.shiftingVelocities(c.parameters, c.markers, c);
        all(c.shift[r[2]], r.slice(3, 6), what);
    } else if (r[0] === 63) {
        c.density ??= sph.reinitializedDensities(c.parameters, c.markers, c);
        all([c.density[r[2]], c.markers[r[2]].density], r.slice(3, 5), what);
    }
}
for (const tag of [60, 61, 62, 63]) assert.ok(seen.has(tag), `no rows with tag ${tag}`);
// The documented diffusion_xsph adds the XSPH velocity to the compiled result.
const c = cases[4];
const documented = sph.shiftingVelocities({ ...c.parameters, compiledQuirks: false }, c.markers, c);
assert.notDeepEqual(documented[0], c.shift[0]);
// Rejections: an unknown method, a zero step and a short offset list.
assert.throws(() => sph.shiftingVelocities({ ...c.parameters, method: "none" }, c.markers, c));
assert.throws(() => sph.shiftingVelocities({ ...c.parameters, dt: 0 }, c.markers, c));
assert.throws(() => sph.reinitializedDensities(c.parameters, c.markers, { start: c.start.slice(1), list: c.list }));
console.log(`sph-shifting: ${rows.length} rows, largest error ${largest()}`);

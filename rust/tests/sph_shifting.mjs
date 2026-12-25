// Run from the repository root after building the Wasm module. Replays sph-shifting.csv through the
// Wasm exports with the tolerance of the native replay: |value - reference| <= 1e-14 max(1, |reference|).
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSph } from "../web/chrono.mjs";
import { neighbors, replay, rows as parse } from "./common/sph_replay.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const sph = await createSph(module);
const rows = parse(await readFile(new URL("sph-shifting.csv", import.meta.url), "utf8"));
const { all, largest } = replay(1e-14);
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
            markers: [],
        };
    } else if (r[0] === 61) {
        cases[r[1]].markers.push({ position: r.slice(3, 6), velocity: r.slice(6, 9), density: r[9], pressure: r[10], viscosity: r[11],
            code: r[12], positionDivergence: r[13] });
    }
}
for (const c of cases) Object.assign(c, neighbors(sph, c.markers, c.parameters));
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
    } else if (r[0] === 64) {
        c.sums ??= sph.densitySums(c.parameters, c.markers, c);
        all([c.sums[r[2]].density, c.sums[r[2]].volume], r.slice(3, 5), what);
    }
}
for (const tag of [60, 61, 62, 63, 64]) assert.ok(seen.has(tag), `no rows with tag ${tag}`);
// The documented diffusion_xsph adds the XSPH velocity to the compiled result.
const c = cases[4];
const documented = sph.shiftingVelocities({ ...c.parameters, compiledQuirks: false }, c.markers, c);
const xsph = sph.shiftingVelocities({ ...c.parameters, method: "xsph" }, c.markers, c);
for (let i = 0; i < 48; i++) {
    assert.notDeepEqual(documented[i], c.shift[i]);
    documented[i].forEach((x, k) => assert.ok(Math.abs(x - xsph[i][k] - c.shift[i][k]) <= 1e-15, `marker ${i}`));
}
// Rejections: an unknown method, a zero step and a short offset list.
assert.throws(() => sph.shiftingVelocities({ ...c.parameters, method: "none" }, c.markers, c));
assert.throws(() => sph.shiftingVelocities({ ...c.parameters, dt: 0 }, c.markers, c));
assert.throws(() => sph.densitySums(c.parameters, c.markers, { start: c.start.slice(1), list: c.list }));
assert.throws(() => sph.reinitializedDensities(c.parameters, c.markers, { start: c.start.slice(1), list: c.list }));
console.log(`sph-shifting: ${rows.length} rows, largest error ${largest()}`);

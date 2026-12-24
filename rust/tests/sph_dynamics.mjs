// Run from the repository root after building the Wasm module. Replays sph-dynamics.csv through the
// Wasm exports with the tolerance of the native replay: |value - reference| <= 1e-13 max(1, |reference|).
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSph } from "../web/chrono.mjs";
import { replay, rows as parse } from "./common/sph_replay.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const sph = await createSph(module);
const rows = parse(await readFile(new URL("sph-dynamics.csv", import.meta.url), "utf8"));
const { all, largest } = replay(1e-13);
const domains = [], cases = [];
for (const r of rows) {
    if (r[0] === 71) {
        domains.push({ inverted: r[2] === 1, activeMin: r.slice(3, 6), activeMax: r.slice(6, 9), extendedMin: r.slice(9, 12), extendedMax: r.slice(12, 15) });
    } else if (r[0] === 70) {
        cases[r[1]] = {
            settings: {
                eos: ["tait", "isothermal"][r[2]], restDensity: r[3], soundSpeed: r[4], basePressure: r[5], dt: r[6], freeFlowDuration: r[7], time: r[8],
                hasDomains: r[9] === 1, periodic: r.slice(10, 13).map(x => x === 1), origin: r.slice(13, 16), size: r.slice(16, 19), min: r.slice(19, 22),
                max: r.slice(22, 25), pressureJump: r.slice(25, 28), inletVelocity: r[28], inletX: r[29],
            },
            markers: [],
        };
    } else if (r[0] === 72) {
        cases[r[1]].markers.push({ position: r.slice(3, 6), velocity: r.slice(6, 9), density: r[9], pressure: r[10], viscosity: r[11], code: r[12],
            xsph: r.slice(13, 16), acceleration: r.slice(16, 19), densityRate: r[19], activity: r[20] });
    }
}
const KERNEL = { 73: "activity", 74: "euler", 75: "midpoint", 76: "inlet", 77: "periodicX", 78: "periodicY", 79: "periodicZ" };
const seen = new Set();
for (const r of rows) {
    seen.add(r[0]);
    const kernel = KERNEL[r[0]];
    if (!kernel) continue;
    const c = cases[r[1]];
    const { hasDomains, ...settings } = c.settings;
    c[kernel] ??= sph.fluidUpdate(kernel, { ...settings, activeDomains: hasDomains ? domains : null }, c.markers);
    const o = c[kernel][r[2]];
    const what = `tag ${r[0]}: ${r.slice(0, 5)}`;
    if (kernel === "activity") all([o.activity, o.extendedActivity, ...o.velocity], r.slice(3, 8), what);
    else if (kernel === "euler" || kernel === "midpoint") all([...o.position, ...o.velocity, o.density, o.pressure], r.slice(3, 11), what);
    else if (kernel === "inlet") all([...o.position, ...o.velocity, o.pressure], r.slice(3, 10), what);
    else all([...o.position, o.pressure], r.slice(3, 7), what);
}
for (let tag = 70; tag < 80; tag++) assert.ok(seen.has(tag), `no rows with tag ${tag}`);
// Rejections: an unknown kernel, a zero step and a non-finite result.
const c = cases[0];
assert.throws(() => sph.fluidUpdate("verlet", c.settings, c.markers));
assert.throws(() => sph.fluidUpdate("euler", { ...c.settings, dt: 0 }, c.markers));
for (const kernel of ["euler", "midpoint"]) assert.throws(() => sph.fluidUpdate(kernel, { ...c.settings, dt: undefined }, c.markers), kernel);
assert.throws(() => sph.fluidUpdate("euler", { ...c.settings, dt: 1e300 }, [{ ...c.markers[2], acceleration: [1e300, 0, 0], activity: 1 }]));
// Raw exports: a domain count whose block size overflows 32 bits is a rejection, not a trap.
const { exports: wasm } = await WebAssembly.instantiate(module);
const offset = wasm.mesh_values(29) >>> 0;
new Float64Array(wasm.memory.buffer, offset, 29).fill(1).set([Math.floor((2 ** 32 - 1) / 13)], 28);
assert.equal(wasm.sph_dynamics(1, 0), 0);
console.log(`sph-dynamics: ${rows.length} rows, largest error ${largest()}`);

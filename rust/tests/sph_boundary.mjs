// Run from the repository root after building the Wasm module. Replays sph-boundary.csv
// through the Wasm exports with the tolerance of the native replay:
// |value - reference| <= 1e-11 max(1, |reference|).
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSph } from "../web/chrono.mjs";
import { replay, rows as parse } from "./common/sph_replay.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const sph = await createSph(module);
const rows = parse(await readFile(new URL("sph-boundary.csv", import.meta.url), "utf8"));
const { close, all, largest } = replay(1e-11);
const KERNEL = ["quadratic", "cubic", "quintic", "wendland"], EOS = ["tait", "isothermal"];
const cases = [];
for (const r of rows) {
    if (r[0] === 40) {
        cases[r[1]] = {
            parameters: { kernel: KERNEL[r[2]], h: r[3], hMultiplier: r[4], minDistance: r[5], gravity: r.slice(6, 9), eos: EOS[r[9]],
                restDensity: r[10], soundSpeed: r[11], basePressure: r[12], periods: r.slice(13, 16) },
            markers: [], start: [], list: [],
        };
    } else if (r[0] === 41) {
        cases[r[1]].markers.push({
            position: r.slice(3, 6), velocity: r.slice(6, 9), density: r[9], pressure: r[10], viscosity: r[11], code: r[12],
            tauDiagonal: r.slice(13, 16), tauOffDiagonal: r.slice(16, 19), acceleration: r.slice(19, 22),
        });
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
const kinds = { 43: ["adami", "cfd"], 44: ["adami", "crm"], 45: ["holmes", "cfd"], 46: ["holmes", "crm"] };
const seen = new Set();
for (const r of rows) {
    seen.add(r[0]);
    const what = `tag ${r[0]}: ${r.slice(0, 5)}`;
    const c = cases[r[1]];
    if (r[0] === 42) {
        c.support ??= sph.boundarySupport(c.parameters, c.markers, c);
        all(c.support[r[2]], r.slice(3, 5), what);
    } else if (r[0] >= 43 && r[0] <= 46) {
        const [method, problem] = kinds[r[0]];
        c[r[0]] ??= sph.boundaryUpdate(method, problem, c.parameters, c.markers, c);
        const o = c[r[0]][r[2]];
        all(o.velocity, r.slice(3, 6), what);
        if (problem === "cfd") all([o.density, o.pressure], r.slice(6, 8), what);
        else all([...o.tauDiagonal, ...o.tauOffDiagonal], r.slice(6, 12), what);
    }
}
console.log(`largest error of ${rows.length} rows: ${largest().toExponential()}`);
assert.deepEqual([...seen].sort((a, b) => a - b), [40, 41, 42, 43, 44, 45, 46]);

const c = cases[0];
const run = (parameters, markers = c.markers, neighbors = c) => sph.boundaryUpdate("adami", "cfd", parameters, markers, neighbors);
assert.doesNotThrow(() => run(c.parameters));
for (const call of [
    () => run({ ...c.parameters, h: 0 }), () => run({ ...c.parameters, eos: "ideal" }), () => run({ ...c.parameters, kernel: "gauss" }),
    () => sph.boundaryUpdate("hybrid", "cfd", c.parameters, c.markers, c), () => sph.boundaryUpdate("adami", "fluid", c.parameters, c.markers, c),
    () => run(c.parameters, c.markers.slice(0, 3)), () => run(c.parameters, [], { start: [0], list: [0] }),
    () => run(c.parameters, c.markers, { start: c.start, list: [...c.list.slice(0, -1), 9999] }),
    () => sph.boundarySupport(c.parameters, c.markers, { start: [0], list: [0] }),
]) {
    assert.throws(call, RangeError);
}

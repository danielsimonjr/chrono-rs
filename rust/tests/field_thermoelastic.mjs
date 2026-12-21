// Shared temperature and displacement fields from ChFEModelThermoDeformation.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { parseMesh } from "../web/chrono.mjs";

const wasm = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(process.argv[3] ?? new URL("field-thermoelastic.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 64);
const mesh = await parseMesh(wasm, "tetgen", `5 3 0 0
1 0 0 0
2 1 0 0
3 0 1 0
4 0 0 1
5 1 1 1`, `2 4 0
1 2 3 4 1
2 2 4 3 5`);
const zero = [0, 0, 0];
const config = { dt: 1/64, young: 4000, poisson: 0.3, density: 4, conductivity: 5, specificHeat: 2,
    referenceTemperature: 20, expansion: 0.0025, fixed: [0, 1, 2], tolerance: 1e-11 };
const initial = { temperature: Array(5).fill(20) };
const maxima = {};
function compare(name, values, expected, tol) {
    assert.equal(values.length, expected.length);
    for (const [i,v] of values.entries()) {
        const error = Math.abs(v - expected[i]);
        maxima[name] = Math.max(maxima[name] ?? 0, error);
        assert.ok(error <= tol, `${name} entry ${i} (${v} vs ${expected[i]})`);
    }
}
for (let kind = 0; kind < 2; ++kind) {
    let previous = initial;
    for (let i = 1; i <= 32; ++i) {
        const row = rows[32 * kind + i - 1];
        assert.equal(row.length, 76);
        assert.deepEqual(row.slice(0,3), [kind, i, i / 64]);
        const prescribed = new Map([[0, 20 + Math.min(i, 32-i) / 4]]);
        const heat = i <= 16 ? [0, 0, 0, 20, 12] : undefined;
        const forces = i >= 9 && i <= 24 ? [zero, zero, zero, zero, [1, -1.5, -0.5]] : undefined;
        const result = mesh.stepThermoelastic({ ...config, expansion: kind * config.expansion,
            previous, prescribed, heat, forces });
        const { state, reactions, heatReactions, stress, flux } = result;
        for (let j = 0; j < 5; ++j) {
            const p = 3 + j * 11;
            compare("temperature", [state.temperature[j]], row.slice(p, p + 1), 1e-12);
            compare("heat", [heatReactions[j]], row.slice(p + 1, p + 2), 2e-12);
            compare("u", state.displacement[j], row.slice(p + 2, p + 5), 1e-13);
            compare("v", state.velocity[j], row.slice(p + 5, p + 8), 2e-12);
            compare("reaction", reactions[j], row.slice(p + 8, p + 11), 5e-11);
        }
        for (let j = 0; j < 2; ++j) {
            const p = 58 + 9*j;
            compare("flux", flux[j], row.slice(p,p+3), 1e-12);
            compare("stress", stress[j], row.slice(p+3,p+9), 1e-10);
        }
        previous = state;
    }
}
console.log("Maximum coupled thermoelastic component errors", maxima);

const loaded = { ...config, previous: initial, heat: [0,0,0,20,12] };
for (const invalid of [{ expansion: NaN }, { poisson: 0.5 }, { fixed: [1,1] }, { fixed: [5] },
    { specificHeat: 0 }, { maxIterations: 1 }, { dt: 0 }, { heat: [1] }, { prescribed: new Map([[1,-400]]) },
    { previous: { ...initial, displacement: [zero, [-2,0,0], zero, zero, zero] } }]) {
    assert.throws(() => mesh.stepThermoelastic({ ...loaded, ...invalid }), RangeError);
}
assert.deepEqual(initial, { temperature: Array(5).fill(20) });
const stationary = mesh.stepThermoelastic({ ...config, previous: initial });
assert.equal(stationary.iterations, 0);

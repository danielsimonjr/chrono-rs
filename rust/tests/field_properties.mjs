// Replays field-properties.csv (the getters of the stress and thermal
// materials, heat loaders and ChMaterial3DThermalStress of
// src/chrono/fea/multiphysics) through WebAssembly: properties of
// createFieldStressMaterial, and material().properties, loader and
// thermoelastic of createFieldHeat. Tolerance 1e-15 relative to the
// largest magnitude of each row, as in field_properties.rs; NaN in the
// table is null here (a getter that the class lacks).
const TOLERANCE = 1e-15;
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createFieldHeat, createFieldStressMaterial } from "../web/chrono.mjs";

const path = process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm";
const bytes = await readFile(path);
const stress = await createFieldStressMaterial(bytes);
const heat = await createFieldHeat(bytes);
const rows = (await readFile(new URL("field-properties.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
let compared = 0, worst = 0;
const compare = (actual, expected, what) => {
    assert.equal(actual.length, expected.length, what);
    const scale = Math.max(Number.MIN_VALUE, ...expected.filter(Number.isFinite).map(Math.abs));
    actual.forEach((a, i) => {
        if (Number.isNaN(expected[i])) { assert.equal(a, null, `${what}: getter ${i} should be absent`); return; }
        const error = Math.abs(a - expected[i]) / scale;
        assert.ok(error <= TOLERANCE, `${what}: ${a} vs ${expected[i]}`);
        worst = Math.max(worst, error);
        compared += 1;
    });
};
const codes = { stvenant: 1, neohookean: 2, viscolinear: 4, visconewton: 5, parallel: 6 };
const flat = p => [codes[p.kind], p.youngModulus, p.poissonRatio, p.shearModulus, p.density, p.rayleighAlpha,
    p.rayleighBeta, p.volumetricDamping, p.deviatoricDamping,
    ...(p.materialA ? [...flat(p.materialA), ...flat(p.materialB)] : [])];
const stvenantDefault = { kind: "stvenant", young: 1e7, poisson: 0.4 };
const steel = { kind: "stvenant", young: 2.1e11, poisson: 0.3, density: 7800 };
const parallel = { kind: "parallel", a: { kind: "stvenant", young: 1e6, poisson: 0.25 },
    b: { kind: "viscolinear", volumetric: 2, deviatoric: 4 } };
const q = { compiledQuirks: true };
const stressCases = {
    1: () => stress.properties(stvenantDefault),
    2: () => stress.properties(steel, q),
    3: () => stress.properties(steel, { ...q, rayleighAlpha: 0.5, rayleighBeta: 1e-3, density: 7800 }),
    4: () => stress.properties(steel, { ...q, rayleighAlpha: 0.5, rayleighBeta: 1e-3, density: 7800, shearModulus: 7.5e10 }),
    5: () => stress.properties({ ...stvenantDefault, kind: "neohookean" }),
    6: () => stress.properties({ kind: "neohookean", young: 5e6, poisson: 0.45, density: 1200 },
        { ...q, youngModulus: 6e6, rayleighAlpha: -2, rayleighBeta: 3e-4, density: 1100 }),
    7: () => stress.properties({ kind: "viscolinear", volumetric: 0, deviatoric: 0 }),
    8: () => stress.properties({ kind: "viscolinear", volumetric: -7, deviatoric: 3 }),
    9: () => stress.properties({ kind: "visconewton", volumetric: 1.5, deviatoric: 0.5 }, { density: 900 }),
    // SetRayleighDampingBeta on part A: the material arrives with it set.
    10: () => partA(stress.properties(parallel)),
    11: () => partA(stress.properties(parallel, { density: 1500 })),
};
// Part A of the parallel cases carries beta = 0.02, set on A alone.
const partA = p => ({ ...p, materialA: stress.properties(parallel.a, { rayleighBeta: 0.02 }) });
const thermalCases = {
    1: heat.material(),
    2: heat.material({ conductivity: 2.5, specificHeat: 900, density: 2700 }),
    3: heat.material({ conductivity: 1, specificHeat: 1000, density: 1000 }),
    4: heat.material({ conductivity: [[0, 1.5], [100, 2.5], [300, 2]], specificHeat: [[0, 400], [200, 500], [400, 700]], density: 7800 }),
    5: heat.material({ conductivity: 4.5, specificHeat: 450, density: 7800 }),
};
const loaderKinds = [null, "flux", "convection", "radiation", "source"];
const settingsOf = (kind, a, b) => [null, { flux: a }, { convection: a, fluid: b }, { emissivity: a, environment: b }, { source: a }][kind];
const thermoStress = [null, stvenantDefault, { kind: "stvenant", young: 7e10, poisson: 0.33 },
    { kind: "visconewton", volumetric: 0, deviatoric: 0 }];
const counts = [0, 0, 0, 0];
for (const row of rows) {
    const [kind, id] = row;
    if (kind === 0) {
        compare(flat(stressCases[id]()), row.slice(2), `stress ${id}`);
    } else if (kind === 1) {
        const p = thermalCases[id].properties(row[2]);
        compare([p.thermalConductivity, p.specificHeatCapacity, p.density], row.slice(3), `thermal ${id}`);
    } else if (kind === 2) {
        const [, , loader, defaults, a, b] = row;
        const p = heat.loader(loaderKinds[loader], defaults === 1 ? undefined : settingsOf(loader, a, b));
        compare([p.surfaceHeatFlux, p.surfaceConvectionCoeff, p.fluidTemperature, p.surfaceEmissivity,
            p.environmentTemperature, p.volumeHeatFlux], row.slice(6), `loader ${id}`);
    } else {
        const [, , expansion, rest, density] = row;
        const opt = v => Number.isNaN(v) ? undefined : v;
        const p = heat.thermoelastic(thermoStress[id], {}, { expansion: opt(expansion), rest: opt(rest), density: opt(density) });
        compare([p.thermalExpansionCoefficient, p.restTemperature, p.density, p.stressDensity, p.thermalDensity,
            Number(p.needsVelocityGradient)], row.slice(5), `thermal stress ${id}`);
    }
    counts[kind] += 1;
}
assert.deepEqual(counts, [11, 12, 8, 3], "rows per kind");

// Rejections: a setter without an elastic part, bad values and bad loaders.
assert.throws(() => stress.properties({ kind: "viscolinear", volumetric: 1, deviatoric: 1 }, { rayleighAlpha: 1 }));
assert.throws(() => stress.properties(steel, { youngModulus: -1 }));
assert.throws(() => stress.properties(steel, { density: 0 }));
assert.throws(() => stress.properties(steel, { rayleighBeta: Infinity }));
assert.throws(() => heat.loader("radiation", { emissivity: 1.5, environment: 0 }));
assert.throws(() => heat.loader("convection", { convection: -1, fluid: 0 }));
assert.throws(() => heat.loader("pressure"));
assert.throws(() => heat.thermoelastic(steel, {}, { density: -1 }));
assert.throws(() => heat.material().properties(NaN));
// A rejection leaves the next call unaffected.
assert.equal(stress.properties(steel, q).density, 1000);
console.log(`field_properties: ${rows.length} rows, ${compared} values, largest relative error ${worst.toExponential(2)}`);

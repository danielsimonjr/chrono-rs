// Replays field-heat.csv (thermal materials, scalar continua and heat
// loaders of src/chrono/fea/multiphysics) through WebAssembly.
// Tolerance 1e-13 relative to the largest entry of each compared group, as
// in field_heat.rs; face 3 and radiation replay with compiledQuirks.
const TOLERANCE = 1e-13;
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createFieldHeat } from "../web/chrono.mjs";

const path = process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm";
const heat = await createFieldHeat(await readFile(path));
const rows = (await readFile(new URL("field-heat.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
let compared = 0, worst = 0;
const compare = (actual, expected, what) => {
    assert.equal(actual.length, expected.length);
    const scale = Math.max(Number.MIN_VALUE, ...expected.map(Math.abs));
    actual.forEach((a, i) => {
        const error = Math.abs(a - expected[i]) / scale;
        assert.ok(error <= TOLERANCE, `${what}: ${a} vs ${expected[i]}`);
        worst = Math.max(worst, error);
        compared += 1;
    });
};
const materials = [
    heat.material({ conductivity: 2.5, specificHeat: 900, density: 2700 }),
    heat.material({ conductivity: [[0, 1.5], [100, 2.5], [300, 2]], specificHeat: [[0, 800], [200, 1000], [400, 950]], density: 7800 }),
    heat.material(),
];
const tet = v => [0, 1, 2, 3].map(i => v.slice(3 * i, 3 * i + 3));
for (const row of rows) {
    if (row[0] === 0) {
        const r = materials[row[1] - 1].flux(row[2], row.slice(3, 6));
        compare([...r.flux, ...r.tangent.flat(), r.dtMultiplier], row.slice(6), "material");
    } else if (row[0] === 1) {
        const c = [heat.continuum("poisson", { density: 1500 }),
            heat.continuum("thermal", { conductivity: 3.5, specificHeat: 450, density: 7850 }),
            heat.continuum("electrostatics", { relativePermittivity: 4.5 })][row[1] - 1];
        compare([c.density, ...c.matrix.flat(), c.dtMultiplier], row.slice(2, 13), "continuum");
        // The conductivity or the permittivity is the diagonal of the matrix; the specific heat gives the multiplier.
        const [, , xx] = row.slice(1);
        assert.deepEqual([c.constant, c.specificHeat], [[null, null], [xx, 450], [xx, null]][row[1] - 1]);
        if (row[1] === 3) assert.deepEqual(heat.continuum("electrostatics", { permittivity: xx }), c);
    } else if (row[0] === 2) {
        const [, kind, face, order, a, b] = row;
        const load = kind === 1 ? { flux: a } : kind === 2 ? { convection: a, fluid: b } : { emissivity: a, environment: b };
        const r = heat.faceLoad(tet(row.slice(6, 18)), row.slice(18, 22), face, load, order,
            { compiledQuirks: face === 3 || kind === 3 });
        compare(r.heat, row.slice(22, 25), `face ${face} load ${kind}`);
        compare(r.normal, row.slice(25, 28), "normal");
    } else {
        compare(heat.volumeSource(tet(row.slice(3, 15)), row[2], row[1]), row.slice(15, 19), "volume");
    }
}
assert.equal(rows.length, 216);
// Documented behaviour differs from the compiled one.
const unit = [[1, 0, 0], [0, 1, 0], [0, 0, 1], [0, 0, 0]];
const total = r => r.heat.reduce((a, b) => a + b, 0);
assert.ok(Math.abs(total(heat.faceLoad(unit, [300, 300, 300, 300], 3, { flux: 2 })) - Math.sqrt(3)) < 1e-14);
assert.ok(Math.abs(total(heat.faceLoad(unit, [300, 300, 300, 300], 3, { flux: 2 }, 1, { compiledQuirks: true })) - 1) < 1e-14);
assert.ok(total(heat.faceLoad(unit, [300, 300, 300, 300], 0, { emissivity: 0.5, environment: 400 })) > 0);
// Rejections.
assert.throws(() => heat.faceLoad(unit, [300, 300, 300, 300], 4, { flux: 1 }));
assert.throws(() => heat.faceLoad(unit, [300, 300, 300, 300], 0, { flux: 1 }, 6));
assert.throws(() => heat.faceLoad(unit, [300, 300, 300, 300], 0, { convection: -1, fluid: 0 }));
assert.throws(() => heat.faceLoad(unit, [300, 300, 300, 300], 0, { emissivity: 1.5, environment: 0 }));
assert.throws(() => heat.volumeSource([[0, 0, 0], [0, 0, 0], [0, 0, 0], [0, 0, 0]], 1));
assert.throws(() => heat.material({ conductivity: 0 }).flux(0, [0, 0, 0]));
assert.throws(() => heat.continuum("electrostatics", { relativePermittivity: -1 }));
assert.throws(() => heat.continuum("electrostatics", { permittivity: 0 }));
assert.throws(() => heat.continuum("electrostatics", { permittivity: 1, relativePermittivity: 1 }));
const longest = Array.from({ length: 1024 }, (_, i) => [i, 1]);
assert.equal(heat.material({ conductivity: longest }).flux(5, [1, 0, 0]).flux[0], -1);
{
    // Raw counts above the limits are rejected before any allocation.
    const { exports: raw } = await WebAssembly.instantiate(await WebAssembly.compile(await readFile(path)));
    const put = values => {
        const bytes = new Uint8Array(Float64Array.from(values).buffer);
        const offset = raw.input_buffer(bytes.length) >>> 0;
        new Uint8Array(raw.memory.buffer, offset, bytes.length).set(bytes);
    };
    put([1000, 1025, ...new Array(2050).fill(1), 0, 1]);
    assert.equal(raw.field_thermal_evaluate(0, 1, 0, 0), 0);
    put([1000, 2 ** 40, 0, 1]);
    assert.equal(raw.field_thermal_evaluate(0, 1, 0, 0), 0);
    put(new Array(17).fill(0));
    assert.equal(raw.field_heat_face_load(1, 0, 1, 1, 0, false), 0);
    assert.notEqual(raw.input_buffer(64 << 20), 0);
    const before = raw.memory.buffer.byteLength;
    assert.equal(raw.field_thermal_evaluate(0, 1, 0, 0), 0);
    assert.equal(raw.field_heat_volume_source(1, 1), 0);
    assert.ok(raw.memory.buffer.byteLength - before < 1 << 20);
    assert.ok(raw.memory.buffer.byteLength < 96 << 20);
}
console.log(`field-heat: ${compared} values compared through WebAssembly, largest scaled error ${worst.toExponential(2)}`);

// Replays field-materials.csv, the stress materials of
// src/chrono/fea/multiphysics, through WebAssembly.
// Tolerances, relative to the largest entry of each row (see
// field_materials.rs): 1e-12 for moduli and the closed-form S, C and D;
// for column j of the forward-difference tangents of
// ChMaterial3DHyperelastic, 1e-12 plus 64 ε / h_j with the step
// h_j = 1e-6 |C_j| of the class (derivation in field_materials.rs).
const CLOSED = 1e-12;
const DIFFERENCE_ULPS = 64;
const differenceBounds = F => {
    const c = (i, j) => F[0][i] * F[0][j] + F[1][i] * F[1][j] + F[2][i] * F[2][j];
    return [c(0, 0), c(1, 1), c(2, 2), 2 * c(1, 2), 2 * c(0, 2), 2 * c(0, 1)]
        .map(v => CLOSED + DIFFERENCE_ULPS * Number.EPSILON / (Math.abs(v) > 1e-8 ? 1e-6 * Math.abs(v) : 1e-6));
};
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createFieldStressMaterial } from "../web/chrono.mjs";

const path = process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm";
const { evaluate, moduli, ogdenEquivalent } = await createFieldStressMaterial(await readFile(path));
const rows = (await readFile(new URL("field-materials.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const close = (a, b, scale, tolerance, what) => {
    const error = Math.abs(a - b) / scale;
    assert.ok(error <= tolerance, `${what}: ${a} vs ${b}`);
    return error;
};
const material = (kind, p) => {
    const elastic = k => ({ kind: k, young: p[0], poisson: p[1] });
    const visco = (k, v, d) => ({ kind: k, volumetric: v, deviatoric: d });
    switch (kind) {
    case 1: return elastic("stvenant");
    case 2: return elastic("neohookean");
    case 3: return { kind: "ogden", kappa: p[0], terms: Array.from({ length: p[1] }, (_, i) => [p[2 + 2 * i], p[3 + 2 * i]]) };
    case 4: return visco("viscolinear", p[0], p[1]);
    case 5: return visco("visconewton", p[0], p[1]);
    case 6: return { kind: "parallel", a: elastic("stvenant"), b: visco("viscolinear", p[2], p[3]) };
    case 7: return { kind: "parallel", a: elastic("neohookean"), b: visco("visconewton", p[2], p[3]) };
    case 8: {
        const o = ogdenEquivalent(p[2], p[3]);
        return { kind: "parallel", a: elastic("stvenant"), b: { kind: "ogden", kappa: o.kappa, terms: o.terms } };
    }
    }
    throw new Error(`material ${kind}`);
};
const rowsOf = v => [0, 1, 2].map(i => v.slice(3 * i, 3 * i + 3));
let compared = 0, worst = 0, worstDifference = 0;
for (const row of rows.filter(r => r[0] === 0)) {
    assert.equal(row.length, 13);
    const [, , young, poisson, density] = row;
    const m = moduli({ young, poisson, density, shear: 0.45 * young }, { compiledQuirks: true });
    const values = [m.shear, m.lameFirst, m.bulk, m.pWave, m.density, m.poisson, m.lameFirstAfterShear];
    values.forEach((v, i) => { close(v, row[5 + i], Math.max(1, Math.abs(row[5 + i])), CLOSED, "moduli"); compared += 1; });
    const documented = moduli({ young, poisson, density });
    assert.equal(documented.density, density);
    close(documented.pWave, documented.lameFirst + 2 * documented.shear, documented.pWave, CLOSED, "P-wave");
}
for (const row of rows.filter(r => r[0] === 1)) {
    const o = ogdenEquivalent(row[1], row[2]);
    [o.terms[0][0], o.terms[1][0], o.terms[0][1], o.terms[1][1], o.kappa]
        .forEach((v, i) => { close(v, row[3 + i], Math.abs(row[3 + i]), CLOSED, "Ogden"); compared += 1; });
}
const evaluations = rows.filter(r => r[0] === 2);
assert.equal(evaluations.length, 168);
for (const row of evaluations) {
    assert.equal(row.length, 143);
    const kind = row[1];
    const m = material(kind, row.slice(2, 10));
    const F = rowsOf(row.slice(10, 19)), l = rowsOf(row.slice(19, 28));
    const r = evaluate(m, F, l);
    assert.equal(r.needsVelocityGradient, row[28] === 1);
    const expected = row.slice(29);
    const scale = Math.max(Number.MIN_VALUE, ...expected.map(Math.abs));
    const difference = r.differenceTangent ? r.differenceTangent.flat() : new Array(36).fill(0);
    const actual = [...r.stress, ...r.C.flat(), ...r.D.flat(), ...difference];
    const ogden = kind === 3 || kind === 8;
    const bounds = differenceBounds(F);
    actual.forEach((a, i) => {
        const loose = i >= 78 || (ogden && i >= 6 && i < 42);
        const tolerance = loose ? bounds[(i - 6) % 6] : CLOSED;
        const error = close(a, expected[i], scale, tolerance, `material ${kind} entry ${i}`);
        if (loose) worstDifference = Math.max(worstDifference, error / tolerance); else worst = Math.max(worst, error);
        compared += 1;
    });
    if (!r.needsVelocityGradient) assert.deepEqual(evaluate(m, F).stress, r.stress);
    else assert.throws(() => evaluate(m, F));
}
// Rejections.
const eye = [[1, 0, 0], [0, 1, 0], [0, 0, 1]];
const stv = { kind: "stvenant", young: 1e6, poisson: 0.3 };
assert.throws(() => evaluate({ ...stv, poisson: 0.5 }, eye));
assert.throws(() => evaluate({ ...stv, poisson: -1 }, eye));
assert.throws(() => evaluate(stv, [[-1, 0, 0], [0, 1, 0], [0, 0, 1]]));
for (const kappa of [0, -1]) assert.throws(() => evaluate({ kind: "ogden", kappa, terms: [[1, 1]] }, eye));
assert.throws(() => evaluate({ kind: "ogden", kappa: 1, terms: [[1, -1]] }, eye));
assert.throws(() => evaluate({ kind: "ogden", kappa: 1, terms: Array(65).fill([1, 1]) }, eye));
assert.ok(evaluate({ kind: "ogden", kappa: 1, terms: Array(64).fill([1, 1]) }, eye).energy !== null);
assert.throws(() => moduli({ young: 1e6, poisson: 0.3, shear: 1e6 / 3 }));
assert.equal(evaluate(stv, eye, null, { compiledQuirks: false }).density, 1000);
assert.equal(evaluate({ ...stv, density: 7800 }, eye).density, 7800);
assert.equal(evaluate({ ...stv, density: 7800 }, eye, null, { compiledQuirks: true }).density, 1000);
{
    // Raw inputs above the limit, a parallel nesting above 8 and a truncated
    // list are rejected before they allocate.
    const { exports: raw } = await WebAssembly.instantiate(await WebAssembly.compile(await readFile(path)));
    const put = values => {
        const bytes = new Uint8Array(Float64Array.from(values).buffer);
        const offset = raw.input_buffer(bytes.length) >>> 0;
        new Uint8Array(raw.memory.buffer, offset, bytes.length).set(bytes);
    };
    const flat = [1, 1e6, 0.3, 1000, 1, 0, 0, 0, 1, 0, 0, 0, 1, 0];
    put(flat);
    assert.equal(raw.field_stress_evaluate(false), 117);
    let nested = [1, 1e6, 0.3, 1000];
    for (let i = 0; i < 8; i += 1) nested = [6, ...nested, 1, 1e6, 0.3, 1000];
    put([...nested, ...flat.slice(4)]);
    assert.equal(raw.field_stress_evaluate(false), 117);
    put([6, ...nested, 1, 1e6, 0.3, 1000, ...flat.slice(4)]);
    assert.equal(raw.field_stress_evaluate(false), 0);
    put(flat.slice(0, 13));
    assert.equal(raw.field_stress_evaluate(false), 0);
    put([...new Array(4096 - flat.length).fill(0), ...flat]);
    assert.equal(raw.field_stress_evaluate(false), 0);
    assert.notEqual(raw.input_buffer(64 << 20), 0);
    const before = raw.memory.buffer.byteLength;
    assert.equal(raw.field_stress_evaluate(false), 0);
    assert.ok(raw.memory.buffer.byteLength - before < 1 << 20, `${raw.memory.buffer.byteLength - before} bytes`);
    assert.ok(raw.memory.buffer.byteLength < 96 << 20);
}
console.log(`field-materials: ${compared} values compared through WebAssembly, largest scaled error ${worst.toExponential(2)}, difference tangents at ${worstDifference.toFixed(3)} of their bound`);

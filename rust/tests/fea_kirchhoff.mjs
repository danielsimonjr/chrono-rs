// Replays rust/tests/fea-kirchhoff.csv (src/tests/rust/fea-kirchhoff.sh)
// through the Wasm build: createKirchhoffMaterials runs the elasticities, the
// Rayleigh damping and, as a JavaScript returnMapping, the plasticity law of
// the generator through the material.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createKirchhoffMaterials } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("fea-kirchhoff.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
// As the native replay: closed forms within 1e-13 of the largest entry of the
// row, forward differences within 16 ulps of it over the step.
const CLOSED = 1e-13;
const differenceTolerance = (scale, step) => 16 * Number.EPSILON * scale / step;

const k = await createKirchhoffMaterials(module);
const generic = [0, 1, 2, 3, 4, 5].flatMap(i => [0, 1, 2, 3, 4, 5].map(j => 10 * (i === j) + 0.5 * (i + 1) - 0.25 * j));
const elasticity = e => [
    () => k.elasticity("isotropic", [70, 0.3]),
    () => k.elasticity("orthotropic", [50, 20, 0.25, 8]),
    () => k.elasticity("orthotropicIsotropic", [40, 0.2]),
    () => k.elasticity("generic", generic),
][e]();
// The plasticity law of the generator.
const law = (el, eps, kur, data, zInf, zSup, angle) => {
    const { n, m } = el.computeStress(eps, kur, zInf, zSup, angle);
    const yieldValue = 1 + 2 * data.pStrainAcc;
    if (n[0] > yieldValue) {
        const excess = n[0] - yieldValue;
        n[0] = yieldValue + 0.25 * excess;
        m[1] = m[1] * 0.5;
        return { n, m, data: { pStrainAcc: data.pStrainAcc + 0.5 * excess }, plastic: true };
    }
    return { n, m, data: { ...data }, plastic: false };
};

function run(op, a) {
    const el = elasticity(a[0]);
    const o = [], steps = [];
    const mark = step => { while (steps.length < o.length) steps.push(step); };
    const [zi, zs, angle] = [a[1], a[2], a[3]];
    const eps = a.slice(4, 7), kur = a.slice(7, 10);
    switch (op) {
        case 0: { const s = el.computeStress(eps, kur, zi, zs, angle); o.push(...s.n, ...s.m); mark(0); break; }
        case 1: o.push(...el.computeStiffnessMatrix(eps, kur, zi, zs, angle).flat()); mark(0); break;
        case 2: o.push(...el.finiteDifferenceStiffness(eps, kur, zi, zs, angle).flat()); mark(k.STIFFNESS_STEP); break;
        case 3:
            if (a[0] === 0) o.push(el.youngModulus(), el.poissonRatio());
            else if (a[0] === 3) o.push(...el.ematrix().flat());
            else o.push(el.youngModulusX(), el.youngModulusY(), el.poissonRatioXY(), el.poissonRatioYX(), el.shearModulusXY());
            mark(0);
            break;
        case 10: {
            const d = k.rayleigh(el, a[1]);
            d.setCompiledQuirks(true);
            const mat = k.material(el, null, d);
            assert.equal(mat.damping(), d);
            const la = a.slice(2, 5), lb = a.slice(5, 8), de = a.slice(8, 11), dk = a.slice(11, 14);
            o.push(d.beta());
            for (const l of [la, lb]) { const s = d.computeStress(de, dk, ...l); o.push(...s.n, ...s.m); }
            o.push(...d.computeDampingMatrix(de, dk, ...lb).flat());
            mark(0);
            o.push(...d.finiteDifferenceDamping(de, dk, ...lb).flat());
            mark(k.STIFFNESS_STEP);
            d.setBeta(2 * a[1]);
            o.push(d.beta());
            const s = d.computeStress(de, dk, ...lb);
            o.push(...s.n, ...s.m);
            mark(0);
            break;
        }
        case 20: {
            const p = k.plasticity(law);
            const mat = k.material(el, p);
            const data = { pStrainAcc: a[10] };
            const s = mat.computeStress(eps, kur, zi, zs, angle, data);
            o.push(...s.n, ...s.m, s.data.pStrainAcc);
            const plastic = p.computeStressWithReturnMapping(el, eps, kur, data, zi, zs, angle).plastic;
            o.push(plastic ? 1 : 0);
            const e = mat.computeStress(eps, kur, zi, zs, angle);
            assert.equal(e.data, null);
            o.push(...e.n, ...e.m);
            mark(0);
            o.push(...mat.computeStiffnessMatrix(eps, kur, zi, zs, angle, data).flat());
            assert.deepEqual(p.computeStiffnessMatrixElastoplastic(el, eps, kur, data, zi, zs, angle).flat(), o.slice(-36));
            mark(plastic ? k.ELASTOPLASTIC_STEP : 0);
            o.push(...mat.computeStiffnessMatrix(eps, kur, zi, zs, angle).flat());
            o.push(p.nrYieldTolerance, p.nrYieldMaxiters, p.createPlasticityData(3).length);
            mark(0);
            break;
        }
        default: throw new Error(`operation ${op}`);
    }
    return [o, steps];
}

let worst = 0, worstDifference = 0;
rows.forEach((row, line) => {
    const [op, nargs] = row;
    const [got, steps] = run(op, row.slice(2, 2 + nargs));
    const expected = row.slice(2 + nargs);
    assert.equal(got.length, expected.length, `row ${line} op ${op}`);
    const scale = expected.reduce((s, v) => Math.max(s, Math.abs(v)), 1);
    got.forEach((g, i) => {
        const err = Math.abs(g - expected[i]);
        const tol = steps[i] === 0 ? CLOSED * scale : differenceTolerance(scale, steps[i]);
        if (steps[i] === 0) worst = Math.max(worst, err / scale);
        else worstDifference = Math.max(worstDifference, err / scale);
        assert.ok(err <= tol, `row ${line} op ${op} entry ${i}: ${g} vs ${expected[i]}`);
    });
});
assert.equal(rows.length, 124);

// Rejections, with the damping unchanged.
assert.throws(() => k.elasticity("isotropic", [-1, 0.3]));
assert.throws(() => k.elasticity("isotropic", [1, 1]));
assert.throws(() => k.elasticity("orthotropic", [1, 4, 0.5, 1]));
assert.throws(() => k.elasticity("generic", [1, 2]));
assert.throws(() => k.elasticity("cubic", [1, 2]));
const iso = elasticity(0);
assert.throws(() => iso.computeStress([1, 0, 0], [0, 0, 0], 0.2, 0.2, 0));
assert.throws(() => iso.computeStress([NaN, 0, 0], [0, 0, 0], -0.2, 0.2, 0));
assert.throws(() => iso.ematrix());
assert.throws(() => iso.youngModulusX());
assert.throws(() => k.rayleigh(iso, -1));
const d = k.rayleigh(iso, 0.25);
d.setCompiledQuirks(true);
assert.throws(() => d.computeDampingMatrix([1, 0, 0], [0, 0, 0], -0.5, 0.5, 0));
assert.throws(() => d.setBeta(NaN));
assert.throws(() => d.computeStress([1, 0, 0], [0, 0, 0], 0.5, -0.5, 0));
assert.equal(d.beta(), 0.25);
d.computeStress([1, 0, 0], [0, 0, 0], -0.5, 0.5, 0);
assert.deepEqual(d.computeDampingMatrix([0, 0, 0], [0, 0, 0], 0.1, 0.4, 0).flat(),
    iso.computeStiffnessMatrix([0, 0, 0], [0, 0, 0], -0.5, 0.5, 0).flat().map(v => 0.25 * v));
// Without the quirks: the matrix of the call before the first stress, then the first layer's matrix for all.
const plain = k.rayleigh(iso, 0.25);
assert.deepEqual(plain.computeDampingMatrix([0, 0, 0], [0, 0, 0], 0.1, 0.4, 0).flat(),
    iso.computeStiffnessMatrix([0, 0, 0], [0, 0, 0], 0.1, 0.4, 0).flat().map(v => 0.25 * v));
plain.computeStress([1, 0, 0], [0, 0, 0], -0.5, 0.5, 0);
assert.deepEqual(plain.computeDampingMatrix([0, 0, 0], [0, 0, 0], 0.1, 0.4, 0).flat(),
    iso.computeStiffnessMatrix([0, 0, 0], [0, 0, 0], -0.5, 0.5, 0).flat().map(v => 0.25 * v));
assert.throws(() => k.plasticity(null));
const p = k.plasticity(law);
assert.throws(() => p.computeStressWithReturnMapping(iso, [1, 0, 0], [0, 0, 0], { pStrainAcc: NaN }, -0.1, 0.1, 0));
assert.throws(() => p.createPlasticityData((1 << 20) + 1));
assert.throws(() => k.finiteDifferenceTangent(s => s, [1, 2, 3]));
assert.throws(() => k.finiteDifferenceTangent(s => s.map(() => NaN), [1, 2, 3, 4, 5, 6]));
const t = k.finiteDifferenceTangent(s => s.map(v => 3 * v), [0.1, 0.2, 0.3, 0.4, 0.5, 0.6], 0.5);
assert.ok(Math.abs(t[4][4] - 3) < 1e-15 && t[4][3] === 0);
const mat = k.material(iso);
mat.setPlasticity(p);
mat.setDamping(d);
mat.setElasticity(elasticity(2));
assert.equal(mat.plasticity(), p);
assert.equal(mat.elasticity().kind, "orthotropicIsotropic");
assert.deepEqual(k.elasticity("generic").ematrix()[2], [0, 0, 1, 0, 0, 0]);

// The damping limit: 4096 per instance, the next is refused; memory stays small.
k.clear();
for (let i = 0; i < 4096; i++) k.rayleigh(iso, 0.1);
assert.throws(() => k.rayleigh(iso, 0.1));
assert.ok(k.memoryBytes() < 96 * 1024 * 1024);
k.clear();
console.log(`fea_kirchhoff.mjs: ${rows.length} rows, largest relative error ${worst.toExponential(2)} closed, ` +
    `${worstDifference.toExponential(2)} differences`);

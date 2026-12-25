// Replays rust/tests/fea-continuum.csv (src/tests/rust/fea-continuum.sh) through the Wasm build:
// createContinuumMaterials runs ChContinuumElastic, ChContinuumPlasticVonMises and ChContinuumDruckerPrager and
// reads the ArchiveOutJSON files fea-continuum-K.json.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createContinuumMaterials } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("fea-continuum.csv", import.meta.url), "utf8");
const archives = await Promise.all([0, 1, 2].map(k => readFile(new URL(`fea-continuum-${k}.json`, import.meta.url), "utf8")));
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
// As the native replay: 64 ulps of the largest value of the row.
const ULPS = 64 * Number.EPSILON;

const c = await createContinuumMaterials(module);
const el = c.elastic(200, 0.3, 7800);
el.setRayleighDampingAlpha(0.1);
el.setRayleighDampingBeta(0.02);
el.setCompiledQuirks(true);
const vm = c.vonMises(150, 0.25, 2000, 0.01, 0.02);
vm.setCompiledQuirks(true);
const dp = c.druckerPrager(100, 0.2, 1800, 0.05, 0.3, 0.1);
dp.setCompiledQuirks(true);
const mats = [el, vm, dp];
const elasticDump = e => [e.getYoungModulus(), e.getPoissonRatio(), e.getShearModulus(), e.getLameFirstParam(),
    ...e.getStressStrainMatrix().flat()];

let worst = 0;
for (const row of rows) {
    const [op, count] = row;
    const a = row.slice(2, 2 + count);
    const want = row.slice(2 + count);
    let o;
    switch (op) {
        case 0: {
            const m = mats[a[0]];
            o = [m.getDensity(), m.getYoungModulus(), m.getPoissonRatio(), m.getShearModulus(), m.getLameFirstParam(),
                m.getBulkModulus(), m.getPWaveModulus(), m.getRayleighDampingAlpha(), m.getRayleighDampingBeta(),
                ...m.getStressStrainMatrix().flat()];
            break;
        }
        case 1: {
            const e = c.elastic(200, 0.3, 7800);
            e.setYoungModulus(250);
            o = elasticDump(e);
            e.setPoissonRatio(0.35);
            o.push(...elasticDump(e));
            e.setShearModulus(100);
            o.push(...elasticDump(e));
            e.setDensity(900);
            o.push(e.getDensity());
            break;
        }
        case 2: {
            const stress = mats[a[0]].computeElasticStress(a.slice(1));
            o = [...stress, ...mats[a[0]].computeElasticStrain(stress)];
            break;
        }
        case 3: {
            const p = mats[a[0]];
            const t = i => a.slice(1 + 6 * i, 7 + 6 * i);
            o = [p.computeYieldFunction(p.computeElasticStress(t(0))), ...p.computePlasticStrainFlow(t(0)),
                ...p.computeReturnMapping(t(1), t(2), t(3))];
            break;
        }
        case 4: {
            if (a[0] === 1) {
                const v = c.vonMises(150, 0.25, 2000, 0.01, 0.02);
                const dump = () => [v.getElasticYield(), v.getPlasticYield(), v.getPlasticFlowRate()];
                o = dump();
                v.setElasticYield(0.015);
                v.setPlasticYield(0.03);
                v.setPlasticFlowRate(2.5);
                o.push(...dump());
            } else {
                const d = c.druckerPrager(100, 0.2, 1800, 0.05, 0.3, 0.1);
                const dump = () => [d.getElasticYield(), d.getInternalFriction(), d.getDilatancy(),
                    d.getHardeningLimit(), d.getHardeningSpeed(), d.getPlasticFlowRate()];
                o = dump();
                d.setElasticYield(0.06);
                d.setInternalFriction(0.25);
                d.setDilatancy(0.05);
                d.setHardeningLimit(0.08);
                d.setHardeningSpeed(0.3);
                d.setPlasticFlowRate(1.5);
                o.push(...dump());
                d.setFromMohrCoulomb(0.5, 0.02, true);
                o.push(d.getInternalFriction(), d.getElasticYield());
                d.setFromMohrCoulomb(0.5, 0.02, false);
                o.push(d.getInternalFriction(), d.getElasticYield());
            }
            break;
        }
        case 5: {
            const m = [c.vonMises(), c.druckerPrager()][a[0] - 1];
            o = [m.getDensity(), m.getYoungModulus(), m.getPoissonRatio(), m.getElasticYield(), ...(a[0] === 1
                ? [m.getPlasticYield()] : [m.getInternalFriction(), m.getDilatancy(), m.getHardeningLimit(), m.getHardeningSpeed()]),
                m.getPlasticFlowRate()];
            assert.deepEqual(o, want);
            break;
        }
        case 6: {
            const e = c.elastic(200, 0.3, 7800);
            const matrix = e.getStressStrainMatrix();
            matrix[0][1] = 12.5;
            e.setStressStrainMatrix(matrix);
            o = e.getStressStrainMatrix().flat();
            const stress = e.computeElasticStress([0.001, 0, 0, 0, 0, 0]);
            e.setDensity(900);
            o.push(...e.getStressStrainMatrix().flat());
            matrix[2][3] = NaN;
            assert.throws(() => e.setStressStrainMatrix(matrix));
            assert.throws(() => e.setStressStrainMatrix(matrix.slice(1)));
            assert.equal(e.getStressStrainMatrix()[0][1], 12.5);
            e.setPoissonRatio(0.3);
            o.push(...e.getStressStrainMatrix().flat(), ...stress);
            break;
        }
        case 7: {
            const m = c.base();
            o = [m.getDensity()];
            m.setDensity(1234.5);
            o.push(m.getDensity());
            const text = await readFile(new URL("fea-continuum-3.json", import.meta.url), "utf8");
            const copy = c.base(1);
            copy.readArchive(text);
            assert.equal(copy.getDensity(), 1234.5);
            assert.equal(copy.archiveJSON(), m.archiveJSON());
            assert.throws(() => copy.readArchive(archives[0]));
            assert.throws(() => copy.readArchive(text.replace("1234.5", "-1")));
            assert.throws(() => copy.setDensity(-1));
            assert.equal(copy.getDensity(), 1234.5);
            assert.equal(copy.kind(), "base");
            assert.throws(() => c.base(NaN));
            break;
        }
        default: assert.fail(`operation ${op}`);
    }
    assert.equal(o.length, want.length, `op ${op}`);
    const scale = Math.max(1e-300, ...want.map(Math.abs));
    o.forEach((x, i) => {
        const error = Math.abs(x - want[i]) / scale;
        worst = Math.max(worst, error);
        assert.ok(error <= ULPS, `op ${op} [${i}]: ${x} vs ${want[i]}`);
    });
}
assert.equal(rows.length, 40);

// The archives of the compiled classes read back to the same text as the own archive.
for (const [k, m] of mats.entries()) {
    const own = m.archiveJSON();
    assert.ok(JSON.parse(own).material);
    const copy = [c.elastic(), c.vonMises(), c.druckerPrager()][k];
    copy.readArchive(archives[k]);
    assert.equal(copy.archiveJSON(), own);
    assert.equal(m.kind(), ["elastic", "vonMises", "druckerPrager"][k]);
}

// Refusals leave the material unchanged.
const before = dp.archiveJSON();
assert.throws(() => dp.readArchive(archives[1]));
assert.throws(() => dp.readArchive(archives[2], "other"));
assert.throws(() => dp.readArchive(archives[2].replace("m_alpha", "m_beta")));
assert.throws(() => dp.setPoissonRatio(0.5));
assert.throws(() => dp.setShearModulus(25));
assert.throws(() => dp.setYoungModulus(-1));
assert.throws(() => dp.setDensity(-1));
assert.throws(() => dp.setRayleighDampingAlpha(-1));
assert.throws(() => dp.setRayleighDampingBeta(NaN));
assert.throws(() => dp.setInternalFriction(Infinity));
assert.throws(() => dp.setFromMohrCoulomb(NaN, 1));
assert.throws(() => dp.setFromMohrCoulomb(0.5, 1, 1));
assert.throws(() => dp.computeReturnMapping([0, 0, 0, 0, 0, 0], [0, 0, 0, 0, 0], [0, 0, 0, 0, 0, 0]));
assert.throws(() => dp.computeElasticStress([NaN, 0, 0, 0, 0, 0]));
assert.throws(() => dp.archiveJSON(""));
assert.equal(dp.archiveJSON(), before);
assert.throws(() => el.computeYieldFunction([0, 0, 0, 0, 0, 0]));
assert.throws(() => c.elastic(1, 0.5, 1));
assert.throws(() => c.vonMises(1, 0.3, 1, NaN, 0));
assert.throws(() => c.druckerPrager(0, 0.3, 1, 0, 0, 0));
// The P-wave modulus: E (1 - nu) / ((1 + nu)(1 - 2 nu)) without the quirk.
el.setCompiledQuirks(false);
assert.ok(Math.abs(el.getPWaveModulus() - 140 / 0.52) < 1e-12);
console.log(`fea-continuum: ${rows.length} rows, largest error ${worst.toExponential(2)} of the row scale`);

// The store holds 4096 materials: the last fits, one more is refused.
c.clear();
for (let i = 0; i < 4096; i++) c.elastic();
assert.throws(() => c.elastic());
c.clear();
assert.equal(c.elastic().handle, 0);

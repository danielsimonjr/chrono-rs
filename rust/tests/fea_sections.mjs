// Replay the beam section bases of src/chrono/fea through Wasm against
// compiled Chrono: ChBeamSectionShape variants and ChBeamSection profiles.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createBeamSection, createCosseratBeamSection, createCosseratInertia, createCosseratSection,
    createCosseratSimple, createSectionShape } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const table = name => readFile(new URL(name, import.meta.url), "utf8")
    .then(text => text.trim().split("\n").map(line => line.split(",").map(Number)));

// Closed-form profiles: trigonometric last bits at most.
const SHAPE_TOL = 1e-15;
const close = (a, b, what) => assert.ok(Math.abs(a - b) <= SHAPE_TOL, `${what}: ${a} vs ${b}`);

const polylines = [
    [[[0, 0], [0.02, 0], [0.02, 0.01], [0.03, 0.03]], [[-0.01, -0.02], [-0.03, 0.005]]],
    [[[0.01, 0.01], [-0.02, 0.015], [-0.025, -0.01], [0.005, -0.03], [0.02, -0.005]]],
];
async function shape(c) {
    const base = await createBeamSection(module);
    if (c === 0) return base.drawShape();
    if (c === 1) return createSectionShape(module, {radius: 0.03});
    if (c === 2) return createSectionShape(module, {radius: 0.025, resolution: 3});
    if (c === 3) return createSectionShape(module, {size: [0.04, 0.02]});
    if (c === 4) { base.setDrawThickness(0.05, 0.01); return base.drawShape(); }
    if (c === 5) { base.setDrawCircularRadius(0.02); return base.drawShape(); }
    return createSectionShape(module, {lines: polylines[c - 6]});
}

const rows = await table("fea-sections-shape.csv");
let k = 0;
for (let c = 0; c < 8; c++) {
    const s = await shape(c);
    let total = 0;
    for (let l = 0; l < s.numLines(); l++) {
        const points = s.points(l), normals = s.normals(l);
        assert.equal(s.numPoints(l), points.length);
        for (let i = 0; i < points.length; i++, k++, total++) {
            const row = rows[k];
            assert.deepEqual(row.slice(0, 3), [c, l, i]);
            [...points[i], ...normals[i]].forEach((v, j) => close(v, row[3 + j], `case ${c} line ${l} point ${i}`));
        }
    }
    const row = rows[k++];
    assert.deepEqual(row.slice(0, 3), [100 + c, s.numLines(), total]);
    if (c < 6) s.aabb.forEach((v, j) => close(v, row[3 + j], `aabb ${c}`));
    else assert.deepEqual(s.aabb, c === 6 ? [-0.03, 0.03, -0.02, 0.03] : [-0.025, 0.02, -0.03, 0.015]);
}
assert.equal(k, rows.length);

// Rejections keep the profile; limits of the inputs.
const base = await createBeamSection(module);
base.setDrawShape({radius: 0.5, resolution: 4});
const before = base.drawShape();
assert.throws(() => base.setDrawThickness(0.1, -1), RangeError);
assert.throws(() => base.setDrawCircularRadius(NaN), RangeError);
assert.throws(() => base.setDrawShape({lines: [[[0, 0]]]}), RangeError);
assert.equal(base.drawShape(), before);
assert.deepEqual(before.aabb, [-0.5, 0.5, -0.5, 0.5]);
assert.throws(() => before.points(1), RangeError);
await assert.rejects(createSectionShape(module, {radius: 0.1, resolution: 0}), RangeError);
assert.equal((await createSectionShape(module, {radius: 0.1, resolution: 4096})).numPoints(0), 4097);
await assert.rejects(createSectionShape(module, {radius: 0.1, resolution: 4097}), RangeError);
const long = Array.from({length: 65536}, (_, i) => [i, 0]);
const big = await createSectionShape(module, {lines: [long]});
assert.equal(big.numPoints(0), 65536);
await assert.rejects(createSectionShape(module, {lines: [long, [[0, 0], [1, 0]]]}), RangeError);
await assert.rejects(createSectionShape(module, {size: [0.1, 0.1], radius: 1}), RangeError);

// Cosserat laws: getters, stresses and tangents at three strains.
const cos = await table("fea-sections-cosserat.csv");
const REL = 1e-14;
const near = (a, b, what, scale = Math.abs(b)) => assert.ok(Math.abs(a - b) <= REL * scale + 1e-300, `${what}: ${a} vs ${b}`);
function checkCase(c, getters, f) {
    const mine = cos.filter(r => r[0] === c);
    if (getters) {
        assert.equal(mine[0][1], -1);
        assert.equal(mine[0].length, 2 + getters.length, `case ${c}`);
        getters.forEach((g, k) => near(g, mine[0][2 + k], `case ${c} getter ${k}`));
    }
    for (const row of mine.filter(r => r[1] >= 0)) {
        const {stress, matrix} = f(row.slice(2, 8));
        const scale = Math.max(...row.slice(8, 14).map(Math.abs));
        stress.forEach((x, i) => near(x, row[8 + i], `case ${c} stress ${i}`, scale));
        const kscale = Math.max(...row.slice(14, 50).map(Math.abs));
        matrix.flat().forEach((x, n) => near(x, row[14 + n], `case ${c} K ${n}`, kscale));
    }
}
const simpleGetters = l => [l.getArea(), l.getIyy(), l.getIzz(), l.getJ(), l.getKsy(), l.getKsz(),
    l.getYoungModulus(), l.getShearModulus()];
const lawGetters = v => [v.area, v.iyy, v.izz, v.j, v.ksY, v.ksZ, v.young, v.shear];
const axesGetters = a => [a.rotation, ...a.centroid, a.shearRotation, ...a.shearCenter];
const elastic = s => e => {
    const r = s.evaluate(e);
    return {stress: [...r.force, ...r.torque], matrix: s.stiffness};
};
{
    const law = await createCosseratSimple(module);
    checkCase(0, simpleGetters(law), elastic(await createCosseratSection(module, {simple: law.values()})));
    law.setYoungModulus(2e9);
    law.setShearModulusFromPoisson(0.25);
    law.setAsRectangularSection(0.03, 0.02);
    law.setYoungModulus(3e9);
    const s1 = await createCosseratSection(module, {simple: law.values()});
    checkCase(1, lawGetters(s1.law.simple), elastic(s1));
    assert.equal(s1.law.kind, "simple");
    const c = await createCosseratSimple(module);
    c.setYoungModulus(2e9);
    c.setShearModulus(7e8);
    c.setAsCircularSection(0.04);
    checkCase(2, simpleGetters(c), null);
    c.setKsy(0.7); c.setKsz(0.9); c.setJ(1e-7); c.setArea(1.2e-3); c.setIyy(2e-7); c.setIzz(3e-7);
    checkCase(3, simpleGetters(c), elastic(await createCosseratSection(module, {simple: c.values()})));
    const given = {iyy: 2e-7, izz: 3e-7, j: 1.5e-7, shear: 8e8, young: 2.1e9, area: 1.1e-3, ksY: 0.8, ksZ: 0.85};
    const s4 = await createCosseratSection(module, {simple: given});
    checkCase(4, lawGetters(s4.law.simple), elastic(s4));
    const s5 = await createCosseratSection(module, {simple: (await createCosseratSimple(module)).values()});
    checkCase(5, [...lawGetters(s5.law.simple), ...axesGetters(s5.axes)], elastic(s5));
    const s6 = await createCosseratSection(module, {simple: given, rotation: 0.3, centroid: [0.01, -0.02],
        shearRotation: -0.2, shearCenter: [0.004, 0.006]});
    checkCase(6, [...lawGetters(s6.law.simple), ...axesGetters(s6.axes)], elastic(s6));
    const generic = await createCosseratSection(module, {generic: true});
    assert.equal(generic.law.kind, "matrix");
    checkCase(7, null, elastic(generic));
    checkCase(8, axesGetters(generic.axes), elastic(generic));
    checkCase(10, axesGetters(generic.axes), elastic(generic));
    const s9 = await createCosseratSection(module, {rigidities: [2e6, 6e5, 7e5, 1e3, 4e2, 5e2], rotation: 0.4,
        centroid: [0.02, -0.01], shearRotation: -0.3, shearCenter: [0.005, 0.003]});
    checkCase(9, axesGetters(s9.axes), elastic(s9));
    const k = Array.from({length: 6}, (_, i) => Array.from({length: 6}, (_, j) =>
        (i === j ? 100 + 50 * i : 0) + (i + j === 5 ? 3 : 0)));
    const s11 = await createCosseratSection(module, {matrix: k, rotation: 0.2, centroid: [0.01, -0.03],
        shearRotation: 0.1, shearCenter: [0.002, -0.004]});
    checkCase(11, axesGetters(s11.axes), elastic(s11));
    // Rejections keep the values.
    const before = law.values();
    assert.throws(() => law.setAsRectangularSection(0, 0.1), RangeError);
    assert.throws(() => law.setShearModulusFromPoisson(-1), RangeError);
    assert.throws(() => law.setArea(NaN), RangeError);
    assert.deepEqual(law.values(), before);
    await assert.rejects(createCosseratSection(module, {simple: {...given, area: -1}}), RangeError);
    await assert.rejects(createCosseratSection(module, {generic: true, rotation: 0.1}), RangeError);
}
{
    const damped = s => e => {
        const r = s.evaluate([0, 0, 0, 0, 0, 0], e);
        return {stress: [...r.dampingForce, ...r.dampingTorque], matrix: s.damping};
    };
    const base = (await createCosseratSimple(module)).values();
    const linear = await createCosseratSection(module, {simple: base, damping: [0, 0, 0, 0, 0, 0]});
    checkCase(12, linear.dampingLaw.coefficients, damped(linear));
    const law = await createCosseratSimple(module);
    law.setYoungModulus(2e9);
    law.setShearModulusFromPoisson(0.25);
    law.setAsRectangularSection(0.03, 0.02);
    const rayleigh = await createCosseratSection(module, {simple: law.values(), damping: 0.01});
    checkCase(13, [rayleigh.dampingLaw.beta], damped(rayleigh));
}
{
    const uniform = i => [i.uniform.density, i.uniform.area, i.uniform.iyy, i.uniform.izz, i.massPerLength,
        i.reference[0], i.reference[1], i.reference[0] + i.reference[1]];
    const adv = i => [i.massPerLength, ...i.sectionMass.massCenter, ...i.reference, ...i.principal];
    checkCase(14, uniform(await createCosseratInertia(module, {defaults: "uniform"})), null);
    checkCase(15, uniform(await createCosseratInertia(module, {density: 7800, widthY: 0.03, widthZ: 0.02})), null);
    const disk = await createCosseratInertia(module, {density: 2700, diameter: 0.04});
    checkCase(16, uniform(await createCosseratInertia(module, {density: 3000, area: disk.uniform.area,
        iyy: disk.uniform.iyy, izz: disk.uniform.izz})), null);
    checkCase(17, uniform(await createCosseratInertia(module, {density: 3000, area: 2e-3, iyy: 4e-7, izz: 5e-7})), null);
    const advanced = await createCosseratInertia(module, {defaults: "advanced"});
    assert.equal(advanced.uniform, undefined);
    checkCase(18, adv(advanced), null);
    checkCase(19, adv(advanced), null);
    const massref = {massPerLength: 2, massCenter: [0.01, -0.02], principal: [1, 1, 0],
        setInertiasPerUnitLength: [0.3, 0.5, -0.05]};
    const quirk = await createCosseratInertia(module, {...massref, compiledQuirks: true});
    checkCase(20, adv(quirk), null);
    const documented = await createCosseratInertia(module, massref);
    const direct = await createCosseratInertia(module, {massPerLength: 2, massCenter: [0.01, -0.02], reference: [0.3, 0.5, -0.05]});
    assert.deepEqual(documented.principal, direct.principal);
    assert.notDeepEqual(documented.principal, quirk.principal);
    await assert.rejects(createCosseratInertia(module, {...massref, setInertiasPerUnitLength: [0.3, -0.5, 0]}), RangeError);
}
{
    for (const [c, easy] of [[21, {widthY: 0.03, widthZ: 0.02, young: 2e9, shear: 7e8, density: 7800}],
        [22, {diameter: 0.04, young: 2e9, shear: 7e8, density: 2700}]]) {
        const s = await createCosseratBeamSection(module, {easy});
        checkCase(c, [s.massPerLength, s.inertiaJyy, s.inertiaJzz, s.drawShape.numLines(), ...s.drawShape.aabb,
            +!s.hasPlasticity], e => ({stress: s.stress(e).stress, matrix: s.stiffness(e)}));
    }
    await assert.rejects(createCosseratBeamSection(module, {easy: {diameter: -1, young: 2e9, shear: 7e8, density: 1}}), RangeError);
    const k = Array.from({length: 6}, (_, i) => Array.from({length: 6}, (_, j) => i === j ? 1e5 * (1 + i) : 0));
    const s = await createCosseratBeamSection(module, {section: {matrix: k}, inertia: {defaults: "uniform"}, plasticity: {}});
    assert.ok(s.hasPlasticity);
    const point = (await createCosseratSection(module, {matrix: k})).plasticity();
    for (const row of cos.filter(r => r[0] === 23)) {
        const e = row.slice(2, 8);
        const fresh = point.checkpoint();
        const {stress: elasticStress, history: none} = s.stress(e);
        assert.equal(none, undefined);
        const {stress, history} = s.stress(e, fresh);
        const scale = Math.max(...row.slice(8, 20).map(Math.abs));
        [...elasticStress, ...stress].forEach((x, i) => near(x, row[8 + i], `stress ${i}`, scale));
        const kscale = Math.max(...row.slice(20, 56).map(Math.abs));
        // Forward differences of the return mapping, as in C++.
        s.stiffness(e, fresh).flat().forEach((x, n) => assert.ok(Math.abs(x - row[20 + n]) <= 1e-6 * kscale, `K ${n}`));
        near(history[0], row[56], "p_strain_acc");
        assert.equal(point.advance(e).totalFlow, history[0]);
        point.reset();
    }
    assert.throws(() => s.stress([0, 0, 0, 0, 0, 0], new Float64Array(12)), RangeError);
    await assert.rejects(createCosseratBeamSection(module, {section: {matrix: k}, inertia: {defaults: "uniform"},
        plasticity: {maxIterations: 0}}), RangeError);
}
console.log("fea_sections: shapes and Cosserat sections ok");

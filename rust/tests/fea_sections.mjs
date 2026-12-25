// Replay the beam section bases of src/chrono/fea through Wasm against
// compiled Chrono: ChBeamSectionShape variants and ChBeamSection profiles.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { buildBeamSegment, buildCableSegment, createBeamSection, createCosseratBeamSection, createCosseratInertia, createCosseratSection,
    createCorotationalTetra10, createCosseratSimple, createGaussPoint, createHexahedra, createMesh, createMatrixCorotation, createRotationUtils, createSectionShape, createSpring, createTaperedTimoshenko, gaussPoints } from "../web/chrono.mjs";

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
// SetCircular has an empty body in C++: the profile stays.
base.setCircular(false);
base.setCircular(true);
assert.throws(() => base.setCircular(1), RangeError);
assert.equal(base.drawShape(), before);
assert.deepEqual(before.aabb, [-0.5, 0.5, -0.5, 0.5]);
assert.throws(() => before.points(1), RangeError);
await assert.rejects(createSectionShape(module, {radius: 0.1, resolution: 0}), RangeError);
{
    // The raw export counts the points of all lines before it reads them:
    // 65536 in all are taken, one more and a 64 x 65535 payload are refused,
    // and memory stays below 96 MiB.
    const raw = (await WebAssembly.instantiate(module)).exports;
    const shape = counts => {
        const v = [counts.length];
        for (const n of counts) { v.push(n); for (let i = 0; i < n; ++i) v.push(Math.cos(i), Math.sin(i) + i * 1e-3); }
        const offset = raw.mesh_values(v.length) >>> 0;
        new Float64Array(raw.memory.buffer, offset, v.length).set(v);
        return raw.section_shape(2);
    };
    assert.ok(shape([32768, 32768]) > 0);
    assert.equal(shape([32768, 32769]), 0);
    assert.equal(shape(Array(64).fill(65535)), 0);
    assert.ok(raw.memory.buffer.byteLength < 96 * 2 ** 20, `${raw.memory.buffer.byteLength}`);
}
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
        s.stiffness(e, fresh).flat().forEach((x, n) => assert.ok(Math.abs(x - row[20 + n]) <= 1e-14 * kscale, `K ${n}`));
        near(history[0], row[56], "p_strain_acc");
        assert.equal(point.advance(e).totalFlow, history[0]);
        point.reset();
    }
    // Below yield: the documented elastic matrix by default, the forward
    // differences of compiled Chrono with compiledQuirks (cpp:800).
    const below = cos.filter(r => r[0] === 24);
    assert.equal(below.length, 2);
    for (const row of below) {
        const e = row.slice(2, 8);
        const fresh = point.checkpoint();
        const {stress, history} = s.stress(e, fresh);
        assert.deepEqual(stress, row.slice(14, 20));
        assert.deepEqual(Array.from(history), Array.from(fresh));
        assert.deepEqual(s.stiffness(e, fresh), k);
        assert.deepEqual(point.stiffness(e), k);
        const kscale = Math.max(...row.slice(20, 56).map(Math.abs));
        for (const m of [s.stiffness(e, fresh, {compiledQuirks: true}), point.stiffness(e, {compiledQuirks: true})])
            m.flat().forEach((x, n) => assert.ok(Math.abs(x - row[20 + n]) <= 1e-14 * kscale, `below K ${n}`));
    }
    assert.ok(Math.abs(s.stiffness([0.0099999995, 0, 0, 0, 0, 0], point.checkpoint(), {compiledQuirks: true})[0][0] - 50) < 1e-6);
    assert.throws(() => s.stiffness(below[0].slice(2, 8), point.checkpoint(), {compiledQuirks: 1}), RangeError);
    assert.throws(() => s.stress([0, 0, 0, 0, 0, 0], new Float64Array(12)), RangeError);
    await assert.rejects(createCosseratBeamSection(module, {section: {matrix: k}, inertia: {defaults: "uniform"},
        plasticity: {maxIterations: 0}}), RangeError);
}
{
    // Default FPM sections of a tapered Timoshenko beam.
    const tap = await table("fea-sections-tapered.csv");
    const beam = await createTaperedTimoshenko(module, {length: 2.5, sections: [{}, {}]});
    const flat = s => [...s.stiffness.flat(), ...s.mass.flat(), ...s.damping.coefficients, s.damping.alpha,
        s.damping.shearFactor];
    assert.deepEqual(flat(beam.sectionA()), tap[0].slice(1));
    assert.deepEqual(flat(beam.sectionB()), tap[0].slice(1));
    assert.deepEqual([beam.sectionA().rotation, ...beam.sectionB().centroid, ...beam.sectionA().shearCenter], [0, 0, 0, 0, 0]);
    // C++ keeps GAyy = GAzz = 0 beside the unit Klaw of its default object
    // (entries 7 and 14); the port takes the diagonal of Klaw.
    beam.averageStiffness.flat().forEach((x, n) => assert.equal(x, n === 7 || n === 14 ? 1 : tap[1][1 + n], `average ${n}`));
    assert.deepEqual([7, 14].map(n => tap[1][1 + n]), [0, 0]);
    assert.deepEqual(beam.compiledAverageStiffness().flat(), tap[1].slice(1));
    const mixed = await createTaperedTimoshenko(module, {length: 2.5, sections: [{}, {stiffness: beam.sectionA().stiffness}]});
    assert.deepEqual([0, 1, 2].map(i => mixed.compiledAverageStiffness()[i][i]), [1, 0.2, 0.2]);
    const station = beam.station(0.3);
    [...station.stiffness.flat(), ...station.mass.flat()].forEach((x, n) =>
        assert.ok(Math.abs(x - tap[2][1 + n]) <= 1e-15, `law at 0.3, ${n}`));
    await assert.rejects(createTaperedTimoshenko(module, {length: 2.5, sections: [{stiffness: [[1]]}, {}]}), RangeError);
}
{
    // The rotutils series tables: serCoeff, serTrunc, serThrsh.
    const [misc] = await table("fea-sections-misc.csv");
    const utils = await createRotationUtils(module);
    assert.equal(misc.length, 67);
    assert.deepEqual(utils.serCoeff.flat(), misc.slice(1, 55));
    assert.deepEqual(utils.serTrunc, misc.slice(55, 61));
    assert.deepEqual(utils.serThrsh, misc.slice(61, 67));
}
{
    // ChGaussPoint: GetCoordinates, SetCoordinates, MatrB, Strain, Stress.
    const [, gp, line] = await table("fea-sections-misc.csv");
    assert.equal(gp.length, 29);
    const p = await createGaussPoint(module, {number: 3, coordinates: [0.1, -0.2, 0.3], weight: 0.5});
    assert.equal(p.getNumber(), gp[1]);
    assert.deepEqual(p.getLocalCoordinates(), gp.slice(2, 5));
    assert.deepEqual(p.getCoordinates(), gp.slice(5, 8));
    p.setCoordinates([1.5, -2.5, 3.5]);
    assert.deepEqual(p.getCoordinates(), gp.slice(8, 11));
    p.setCoordinates([4, 5, 6]);
    assert.deepEqual(p.getCoordinates(), gp.slice(11, 14));
    assert.deepEqual(p.getLocalCoordinates(), gp.slice(2, 5));
    assert.equal(p.getWeight(), gp[14]);
    // MatrB is 1 x 1; C++ leaves its entry uninitialised, the port zero.
    assert.deepEqual(p.matrB(), [[0]]);
    assert.deepEqual([p.matrB().length, p.matrB()[0].length], gp.slice(15, 17));
    assert.deepEqual(p.strain(), gp.slice(17, 23));
    assert.deepEqual(p.stress(), gp.slice(23, 29));
    assert.throws(() => p.setCoordinates([0, NaN, 0]), RangeError);
    assert.throws(() => p.setLocalCoordinates([0, 0]), RangeError);
    assert.throws(() => p.setWeight(Infinity), RangeError);
    assert.deepEqual([...p.getCoordinates(), p.getWeight()], [4, 5, 6, 0.5]);
    p.setWeight(0.75);
    assert.equal(p.getWeight(), 0.75);
    await assert.rejects(createGaussPoint(module, {coordinates: [0, 0, NaN]}), RangeError);
    await assert.rejects(createGaussPoint(module, {number: 2 ** 31}), RangeError);
    // SetIntOnLine has an empty body.
    assert.deepEqual(line, [2, 0, 0, 0, 0, 0]);
    for (let n = 0; n <= 4; ++n)
        assert.deepEqual(await gaussPoints(module, "line", n), []);
    await assert.rejects(gaussPoints(module, "line", 65), RangeError);
    await assert.rejects(gaussPoints(module, "line", -1), RangeError);
}
{
    // ChMatrixCorotation: computeCK and computeKCt, shared and per-block rotations.
    const misc = await table("fea-sections-misc.csv");
    const grid = (v, r, c) => Array.from({length: r}, (_, i) => v.slice(i * c, (i + 1) * c));
    const k = grid(misc[3].slice(1), 7, 5);
    const kt = k[0].map((_, j) => k.map(row => row[j]));
    const r1 = grid(misc[4].slice(1, 10), 3, 3), r2 = grid(misc[4].slice(10, 19), 3, 3);
    const c = await createMatrixCorotation(module);
    const results = [[c.computeCK(k, r1, 2), 5], [c.computeKCt(kt, r1, 2), 6],
        [c.computeCK(k, [r1, r2], 2), 7], [c.computeKCt(kt, [r1, r2], 2), 8]];
    for (const [m, tag] of results)
        m.flat().forEach((x, n) => assert.ok(Math.abs(x - misc[tag][1 + n]) <= 1e-15, `corotation ${tag}, ${n}`));
    assert.throws(() => c.computeCK(k, r1, 3), RangeError);
    assert.throws(() => c.computeKCt(k, r1, 2), RangeError);
    assert.throws(() => c.computeCK(k, [r1], 2), RangeError);
    assert.throws(() => c.computeCK(k, [[NaN, 0, 0], [0, 1, 0], [0, 0, 1]], 1), RangeError);
    assert.throws(() => c.computeCK([], r1, 0), RangeError);
    assert.throws(() => c.computeCK(Array.from({length: 3073}, () => [1]), r1, 1), RangeError);
    assert.deepEqual(c.computeCK(k, r1, 0).flat(), Array(35).fill(0));
    // The raw export refuses more than 2^18 entries of K or 1024 rotations
    // before it copies the input, so one call stays far below 96 MiB.
    const raw = (await WebAssembly.instantiate(module)).exports;
    const call = (rows, cols, count) => {
        const n = rows * cols + 9 * count;
        const offset = raw.mesh_values(n) >>> 0;
        const view = new Float64Array(raw.memory.buffer, offset, n);
        view.fill(0.5);
        for (let b = 0; b < count; ++b) view.set([1, 0, 0, 0, 1, 0, 0, 0, 1], rows * cols + 9 * b);
        return raw.fea_corotation(count > 1 ? 2 : 0, rows, cols, 1, count);
    };
    assert.equal(call(512, 512, 1), 512 * 512);
    assert.equal(call(3, 3, 1024), 9);
    assert.ok(raw.memory.buffer.byteLength < 96 * 2 ** 20, `${raw.memory.buffer.byteLength}`);
    assert.equal(call(513, 512, 1), 0);
    assert.equal(call(3, 3, 1025), 0);
    assert.equal(call(2800, 2800, 1), 0);
    assert.ok(raw.memory.buffer.byteLength < 96 * 2 ** 20, `${raw.memory.buffer.byteLength}`);
}
{
    // ChElementTetrahedron::GetTetrahedronNode and ChElementCorotational::UpdateRotation.
    const misc = await table("fea-sections-misc.csv");
    const r = misc[4].slice(1, 10);
    const moved = ([x, y, z]) => {
        const q = [1.1 * x + 0.05 * y, 0.95 * y, z + 0.02 * x];
        return [0, 1, 2].map(i => r[3 * i] * q[0] + r[3 * i + 1] * q[1] + r[3 * i + 2] * q[2]);
    };
    const near14 = (a, b, what) => {
        assert.equal(a.length, b.length);
        a.forEach((x, n) => assert.ok(Math.abs(x - b[n]) <= 1e-14, `${what} ${n}: ${x} vs ${b[n]}`));
    };
    const tp = [[0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1], [0.5, 0, 0], [0.5, 0.5, 0], [0, 0.5, 0], [0, 0, 0.5],
        [0.5, 0, 0.5], [0, 0.5, 0.5]];
    const tetra = (await createCorotationalTetra10(module)).element(tp, {young: 2e9, poisson: 0.3, density: 1000});
    for (let n = 0; n < 4; ++n)
        assert.deepEqual(tetra.tetrahedronNode(n), misc[9].slice(1 + 3 * n, 4 + 3 * n));
    assert.throws(() => tetra.tetrahedronNode(4), RangeError);
    near14(tetra.updateRotation(tp.map(moved)), misc[9].slice(13, 22), "tetra10 rotation");
    assert.throws(() => tetra.updateRotation(tp.slice(1).map(moved)), RangeError);
    const hp = [[0, 0, 0], [0, 0, 1], [1, 0, 1], [1, 0, 0], [0, 1, 0], [0, 1, 1], [1, 1, 1], [1, 1, 0]];
    const hexa = (await createHexahedra(module)).element("hexa8", hp, {young: 2e9, poisson: 0.3, density: 1000});
    near14(Array.from(hexa.updateRotation(hp.map(moved))), misc[10].slice(1, 10), "hexa8 rotation");
    assert.throws(() => hexa.updateRotation(hp.slice(1)), RangeError);
    assert.throws(() => hexa.updateRotation(hp.map(p => [p[0], NaN, p[2]])), RangeError);
}
{
    // ChElementSpring and ChElementBar getters.
    const misc = await table("fea-sections-misc.csv");
    const [s11, s12] = [misc[11], misc[12]];
    const xa = [0.1, 0.2, 0.3], xb = [1.2, -0.4, 0.5];
    const spring = (await createSpring(module)).spring(250, 0.3, [xa, xb]);
    assert.deepEqual([spring.getSpringCoefficient(), spring.getDampingCoefficient()], s11.slice(3, 5));
    assert.deepEqual([...spring.getNode(0), ...spring.getNode(1)], s11.slice(5, 11));
    assert.throws(() => spring.getNode(2), RangeError);
    const mesh = await createMesh(module);
    const a = mesh.addNode(xa), b = mesh.addNode(xb);
    const bar = mesh.addBar(a, b, {area: 0.02, density: 7800, young: 2.1e11, damping: 0.015});
    const p = mesh.barProperties(bar);
    assert.deepEqual([p.area, p.density, p.young, p.rayleighDamping], s12.slice(5, 9));
    assert.deepEqual([...mesh.node(p.nodes[0]).position, ...mesh.node(p.nodes[1]).position], s12.slice(9, 15));
    assert.throws(() => mesh.barProperties(bar + 1), RangeError);
}
{
    // ChBuilderBeamTaperedTimoshenko, its FPM twin, the one-end ChBuilderBeamEuler and ChBuilderCableANCF.
    const bld = await table("fea-sections-builder.csv");
    const A = [0.1, 0.2, -0.3], B = [1.5, -0.4, 0.9], up = [0, 1, 0.2];
    const axisAngle = (axis, angle) => {
        const l = Math.sqrt(axis[0] ** 2 + axis[1] ** 2 + axis[2] ** 2), s = Math.sin(angle / 2);
        return [Math.cos(angle / 2), ...axis.map(x => x / l * s)];
    };
    const na = { position: A, rotation: axisAngle([1, -1, 2], 0.4) };
    const nb = { position: B, rotation: axisAngle([0, 1, 1], -0.9) };
    const near15 = (a, b, what) => a.forEach((x, n) => assert.ok(Math.abs(x - b[n]) <= 1e-15, `${what} ${n}: ${x} vs ${b[n]}`));
    const replay = (seg, row, index, what) => {
        const n = row[1];
        assert.equal(seg.nodes.length, n + 1);
        seg.nodes.forEach((node, k) => near15([...node.position, ...node.rotation], row.slice(2 + 7 * k, 9 + 7 * k), `${what} node ${k}`));
        const base = 2 + 7 * (n + 1);
        seg.elements.forEach(([i, j], e) => {
            const r = row.slice(base + 10 * e, base + 10 * e + 10);
            assert.deepEqual([index(i), index(j)], r.slice(0, 2));
            near15(seg.referenceRotations[e].flat(), r.slice(2), `${what} element ${e}`);
        });
    };
    const two = n => k => k === 0 ? 0 : k === n ? 1 : k + 1;
    replay(await buildBeamSegment(module, { elements: 3, start: A, end: B, up }), bld[0], k => k, "points");
    const nodes = await buildBeamSegment(module, { elements: 4, start: na, end: nb, up });
    replay(nodes, bld[1], two(4), "nodes");
    replay(nodes, bld[3], two(4), "FPM nodes");
    assert.deepEqual(nodes.nodes.map(x => x.created), [false, true, true, true, false]);
    replay(await buildBeamSegment(module, { elements: 2, start: na, end: B, up }), bld[2], k => k, "node to point");
    replay(await buildBeamSegment(module, { elements: 3, start: na, end: B, up }), bld[4], k => k, "Euler node to point");
    await assert.rejects(buildBeamSegment(module, { elements: 2, start: A, end: nb, up }), RangeError);
    await assert.rejects(buildBeamSegment(module, { elements: 0, start: A, end: B }), RangeError);
    await assert.rejects(buildBeamSegment(module, { elements: 4097, start: A, end: B }), RangeError);
    await assert.rejects(buildBeamSegment(module, { elements: 2, start: A, end: B, up: [0, NaN, 0] }), RangeError);
    for (const [row, n, first] of [[bld[5], 4, 0], [bld[6], 3, 2]]) {
        const c = await buildCableSegment(module, { elements: n, a: A, b: B,
            connect: first ? { first, nodes: [[0, 1]], nodeNeighbours: [[0], [0]] } : null });
        c.positions.forEach((p, k) => near15([...p, ...c.direction], row.slice(3 + 6 * k, 9 + 6 * k), `cable node ${k}`));
        const base = 3 + 6 * (n + 1);
        assert.deepEqual(c.elements.flat().map(k => k + first), row.slice(base, base + 2 * n));
        if (first) {
            near15([c.restLength], [row[2]], "rest length");
            const flat = l => [l.length, ...l.flatMap(x => [x.length, ...x])];
            assert.deepEqual([...flat(c.nodes), ...flat(c.nodeNeighbours)], row.slice(base + 2 * n));
        }
    }
    await assert.rejects(buildCableSegment(module, { elements: 3, a: A, b: B,
        connect: { first: 4, nodes: [], nodeNeighbours: [[0], [0]] } }), RangeError);
    await assert.rejects(buildCableSegment(module, { elements: 3, a: A, b: [NaN, 0, 0] }), RangeError);
    // At most 2^18 lists each: the largest connectivity call stays far below
    // 96 MiB, also when repeated.
    const lists = c => [c, ...Array(c).fill(0)];
    const raw = (await WebAssembly.instantiate(module)).exports;
    const cable = (n, first) => {
        const v = [0, 0, 0, 1, 1, 1, ...lists(n), ...lists(n)];
        const offset = raw.mesh_values(v.length) >>> 0;
        new Float64Array(raw.memory.buffer, offset, v.length).set(v);
        return raw.fea_builder_cable(4096, 1, first);
    };
    for (let k = 0; k < 3; ++k) assert.ok(cable(2 ** 18, 2 ** 18) > 0);
    // At most 2^20 entries over both lists, checked before they are read.
    // The call itself may not grow the memory beyond its input.
    const entries = n => {
        const v = new Float64Array(9 + n);
        v.set([0, 0, 0, 1, 1, 1, 1, n]);
        const offset = raw.mesh_values(v.length) >>> 0;
        new Float64Array(raw.memory.buffer, offset, v.length).set(v);
        const before = raw.memory.buffer.byteLength;
        const r = raw.fea_builder_cable(1, 1, 0);
        assert.ok(raw.memory.buffer.byteLength - before < 32 * 2 ** 20);
        return r;
    };
    assert.ok(entries(2 ** 20) > 0);
    assert.equal(entries(2 ** 20 + 1), 0);
    assert.equal(cable(2 ** 18 + 1, 0), 0);
    assert.ok(raw.memory.buffer.byteLength < 96 * 2 ** 20, `${raw.memory.buffer.byteLength}`);
    assert.equal(entries(8e6), 0);
    const many = Array.from({ length: 2 ** 18 + 1 }, () => []);
    await assert.rejects(buildCableSegment(module, { elements: 1, a: A, b: B,
        connect: { first: 0, nodes: [], nodeNeighbours: many } }), RangeError);
    await assert.rejects(buildCableSegment(module, { elements: 1, a: A, b: B,
        connect: { first: 0, nodes: [Array(2 ** 20).fill(0)], nodeNeighbours: [[0]] } }), RangeError);
}
console.log("fea_sections: shapes, Cosserat, tapered sections, rotation series, Gauss points, corotation, element interfaces, getters and builders ok");

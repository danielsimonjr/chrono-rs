// Replay of the section classes of ChBeamSectionEuler.h through the Wasm module: artificial inertia, switches of the
// inertial matrices, setters and defaults, and free beams with a spin. Reference: src/tests/rust/euler-section.sh.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createBeamInertia, createEulerBeam, createEulerFrame, createEulerSection, createGenericEulerBeam } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(process.argv[2]));
const table = (await readFile(new URL("euler-section.csv", import.meta.url), "utf8")).trim().split("\n")
    .map(line => line.split(",").map(Number));
assert.equal(table.length, 121);
const rows = code => table.filter(r => r[0] === code).map(r => r.slice(1));
const top = v => Math.max(1e-300, ...v.map(Math.abs));
const gap = (got, want) => {
    assert.equal(got.length, want.length);
    assert.ok(got.every(Number.isFinite));
    return Math.max(...want.map((w, i) => Math.abs(got[i] - w)));
};
const error = (got, want) => gap(got, want) / top(want);
const largest = {};
const near = (name, e, bound) => {
    assert.ok(e < bound, `${name}: ${e} against ${bound}`);
    largest[name] = Math.max(largest[name] ?? 0, e);
};

const sections = await createEulerSection(source);
const mu = 1.125, massCenter = [0.007, -0.004], [y, z] = massCenter;
const placement = { rotation: 0.37, centroid: [0.004, -0.007], shearCenter: [-0.01, 0.003] };
async function section(id, artificialInertia) {
    // The section 0 keeps the damping of C++.
    const damping = id === 0 ? {} : { alpha: 0.5, beta: 0.004 };
    if (id <= 4) {
        const s = sections.simple({ rayleigh: id >= 3 });
        s.set({ artificialInertia, ...damping, ...(id > 0 ? { young: 2e7, shear: 8e6, density: 1250 } : {}) });
        if (id === 1 || id === 3) s.setRectangular(0.04, 0.025);
        if (id === 2) s.set({ area: 9e-4, iyy: 7e-8, izz: 1.2e-7, j: 1.5e-7 });
        if (id === 4) s.setCircular(0.035);
        return s.values();
    }
    if (id === 5) return { ...sections.generic(), artificialInertia, ...damping };
    if (id === 7) return { ...sections.rayleigh(), artificialInertia, ...damping };
    const law = { ea: 18000, gj: 1.2, eiy: 1.35, eiz: 2.5, ...placement, ...damping };
    if (id === 8) {
        const j = [0.00012 - mu * z * z, 0.00021 - mu * y * y, -0.00006 - mu * y * z];
        return { ...law, massPerLength: mu, massCenter, polarInertiaPerLength: j[0] + j[1],
            transverseInertiaPerLength: j, artificialInertia };
    }
    const mass = await createBeamInertia(source, { massPerLength: mu, polarInertiaPerLength: 1, massCenter, artificialInertia });
    if (id === 6) mass.setPolarInertiaAboutLine(0.0004);
    else mass.setMainInertias([0.0001, 0.00016, 0.42]);
    const { quadraticTerms, ...properties } = mass.properties();
    assert.equal(quadraticTerms, true);
    return { ...law, ...properties };
}
// The mass of a section by its area, as the element computes it.
const massOf = async s => s.area === undefined ? s : (await createEulerFrame(source, { nodes: [{ position: [0, 0, 0] },
    { position: [1, 0, 0] }], members: [{ nodes: [0, 1], up: [0, 1, 0], section: s }] })).memberProperties(0);

for (const row of rows(1)) {
    const s = await section(row[0], row[1]), m = await massOf(s);
    const inertia = await createBeamInertia(source, { ...(m.section ?? m), quadraticTerms: m.quadraticTerms ?? true });
    const mode = row[2];
    const r = inertia.section(row.slice(3, 6), row.slice(6, 9), row.slice(9, 12),
        { damping: mode !== 1, stiffness: mode !== 2, numerical: mode === 3 });
    [r.mass, r.damping, r.stiffness].forEach((matrix, k) => {
        const want = row.slice(12 + 36 * k, 48 + 36 * k), got = Array.from(matrix).flat();
        if (mode === 3 && k > 0) {
            // Both codes round alike in a section without offset.
            const centered = ![4, 6, 8, 9].includes(row[0]);
            near(centered ? "centered differences" : "differences", gap(got, want) / top(row.slice(126, 132)), centered ? 1e-9 : 1e-7);
        }
        else near("closed", error(got, want), 1e-14);
    });
    [r.quadratic, r.total].forEach((w, k) => [w.force, w.torque].forEach((v, half) => {
        const at = 120 + 6 * k + 3 * half;
        near("closed", error(Array.from(v), row.slice(at, at + 3)), 1e-14);
    }));
}

for (const row of rows(2)) {
    const s = await section(row[0], 1 / 500), m = await massOf(s), p = m.section ?? m;
    const [my, mz] = p.massCenter ?? [0, 0];
    const about = await createBeamInertia(source, p);
    const got = [p.ea, p.gj, p.eiy, p.eiz, p.rotation ?? 0, ...(p.centroid ?? [0, 0]), ...(p.shearCenter ?? [0, 0]),
        p.massPerLength, about.polarInertiaAboutLine(), p.alpha, p.beta];
    got.forEach((g, i) => near("values", error([g], [row[1 + i]]), 2e-15));
    assert.ok(Math.abs(p.polarInertiaPerLength + p.massPerLength * (my * my + mz * mz) - got[10]) <= 1e-15 * got[10]);
}

const simple = sections.simple();
const steps = [null, s => s.setRectangular(0.04, 0.025), s => s.set({ young: 2e7 }), s => s.setShearModulusFromPoisson(0.1),
    s => s.setRectangular(0.02, 0.05), s => s.setCircular(0.035), s => s.set({ shear: 8e6 }), s => s.set({ density: 1250 }),
    s => s.set({ area: 9e-4 }), s => s.set({ iyy: 7e-8 }), s => s.set({ izz: 1.2e-7 }), s => s.set({ j: 1.5e-7 }),
    s => s.set({ ksy: 0.7 }), s => s.set({ ksz: 0.9 })];
for (const row of rows(3)) {
    steps[row[0]]?.(simple);
    const v = simple.values();
    const got = [v.area, v.iyy, v.izz, v.j, v.ksy, v.ksz, v.young, v.shear, v.density];
    got.forEach((g, i) => near("values", error([g], [row[1 + i]]), 2e-15));
}
const kept = simple.values();
for (const change of [{ area: 0 }, { iyy: -1 }, { density: NaN }, { artificialInertia: -1 }, { beta: -1 }, { width: 1 },
    { rayleigh: 1 }, { young: 1e308, area: 1e10 }]) assert.throws(() => simple.set(change));
assert.throws(() => simple.setRectangular(-1, 1));
assert.throws(() => simple.setCircular(0));
assert.throws(() => simple.setShearModulusFromPoisson(-1));
assert.deepEqual(simple.values(), kept);

for (const row of rows(4)) {
    const [m, my, mz, yy, zz, angle] = row;
    const mass = await createBeamInertia(source, { massPerLength: m, polarInertiaPerLength: 1, massCenter: [my, mz], artificialInertia: 0.25 });
    assert.equal(mass.mainInertias(), null);
    mass.setMainInertias([yy, zz, angle]);
    const p = mass.properties(), j = p.transverseInertiaPerLength;
    assert.equal(p.artificialInertia, 0.25);
    near("principal", error([j[0] + m * mz * mz, j[1] + m * my * my, j[2] + m * my * mz], row.slice(6, 9)), 1e-15);
    const main = mass.mainInertias();
    near("principal", error(main.slice(0, 2), row.slice(9, 11)), 1e-15);
    // Equal moments have no axes.
    if (yy !== zz) near("principal", error(main.slice(2), row.slice(11)), 1e-15);
    for (const bad of [[0, 1, 0], [1, -1, 0], [1, 1, NaN]]) assert.throws(() => mass.setMainInertias(bad));
    assert.throws(() => mass.setPolarInertiaAboutLine(9));
    assert.deepEqual(mass.properties(), p);
}

let beam;
const bounds = [["position", 5e-15, 4e-10], ["rotation", 4e-13, 1e-8], ["speed", 2e-12, 7e-8], ["force", 3e-10, 2e-7],
    ["matrix", 1e-14, 5e-10]];
for (const row of rows(5)) {
    const [id, factor, mode, step] = row, numerical = mode === 3;
    if (step === 0) {
        const s = await section(id, factor);
        const create = s.area === undefined ? createGenericEulerBeam : createEulerBeam;
        beam = await create(source, { start: [0, 0, 0], end: [0.5, 0.25, -0.25], up: [0, 0, 1], elements: 3, ...s });
        const options = { inertiaDamping: mode !== 1, inertiaStiffness: mode !== 2, numericalInertia: numerical };
        for (let i = 0; i < 3; i++) {
            beam.setMemberOptions(i, options);
            const { inertiaDamping, inertiaStiffness, numericalInertia } = beam.memberOptions(i);
            assert.deepEqual({ inertiaDamping, inertiaStiffness, numericalInertia }, options);
            assert.equal(beam.memberProperties(i).section.artificialInertia, factor);
        }
        beam.setNodes(beam.state().nodes.map(n => ({ position: n.position, rotation: n.rotation, velocity: [0, 0, 0], spin: [12, -7, 9] })));
    } else for (let k = 0; k < 4; k++) beam.step(1 / 512, [0, 0, -9.81]);
    const { nodes, internalForces } = beam.state();
    const want = nodes.map((_, i) => row.slice(4 + 13 * i, 17 + 13 * i));
    const speeds = nodes.flatMap(n => [...n.velocity, ...n.spin]);
    const turn = Math.max(...nodes.map((n, i) => {
        const sign = Math.sign(n.rotation[0] * want[i][3] + n.rotation[1] * want[i][4]
            + n.rotation[2] * want[i][5] + n.rotation[3] * want[i][6]);
        return 2 * gap(n.rotation.map(v => sign * v), want[i].slice(3, 7));
    }));
    const errors = [gap(nodes.flatMap(n => n.position), want.flatMap(w => w.slice(0, 3))), turn,
        error(speeds, want.flatMap(w => w.slice(7))),
        gap(internalForces.flat().flatMap(l => [...l.force, ...l.torque]), row.slice(56, 92)),
        error(Array.from(beam.memberTangent(1, 1 / 512)).flat(), row.slice(92))];
    errors.forEach((e, i) => near(bounds[i][0] + (numerical ? " by differences" : ""), e, bounds[i][numerical ? 2 : 1]));
}

const euler = { massPerLength: 3, polarInertiaPerLength: 0.03 };
for (const bad of [{ artificialInertia: -1 }, { artificialInertia: NaN }, { quadraticTerms: 1 }])
    await assert.rejects(createBeamInertia(source, { ...euler, ...bad }));
const free = await createBeamInertia(source, { ...euler, artificialInertia: 0 });
assert.throws(() => free.section([0, 0, 0], [0, 0, 0], [0, 0, 0], { damping: 0 }));
assert.throws(() => free.setPolarInertiaAboutLine(0));
await assert.rejects(createEulerBeam(source, { start: [0, 0, 0], end: [1, 0, 0], up: [0, 1, 0], elements: 1, ...kept, ksy: -1 }));
console.log("euler section: 121 rows, largest errors", Object.entries(largest)
    .map(([k, e]) => `${k} ${e.toExponential(1)}`).join(", "));

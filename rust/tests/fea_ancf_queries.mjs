// Replay of the queries of the ANCF elements through the Wasm module: dimensions, nodal masses, section frames and
// displacements, checkpoint block, deflection. Reference: src/tests/rust/fea-ancf-queries.sh.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import {
    createAncfBeam3243, createAncfBeam3333, createAncfHexa3813, createAncfHexa3813x9, createAncfHexa3843,
    createAncfShell, createAncfShell3443, createAncfShell3833, createCableElement,
} from "../web/chrono.mjs";

const bytes = await readFile(process.argv[2]);
const rows = new Map();
let count = 0;
for (const line of (await readFile(new URL("fea-ancf-queries.csv", import.meta.url), "utf8")).trim().split("\n")) {
    const [kind, code, ...values] = line.split(",").map(Number);
    const key = `${kind},${code}`;
    if (!rows.has(key)) rows.set(key, []);
    rows.get(key).push(values);
    count++;
}
assert.equal(count, 95);
const row = (kind, code) => rows.get(`${kind},${code}`);

const largest = {};
// Absolute below 1 and relative above.
function near(name, got, want, bound) {
    assert.equal(got.length, want.length);
    for (let i = 0; i < want.length; i++) {
        const e = Math.abs(got[i] - want[i]) / Math.max(1, Math.abs(want[i]));
        assert.ok(e <= bound, `${name}[${i}]: ${got[i]} against ${want[i]}: ${e}`);
        largest[name] = Math.max(largest[name] ?? 0, e);
    }
}
const FRAME = 2e-15;
const MASS = 5e-14;

const isotropic = { type: "isotropic", density: 1000, young: 2e6, poisson: 0.3 };
const beam = { ...isotropic, shearFactorY: 0.8, shearFactorZ: 0.9 };
const layers = [[0.04, 0.2], [0.06, -0.1]].map(([thickness, angle]) => ({ thickness, angle, material: isotropic }));
const lengths = { lengthX: 1, lengthY: 1.1, lengthZ: 0.9 };
const section = { lengthX: 1, thicknessY: 0.1, thicknessZ: 0.2, material: beam };
const plate = { lengthX: 1, lengthY: 1.1, offset: 0.01, layers };
const solids = [
    [3243, createAncfBeam3243, section], [3333, createAncfBeam3333, section], [3443, createAncfShell3443, plate],
    [3833, createAncfShell3833, plate], [3843, createAncfHexa3843, { ...lengths, material: isotropic }],
];
const incoming = [1, 2, 3, 4, 5, 6];
for (const [kind, create, spec] of solids) {
    const [x0] = row(kind, 0), [x] = row(kind, 1);
    const e = (await create(bytes)).element(x0, spec);
    assert.deepEqual([...e.dimensions()], row(kind, 3)[0]);
    near("masses", [...e.nodalMasses()].map(m => 0.25 + m), row(kind, 4)[0], MASS);
    for (const r of row(kind, 5)) {
        const f = e.sectionFrame(x, r.slice(0, 3));
        near("frames", [...f.point, ...f.rotation], r.slice(3), FRAME);
    }
    for (const r of row(kind, 6)) {
        const d = e.sectionDisplacement(x, r.slice(0, 3), { compiledQuirks: true, incoming });
        assert.deepEqual([...d.displacement, ...d.rotation], r.slice(3));
    }
    for (const r of row(kind, 7) ?? []) {
        const w = e.sectionForceTorque([1, 2, 3], [4, 5, 6]);
        assert.deepEqual([...e.sectionStrain([1, 2, 3]), ...w.force, ...w.torque], r.slice(1));
    }
    // Documented: the displacement from the reference coordinates.
    const p = row(kind, 5)[1].slice(0, 3);
    const d = e.sectionDisplacement(x, p, { incoming });
    const [a, b] = [e.sectionFrame(x0, p), e.sectionFrame(x, p)];
    near("displacement", [...d.displacement], [...b.point].map((v, i) => v - a.point[i]), 0);
    assert.ok(Math.hypot(...d.rotation) > 1e-3);
    assert.throws(() => e.sectionFrame(new Array(x.length).fill(0), p));
    assert.throws(() => e.sectionFrame(x, [NaN, 0, 0]));
    assert.throws(() => e.sectionDisplacement(x, p, { compiledQuirks: 1 }));
    assert.throws(() => e.sectionDisplacement(x, p, { incoming: [1] }));
}
{
    const [x0] = row(3833, 0);
    const api = await createAncfShell3833(bytes);
    assert.deepEqual([...api.element(x0, { layers }).dimensions()], [0, 0, 0.1]);
    assert.throws(() => api.element(x0, { layers, lengthX: 1 }));
    assert.throws(() => api.element(x0, { layers, lengthX: 1, lengthY: -1 }));
}
{
    const [x0] = row(3423, 0), [x] = row(3423, 1), [v] = row(3423, 2);
    const e = (await createAncfShell(bytes)).element(x0, plate);
    const p = e.properties();
    assert.deepEqual([p.lengthX, p.lengthY, p.thickness], row(3423, 3)[0]);
    near("masses", [...e.nodalMasses()].map(m => 0.25 + m), row(3423, 4)[0], MASS);
    const compiledQuirks = true;
    for (const [u, w, , ...want] of row(3423, 5)) {
        const f = e.sectionFrame(x, u, w);
        near("frames", [...f.point, ...f.rotation], want, FRAME);
    }
    for (const [u, w, , ...want] of row(3423, 6)) {
        const d = e.sectionDisplacement(x, u, w, { compiledQuirks });
        near("frames", [...d.displacement, ...d.rotation], want, FRAME);
        const documented = e.sectionDisplacement(x, u, w).displacement;
        const [a, b] = [x0, x].map(c => e.sectionPoint(c, u, w));
        near("displacement", [...documented], [...b].map((c, i) => c - a[i]), 0);
    }
    for (const [u, w, , ...want] of row(3423, 8)) {
        near("frames", e.sectionPoint(x, u, w), want.slice(0, 3), FRAME);
        near("frames", e.sectionVelocityNorm(v, u, w, { compiledQuirks }), want.slice(3, 6), FRAME);
        near("frames", e.sectionVelocityNorm(v, u, w, { compiledQuirks, incoming: [1, 2, 3] }), want.slice(6), FRAME);
        assert.deepEqual(e.sectionVelocityNorm(v, u, w, { incoming: [1, 2, 3] }), e.sectionPoint(v, u, w));
    }
    near("frames", [e.deflection(x0), e.deflection(x)], row(3423, 9)[0], FRAME);
    const empty = e.internalState();
    e.state(x0), e.state(x, v);
    const [block] = row(3423, 10);
    near("checkpoint", e.internalState(), block, 1e-11);
    const kept = e.internalState();
    for (const bad of [[], block.slice(1), block.with(0, 1), block.with(8, 4)]) {
        assert.throws(() => e.loadInternalState(bad));
        assert.deepEqual(e.internalState(), kept);
    }
    e.loadInternalState(empty);
    assert.deepEqual(e.internalState(), empty);
    e.loadInternalState(block);
    assert.deepEqual([...e.internalState()], block);
}
{
    const [x0] = row(3813, 0), [x] = row(3813, 1);
    const e = (await createAncfHexa3813(bytes)).element(x0, { ...lengths, young: 2e6, poisson: 0.3, density: 1000 });
    assert.equal(e.properties().number, 0);
    e.setOptions({ number: 7, jacobianType: "numerical" });
    const p = e.properties();
    assert.deepEqual([...p.lengths], row(3813, 3)[0]);
    assert.deepEqual([p.number, ...p.initialPositions.flatMap(v => [...v])], row(3813, 11)[0]);
    const eas = Array.from({ length: 9 }, (_, i) => 0.01 * (i + 1));
    e.setEas(eas);
    assert.deepEqual([p.density, ...p.eas, ...e.properties().eas], [1000, ...new Array(9).fill(0), ...eas]);
    const f = e.forces(x);
    near("brick", [...f.forces, ...f.eas], row(3813, 12)[0], 1.5e-12);
    for (const bad of [{ number: 1.5 }, { number: 2 ** 31 }, { jacobianType: "other" }]) assert.throws(() => e.setOptions(bad));
    assert.throws(() => e.forces(x.with(0, NaN)));
    e.setOptions({ number: 7 });
    assert.notDeepEqual([...e.forces(x).eas], row(3813, 12)[0].slice(24));

    const nine = (await createAncfHexa3813x9(bytes)).element([...x0, ...new Array(9).fill(0)], { ...lengths, young: 2e6, poisson: 0.3, density: 1000 });
    assert.deepEqual([nine.properties().density, ...nine.properties().dimensions], [1000, ...row(38139, 3)[0]]);
}
{
    const vectors = v => [0, 3, 6, 9].map(i => v.slice(i, i + 3));
    const [q0, q] = [row(0, 0)[0], row(0, 1)[0]].map(vectors);
    const api = await createCableElement(bytes);
    const e = api.element(api.section(0.02, { young: 1e8 }), q0);
    const { section: s, linearDensity } = e.properties();
    near("cable", [s.area, s.inertia, s.young, s.density, linearDensity], row(0, 3)[0], 1e-15);
    near("cable", [e.currentLength(q)], row(0, 13)[0], 0);
    for (const [eta, , , ...want] of row(0, 6)) assert.deepEqual(e.section(eta, q, q).displacement.flat(), want);
    for (const [eta, ...want] of row(0, 7)) {
        const w = e.sectionForceTorque(eta, q, { compiledQuirks: true, incoming: [[1, 2, 3], [4, 5, 6]] });
        assert.deepEqual([...w.force, ...w.torque], want);
    }
    // Uniform stretch 1.1 of a straight cable: the traction is the end force of the element.
    const straight = k => [[0, 0, 0], [k, 0, 0], [2 * k, 0, 0], [k, 0, 0]];
    const zero = straight(0);
    const c = api.element(api.section(0.02, { young: 1e8 }), straight(1));
    const w = c.sectionForceTorque(-0.4, straight(1.1));
    near("cable", [w.force[0] / 1e5], [c.forces(straight(1.1), zero)[0] / 1e5], 1e-15);
    assert.deepEqual([...w.force.slice(1), ...w.torque], [0, 0, 0, 0, 0]);
    // The apex of the parabola y = c x^2 / 2 has no stretch: the moment is E I c and the traction -E I c^2.
    const bend = 0.1, ei = 1e8 * Math.PI / 4 * 1e-8;
    const arc = c.sectionForceTorque(0, [[-1, bend / 2, 0], [1, -bend, 0], [1, bend / 2, 0], [1, bend, 0]]);
    near("cable", [arc.torque[2] / ei, arc.force[0] / ei], [bend, -bend * bend], 1e-15);
    assert.throws(() => c.sectionForceTorque(2, straight(1)));
    assert.throws(() => c.sectionForceTorque(0, zero));
    assert.throws(() => c.currentLength(straight(NaN)));
}
console.log(`fea ancf queries: ${count} rows, largest errors ${Object.entries(largest).map(([k, v]) => `${k} ${v}`).join(", ")}`);

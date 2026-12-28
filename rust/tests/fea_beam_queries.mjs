// Replay of the settings and queries of ChElementBeam and of its Euler, tapered Timoshenko, IGA and cable classes that
// the element replays leave out, through the Wasm module. Reference: src/tests/rust/fea-beam-queries.sh.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createCableElement, createEulerFrame, createIgaBeam, createTaperedTimoshenko } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(process.argv[2]));
const table = (await readFile(new URL("fea-beam-queries.csv", import.meta.url), "utf8")).trim().split("\n")
    .map(line => line.split(",").map(Number));
assert.equal(table.length, 65);
const rows = (code, item) => {
    const out = table.filter(r => r[0] === code && r[1] === item).map(r => r.slice(2));
    assert.ok(out.length > 0);
    return out;
};
class Reader {
    constructor(values) { this.values = values; this.at = 0; }
    take(n) {
        const out = this.values.slice(this.at, this.at + n);
        assert.equal(out.length, n);
        this.at += n;
        return out;
    }
    pose() { return { position: this.take(3), rotation: this.take(4) }; }
    node() { return { ...this.pose(), velocity: this.take(3), spin: this.take(3) }; }
    end() { assert.equal(this.at, this.values.length); }
}
// Bounds of the absolute errors. Measured: axes 2.2e-16, forces 2.0e-11, matrix 1.2e-12, difference 1.7e-8, pose 1.4e-15,
// wrench 2.6e-11, load 1.8e-15, tapered 1.8e-12, taperedLoad 2.4e-14, taperedStrain 5.3e-16, iga 4.4e-16, stress 2.8e-14,
// cable 2.3e-13.
const bounds = {
    axes: 2e-15, forces: 1e-10, matrix: 1e-11, difference: 1e-7, pose: 1e-14, strain: 1e-13, wrench: 1e-10, load: 1e-14, tapered: 1e-11,
    taperedLoad: 2e-13, taperedStrain: 5e-15, iga: 4e-15, stress: 2e-13, cable: 2e-12,
};
const largest = {};
function near(name, got, want) {
    assert.equal(got.length, want.length, name);
    for (let i = 0; i < want.length; i++) {
        const e = Math.abs(got[i] - want[i]);
        assert.ok(e <= bounds[name], `${name}[${i}]: ${got[i]} against ${want[i]}`);
        largest[name] = Math.max(largest[name] ?? 0, e);
    }
}
const flat = loads => loads.flatMap(l => [...l.force, ...l.torque]);
const wrench = v => ({ force: v.slice(0, 3), torque: v.slice(3, 6) });

const material = { density: 1000, young: 2e7, shear: 8e6 };
const offsets = { rotation: 0.37, centroid: [0.004, -0.007], shearCenter: [-0.01, 0.003] };
const sections = [
    { diameter: 0.035, ...material, alpha: 0.125, beta: 0.002 },
    { widthY: 0.04, widthZ: 0.025, ...material, ...offsets, alpha: 0.5, beta: 0.004 },
    { ea: 18000, gj: 1.2, eiy: 1.35, eiz: 2.5, massPerLength: 1.125, polarInertiaPerLength: 0.00025,
        massCenter: [0.007, -0.004], ...offsets, alpha: 0.25, beta: 0.003 },
];
async function euler(item, scale = 1) {
    const r = new Reader(rows(0, item)[0]);
    const nodes = [r.pose(), r.pose()];
    if (scale !== 1) nodes[1].position = nodes[1].position.map((x, i) => {
        const a = nodes[0].position[i];
        return a + scale * (x - a);
    });
    return createEulerFrame(source, {
        nodes, members: [{ nodes: [0, 1], up: [0, 1, 0], section: sections[item] }],
    });
}

for (let item = 0; item < 3; item++) {
    const beam = await euler(item);
    const { section, restLength, imposedRotation } = beam.memberProperties(0);
    assert.equal(imposedRotation, null);
    near("load", [section.ea, section.gj, section.eiy, section.eiz, section.rotation, ...section.centroid,
        ...section.shearCenter, section.alpha, section.beta, section.massPerLength, restLength], rows(1, item)[0]);
    let imposed = null;
    const original = beam;
    for (const row of rows(2, item)) {
        const r = new Reader(row);
        r.take(1);
        const q = r.take(4);
        const [corotate, numerical, length, how] = r.take(4);
        const beam = how === 2 ? await euler(item, 1.02) : original;
        const nodes = [r.node(), r.node()];
        const next = q.some(x => x !== 0) ? q : null;
        // Setting the same rotation again would turn the same axes.
        if (next) beam.setImposedRotation(0, next);
        else if (imposed) beam.clearImposedRotation(0);
        imposed = next;
        assert.deepEqual(beam.memberProperties(0).imposedRotation, next);
        beam.setMemberOptions(0, { corotate: corotate === 1, numericalTangent: numerical === 1 });
        if (how === 1) beam.setRestLength(0, length);
        beam.setNodes(nodes);
        near("axes", beam.memberFrames(0).current, r.take(4));
        near("forces", flat(beam.state().internalForces[0]), r.take(12));
        near(numerical ? "difference" : "matrix", beam.memberTangent(0, 1 / 8).flat(), r.take(144));
        for (const eta of [-0.6, 0.25, 1]) {
            const s = beam.station(0, eta);
            near("pose", [...s.displacement, ...s.rotationVector, ...s.position, ...s.rotation], r.take(13));
            const force = r.take(6);
            near("wrench", [...s.force, ...s.torque], force);
            near("strain", beam.sectionStrain(0, eta), r.take(3));
            // The axial force of the compiled class is E A times the extension.
            if (!next) near("load", [beam.sectionStrain(0, eta)[0]], [force[0] / section.ea]);
        }
        r.end();
    }
    beam.setRestLength(0, restLength);
    for (const row of rows(3, item)) {
        const r = new Reader(row);
        const uvw = r.take(3), load = wrench(r.take(6));
        const { loads, jacobian } = beam.volumeLoad(0, uvw, load);
        near("load", flat(loads), r.take(12));
        near("load", [jacobian, 4 * jacobian], r.take(2));
        r.end();
        near("load", flat(beam.pointLoad(0, uvw[0], load)), flat(loads));
    }
    near("strain", beam.sectionStrain(0, 0.25), rows(4, item)[0]);
    assert.deepEqual(beam.sectionStrain(0, 0.25, { compiledQuirks: true, incoming: [1, 2, 3] }), [1, 2, 3]);

    // Refused settings leave the beam as it was.
    const before = [beam.state(), beam.memberProperties(0)];
    for (const bad of [0, -1, NaN, Infinity, 1e300]) {
        assert.throws(() => beam.setRestLength(0, bad));
        assert.throws(() => beam.setRestLength(0, bad, { compiledQuirks: true }));
    }
    for (const bad of [[2, 0, 0, 0], [0, 0, 0, 0], [1, NaN, 0, 0], [1, 0, 0], null])
        assert.throws(() => beam.setImposedRotation(0, bad));
    assert.throws(() => beam.setImposedRotation(1, [1, 0, 0, 0]));
    assert.throws(() => beam.clearImposedRotation(1));
    const { nodes } = before[0];
    const pose = ({ position, rotation }) => ({ position, rotation });
    assert.throws(() => beam.setNodes([pose(nodes[0])]));
    assert.throws(() => beam.setNodes([pose(nodes[0]), pose(nodes[0])]));
    assert.throws(() => beam.setNodes([pose(nodes[0]), { ...pose(nodes[1]), rotation: [1, 1, 0, 0] }]));
    assert.throws(() => beam.sectionStrain(0, 1.5));
    assert.throws(() => beam.volumeLoad(0, [0, 0, 1.5], {}));
    assert.deepEqual([beam.state(), beam.memberProperties(0)], before);
}

{
    const L = 0.875;
    const section = end => {
        const pick = (a, b) => end ? b : a;
        const stiffness = Array.from({ length: 6 }, () => Array(6).fill(0));
        [4000, 1200, 1050, 10, 15, 20].forEach((d, i) => {
            stiffness[i][i] = d * (end ? 0.5 + 0.125 * i : 1);
            for (let j = 0; j < i; j++) stiffness[i][j] = stiffness[j][i] = (i + j + 1) * pick(0.125, -0.125);
        });
        return { stiffness, rotation: pick(-0.375, 0.25), centroid: [pick(-0.01, 0.04), pick(0.02, -0.03)],
            shearCenter: [pick(0.03, -0.02), pick(-0.05, 0.05)],
            mass: { massPerLength: pick(2, 1), moments: [pick(0.025, 0.035), pick(0.04, 0.055), pick(0.003, -0.006)],
                firstMoments: [pick(0.02, 0.01), pick(-0.03, 0.04)] } };
    };
    const beam = await createTaperedTimoshenko(source, { length: L, sections: [section(0), section(1)] });
    for (const row of rows(10, 0)) {
        const r = new Reader(row);
        const [u] = r.take(1), load = wrench(r.take(6));
        near("taperedLoad", flat(beam.pointLoad(u, load).loads), r.take(12));
        const compiled = beam.pointLoad(u, load, { compiledQuirks: true });
        near("taperedLoad", flat(compiled.loads), r.take(12));
        near("taperedLoad", [compiled.jacobian, compiled.volumeJacobian], r.take(2));
        r.end();
    }
    assert.throws(() => beam.pointLoad(1.01, {}));
    assert.throws(() => beam.pointLoad(0, { force: [NaN, 0, 0] }));
    const reference = [{ position: [0, 0, 0] }, { position: [L, 0, 0] }];
    const unit = reference.map(p => ({ ...p, rotation: [1, 0, 0, 0] }));
    const product = ([a, b, c, d], [w, x, y, z]) => [a * w - b * x - c * y - d * z, a * x + b * w + c * z - d * y,
        a * y - b * z + c * w + d * x, a * z + b * y - c * x + d * w];
    const conjugate = ([w, x, y, z]) => [w, -x, -y, -z];
    const rotate = (q, v) => product(product(q, [0, ...v]), conjugate(q)).slice(1);
    let free;
    for (const [k, row] of rows(12, 0).entries()) {
        const r = new Reader(row);
        r.take(1);
        const rotation = r.take(4);
        const nodes = [r.node(), r.node()].map(({ spin, ...n }) => ({ ...n, angularVelocity: rotate(n.rotation, spin) }));
        const options = rotation.some(x => x !== 0) ? { imposed: { rotation, free } } : {};
        assert.equal("imposed" in options, k === 1 || k === 2);
        const response = beam.response(unit, nodes, options);
        if (!options.imposed) free = response.rotation;
        near("tapered", product(response.rotation, conjugate(response.imposedTurn)), r.take(4));
        near("tapered", flat(response.internal), r.take(12));
        const station = beam.station(0.25, response.displacement, response.imposedTurn);
        near("tapered", station.wrench, r.take(6));
        r.end();
        if (k === 0) {
            const strain = rows(11, 0)[0];
            const quirks = { compiledQuirks: true, incoming: [1, 2, 3] };
            assert.deepEqual(beam.sectionStrain(0.25, response.displacement, quirks), quirks.incoming);
            near("taperedStrain", station.axialBending, strain.slice(0, 3));
            assert.deepEqual(beam.sectionStrain(0.25, response.displacement), station.axialBending);
            assert.throws(() => beam.sectionStrain(1.5, response.displacement, quirks));
            assert.throws(() => beam.sectionStrain(0.25, response.displacement, { compiledQuirks: 1 }));
            near("taperedStrain", station.strain, strain.slice(3));
            near("taperedStrain", station.axialBending, [strain[3], strain[7], strain[8]]);
        }
        assert.throws(() => beam.response(unit, nodes, { imposed: { rotation: [2, 0, 0, 0], free: [1, 0, 0, 0] } }));
        assert.throws(() => beam.response(unit, nodes, { imposed: { rotation: [1, 0, 0, 0] } }));
        assert.throws(() => beam.station(0.25, response.displacement, [2, 0, 0, 0]));
    }
}

{
    const poses = code => { const r = new Reader(rows(code, 0)[0]); return Array.from({ length: 4 }, () => r.pose()); };
    const reference = poses(20), nodes = poses(21);
    const definition = {
        reference, knots: [0, 1, 2, 2, 4, 5, 6, 7], integrationPoints: 4,
        section: { rigidities: [64, 96, 128, 160, 192, 224], damping: [0, 0, 0, 0, 0, 0] },
        inertia: { massPerLength: 7, massCenter: [-0.04, 0.1], principal: [0.35, 0.09, -0.56] },
    };
    const beam = await createIgaBeam(source, definition);
    const alternate = nodes.map((node, i) => i % 2 ? node : { ...node, rotation: node.rotation.map(x => -x) });
    for (const eta of [-1, 0, 0.25, 1]) {
        const a = beam.sectionDisplacement(nodes, eta);
        const b = beam.sectionDisplacement(alternate, eta);
        near("iga", b.rotationVector, a.rotationVector);
        assert.deepEqual(a.displacement, b.displacement);
    }
    const law = beam.sectionLaw();
    assert.equal(law.massPerLength, 7);
    assert.deepEqual(law.stiffness.map((r, i) => r[i]), definition.section.rigidities);
    assert.ok(law.damping.flat().every(x => x === 0));
    for (const row of rows(23, 0)) {
        const r = new Reader(row);
        const [eta] = r.take(1), start = r.pose(), now = r.pose();
        const frame = beam.sectionFrame(nodes, eta);
        near("iga", [...frame.position, ...frame.rotation], [...now.position, ...now.rotation]);
        const { displacement, rotationVector } = beam.sectionDisplacement(nodes, eta);
        near("iga", displacement, now.position.map((x, i) => x - start.position[i]));
        const angle = Math.hypot(...rotationVector);
        const turn = [Math.cos(angle / 2), ...rotationVector.map(x => x / angle * Math.sin(angle / 2))];
        const [w, x, y, z] = turn, [a, b, c, d] = start.rotation;
        near("iga", [w * a - x * b - y * c - z * d, w * b + x * a + y * d - z * c, w * c - x * d + y * a + z * b,
            w * d + x * c - y * b + z * a], now.rotation);
    }
    for (const row of rows(24, 0)) {
        const { strain, all } = beam.sectionStrain(nodes, row[0]);
        near("iga", all, row.slice(1, 7));
        near("iga", strain, [row[1], row[5], row[6]]);
        const { force, torque } = beam.sectionForceTorque(nodes, row[0]);
        near("stress", [...force, ...torque], row.slice(7, 13));
        near("iga", strain, row.slice(13, 16));
        near("stress", [...force, ...torque], row.slice(16));
    }
    for (const eta of [-1.01, 2, NaN]) assert.throws(() => beam.sectionFrame(nodes, eta));
    assert.throws(() => beam.sectionStrain(nodes.slice(1), 0));
    const offGrid = rows(25, 0)[0];
    const { displacement, rotationVector } = beam.sectionDisplacement(nodes, 0.5);
    const { force, torque } = beam.sectionForceTorque(nodes, 0.5);
    near("iga", [...displacement, ...rotationVector], offGrid.slice(0, 6));
    near("stress", [...force, ...torque], offGrid.slice(6, 12));
    near("iga", beam.sectionStrain(nodes, 0.5).strain, offGrid.slice(12));
    // Historical compatibility retains the old no-op for explicitly requested quirks.
    const quirks = { compiledQuirks: true, incoming: [[1, 2, 3], [4, 5, 6]] };
    const moved = beam.sectionDisplacement(nodes, 0.5, quirks), loads = beam.sectionForceTorque(nodes, 0.5, quirks);
    const same = beam.sectionStrain(nodes, 0.5, { compiledQuirks: true, incoming: [1, 2, 3] });
    assert.deepEqual([...moved.displacement, ...moved.rotationVector, ...loads.force, ...loads.torque, ...same.strain],
        [...quirks.incoming.flat(), ...quirks.incoming.flat(), ...quirks.incoming[0]]);
    for (const name of ["sectionDisplacement", "sectionForceTorque"]) {
        assert.throws(() => beam[name](nodes, 1.5, quirks));
        assert.throws(() => beam[name](nodes, 0.5, { compiledQuirks: 1 }));
        assert.throws(() => beam[name](nodes, 0.5, { compiledQuirks: true, incoming: [1, 2, 3] }));
    }
    assert.throws(() => beam.sectionStrain(nodes, 0.5, { compiledQuirks: true, incoming: [1, NaN, 3] }));
    const plastic = await createIgaBeam(source, { ...definition, plasticity: {} });
    assert.equal(plastic.sectionStrain(nodes, 0.5).all.length, 6);
    assert.throws(() => plastic.sectionForceTorque(nodes, 0.5));
}

{
    const block = v => [0, 3, 6, 9].map(i => v.slice(i, i + 3));
    const cable = await createCableElement(source);
    const section = cable.section(0.02, { young: 1e8, density: 1000, alpha: 0.01 });
    const reference = block(rows(30, 0)[0]);
    const element = cable.element(section, reference), other = cable.element(section, reference);
    const state = rows(31, 0)[0], q = block(state), v = block(state.slice(12));
    const want = rows(32, 0)[0], before = element.forces(q, v);
    for (const bad of [0, -1, NaN, 1e200]) assert.throws(() => element.setRestLength(bad));
    assert.deepEqual(element.forces(q, v), before);
    element.setRestLength(1.02 * element.restLength);
    // Another element of the instance keeps its own length, and this one keeps the set length after it.
    assert.deepEqual(other.forces(q, v), before);
    near("cable", [element.restLength, element.totalMass, ...element.forces(q, v)], want.slice(0, 14));
    const { strain, curvature } = element.section(0.25, q, v);
    near("cable", [strain, curvature], want.slice(14));
    assert.ok(element.sectionForceTorque(0.25, reference).force[0] < -0.01 * section.young * section.area);
}
console.log("fea beam queries: 65 rows, largest errors", Object.entries(largest)
    .map(([k, e]) => `${k} ${e.toExponential(1)}`).join(", "));

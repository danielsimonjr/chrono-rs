import assert from "node:assert/strict";
import {readFile} from "node:fs/promises";
import {createCosseratInertia, createCosseratSection, createBeamInertia} from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("cosserat-section.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
const axes = {rotation: .37, centroid: [.004,-.007], shearRotation: -.25, shearCenter: [-.01,.003]};
const moduli = {young: 2e7, shear: 8e6};
const matrix = Array.from({length: 6}, (_, i) =>
    Float64Array.from({length: 6}, (_, j) => i === j ? 100 + 10*i : .125*(i+1)*(j+1)));
const circle = {...moduli, diameter: .035};
const definitions = [
    circle, {...moduli, widthY: .025, widthZ: .04},
    {...moduli, widthY: .04, widthZ: .025, ...axes},
    {rigidities: [18000,7400,5100,1.2,1.35,2.5], ...axes},
    {matrix}, {matrix, ...axes},
];
for (const [trial, model] of definitions.entries()) {
    const damping = trial % 2 ? 1/128 : [1,2,3,.25,.375,.5];
    const section = await createCosseratSection(source, {...model, damping});
    for (let sample = 0; sample < 8; ++sample) {
        const row = rows.shift();
        assert.deepEqual(row.slice(0,2), [trial, sample]);
        const r = section.evaluate(row.slice(2,8), new Float64Array(row.slice(8,14)));
        const actual = [...r.force, ...r.torque, ...r.dampingForce, ...r.dampingTorque,
            ...section.stiffness.flat(), ...section.damping.flat()];
        if (trial === 5) actual.push(...section.transform.flat());
        assert.equal(row.length, 14 + actual.length);
        actual.forEach((x,i) => {
            const y = row[14+i];
            assert.ok(Math.abs(x-y) <= 1e-13*(1+Math.abs(y)), [trial,sample,i,x,y].join(", "));
        });
    }
}
assert.equal(rows.length, 0);

const model = {rigidities: [10,4,8,1,2,3], centroid: [.25,-.5], shearCenter: [-.25,.125]};
const section = await createCosseratSection(source, model);
const strain = [.5,1,-.5,0,0,0];
const expected = {force: [5,4,-4], torque: [.5,-2.5,-1.25], dampingForce: [0,0,0], dampingTorque: [0,0,0]};
assert.deepEqual(section.evaluate(strain), expected);
// Matrix snapshots can be used as workspace without mutating Wasm state.
section.stiffness[0].fill(NaN);
for (const bad of [null, [], Array(6), "123456", [0,1,2,3,4,NaN], Array(6).fill(Number.MAX_VALUE)]) {
    assert.throws(() => section.evaluate(bad), RangeError);
}
assert.throws(() => section.evaluate(strain, [1,2,3]), RangeError);
assert.deepEqual(section.evaluate(strain), expected);
for (const bad of [null, {}, {matrix: [strain]}, {matrix: Array(6)}, {matrix, diameter: 1},
    {...model, matrix}, {...model, rigidities: [1,1,1,1,0,1]}, {...model, centroid: [0]},
    {...model, damping: -1}, {...model, damping: [1]}, {...model, damping: [1,2,3,-1,2,3]},
    {...circle, shear: 0}, {...circle, widthY: 1}, {...circle, diameter: -1},
    {...circle, shearRotation: Infinity}, {...circle, unknown: false}]) {
    await assert.rejects(createCosseratSection(source, bad), RangeError);
}

// Malformed raw packets cannot replace the most recent valid section.
const {exports: wasm} = await WebAssembly.instantiate(source);
function write(values) {
    const ptr = wasm.mesh_values(values.length);
    new Float64Array(wasm.memory.buffer, ptr, values.length).set(values);
}
const zeros = Array(6).fill(0);
write([...zeros, ...zeros]);
assert.equal(wasm.cosserat_resultants(), 0);
const input = [...zeros, ...model.rigidities, 0];
write(input);
assert.equal(wasm.cosserat_section(2), 130);
for (const [type, values] of [[6,input],[2,input.slice(1)],[2,[...input,1]],[2,[...zeros,...zeros,0]]]) {
    write(values);
    assert.equal(wasm.cosserat_section(type), 0);
}
for (const n of [11,13]) {
    write(Array(n).fill(0));
    assert.equal(wasm.cosserat_resultants(), 0);
}
write([...strain,...zeros]);
assert.equal(wasm.cosserat_resultants(), 12);
assert.equal(new Float64Array(wasm.memory.buffer, wasm.output_buffer(), 12)[0], 5);

const meshCsv = await readFile(new URL("cosserat-mesh.csv", import.meta.url), "utf8");
const meshRows = meshCsv.trim().split("\n").map(line => line.split(",").map(Number));
const vertices = [[0,0],[.04,0],[.04,.01],[.01,.01],[.01,.03],[0,.03]];
const triangles = [[0,1,3],[1,2,3],[0,3,5],[3,4,5]];
const graded = Array.from({length: 9}, (_, i) => ({young: 2e7+1e6*i, shear: 8e6-2e5*i}));
const meshCases = [
    {widthY: .04, widthZ: .025, materials: [moduli]},
    {diameter: .035, materials: [moduli]},
    {vertices, triangles, materials: [moduli]},
    {vertices, triangles, materials: graded.slice(0,6)},
    {vertices, triangles: triangles.map(([a,b,c]) => new Uint32Array([a,c,b])), materials: graded.slice(0,6)},
    {vertices: [...vertices, [-.01,-.02],[-.02,-.01],[-.01,-.01]],
        triangles: [...triangles, [6,7,8]], materials: graded},
];
for (const [trial, mesh] of meshCases.entries()) {
    const cut = await createCosseratSection(source, {mesh, damping: .125});
    assert.equal(cut.vertexStresses(zeros).length, [4,14,6,6,6,9][trial]);
    for (let sample = 0; sample < 8; ++sample) {
        const row = meshRows.shift();
        assert.equal(row.length, 14);
        assert.deepEqual(row.slice(0,2), [trial, sample]);
        const input = row.slice(2,8);
        const r = cut.evaluate(input, input);
        const viscous = [...r.dampingForce, ...r.dampingTorque];
        [...r.force, ...r.torque].forEach((x,i) => {
            const y = row[8+i];
            const tol = 1e-13*(1+Math.abs(y));
            assert.ok(Math.abs(x-y) < tol, [trial,sample,i,x,y].join(", "));
            assert.ok(Math.abs(8*viscous[i]-y) < tol);
            if (sample < 6) assert.ok(Math.abs(cut.stiffness[i][sample]-y) < tol);
        });
    }
}
assert.equal(meshRows.length, 0);

const single = {vertices: [[0,0],[1,0],[0,1]], triangles: [[0,1,2]], materials: [{young: 10, shear: 2}]};
const cut = await createCosseratSection(source, {mesh: single});
const pointStrain = [1,2,3,4,5,6];
const pointStresses = [[10,4,6],[-50,4,14],[60,-4,6]];
assert.deepEqual(cut.vertexStresses(pointStrain), pointStresses);
assert.throws(() => section.vertexStresses(zeros), RangeError);
assert.throws(() => cut.vertexStresses([0,0]), RangeError);
assert.throws(() => cut.vertexStresses(Array(6).fill(Number.MAX_VALUE)), RangeError);
for (const bad of [null, {}, {...single, diameter: 1}, {...single, materials: []},
    {...single, materials: [moduli, moduli]}, {...single, materials: [{young: 0, shear: 2}]},
    {...single, materials: [{young: 1, shear: -1}]}, {...single, vertices: [[0,0],[1,1],[2,2]]},
    {...single, vertices: Array(65537)}, {...single, triangles: []}, {...single, rotation: 0},
    ...[[0,1,3],[0,-1,2],[0,1,1],[0,1,.5],[0,1,2**32],[0,1]].map(t => ({...single, triangles: [t]}))]) {
    await assert.rejects(createCosseratSection(source, {mesh: bad}), RangeError);
}
for (const extra of [{young: 2e7}, {rotation: 1}, {rigidities: strain}, {matrix}]) {
    await assert.rejects(createCosseratSection(source, {mesh: single, ...extra}), RangeError);
}

const packed = [10,2, ...single.vertices.flat(), ...single.triangles.flat(), 0];
write(packed);
assert.equal(wasm.cosserat_mesh(0,3,1,1), 130);
for (const params of [[0,3,1,2], [0,3,0,1], [3,3,1,1], [0,2**32-1,1,1]]) {
    write(packed);
    assert.equal(wasm.cosserat_mesh(...params), 0);
}
write(pointStrain);
assert.equal(wasm.cosserat_vertex_stresses(), 9);
assert.deepEqual(Array.from(new Float64Array(wasm.memory.buffer, wasm.output_buffer(), 9)), pointStresses.flat());

const inertiaCsv = await readFile(new URL("cosserat-inertia.csv", import.meta.url), "utf8");
const inertiaRows = inertiaCsv.trim().split("\n").map(line => line.split(",").map(Number));
const offsetMass = {massPerLength: 4, massCenter: [.125,-.25]};
const inertiaCases = [
    {density: 2000, widthY: .04, widthZ: .025},
    {density: 2700, diameter: .035},
    {density: 16, area: .25, iyy: .015625, izz: .03125},
    {massPerLength: 7, massCenter: [-.04,.1], principal: [.35,.09,-.56]},
    {...offsetMass, reference: [.75,.25,-.1875]},
    {...offsetMass, reference: [.5,.3125,-.125]},
    {...offsetMass, reference: [.3125,.625,.0125]},
    {...offsetMass, principal: new Float64Array([.075,.35,.65])},
];
for (const [trial, definition] of inertiaCases.entries()) {
    const section = await createCosseratInertia(source, definition);
    assert.deepEqual(section.sectionMass.massCenter, definition.massCenter ?? [0,0]);
    const beam = await createBeamInertia(source, section.sectionMass);
    for (let sample = 0; sample < 5; ++sample) {
        const row = inertiaRows.shift();
        assert.equal(row.length, 138);
        assert.deepEqual(row.slice(0,2), [trial, sample]);
        const state = [row.slice(9,12), row.slice(12,15), row.slice(15,18)];
        const modes = sample === 1 ? {} :
            {numerical: sample === 2, damping: sample !== 3, stiffness: sample !== 4};
        const r = section.evaluate(...state, modes);
        if (sample === 1) assert.deepEqual(beam.section(...state), r);
        const actual = [section.massPerLength, ...section.reference, ...section.principal,
            ...state.flat(), ...r.quadratic.force, ...r.quadratic.torque, ...r.total.force, ...r.total.torque,
            ...r.mass, ...r.damping, ...r.stiffness];
        assert.equal(actual.length, 136);
        actual.forEach((x, i) => {
            const y = row[i+2];
            // Forward differences amplify roundoff by 1e8.
            const tol = sample === 2 && i >= 64 ? 5e-7 : 1e-13*(1+Math.abs(y));
            assert.ok(Math.abs(x-y) < tol, [trial,sample,i,x,y].join(", "));
        });
    }
}
assert.equal(inertiaRows.length, 0);
const centered = await createCosseratInertia(source, inertiaCases[2]);
const rayleigh = await createBeamInertia(source, {massPerLength: 4, polarInertiaPerLength: .75,
    transverseInertiaPerLength: [.25,.5,0]});
const state = [[1,2,3], [0,1,2], [3,2,1]];
assert.deepEqual(centered.evaluate(...state), rayleigh.section(...state));
for (const bad of [null, {}, {density: -1, diameter: 1}, {density: 1, widthY: 1},
    {...inertiaCases[0], diameter: 1}, {...inertiaCases[1], massPerLength: 1},
    {...inertiaCases[2], iyy: 0}, {...inertiaCases[3], reference: [1,2,0]},
    {...inertiaCases[3], massCenter: [0]}, {...offsetMass, principal: [1,1,NaN]},
    {...offsetMass, principal: [0,1,0]}, {...offsetMass, reference: [.25,.5,0]},
    {...offsetMass, reference: [1,1,2]}, {...offsetMass, reference: [1,1,0], angle: 1}]) {
    await assert.rejects(createCosseratInertia(source, bad), RangeError);
}
for (const bad of [null, {numerical: 1}, {stiffness: null}, {damping: 0}, {unknown: true}]) {
    assert.throws(() => centered.evaluate(...state, bad), RangeError);
}
assert.throws(() => centered.evaluate([1,2,Infinity], state[1], state[2]), RangeError);
for (const [kind, flags, properties] of [[0,8,[1,1]], [5,0,[1,1]], [0,3,[1]], [3,3,[1,0,0,1,1,NaN]]]) {
    write([...properties, ...state.flat()]);
    assert.equal(wasm.cosserat_inertia(kind, flags), 0);
}

const plasticCsv = await readFile(new URL("cosserat-plastic.csv", import.meta.url), "utf8");
const plasticRows = plasticCsv.trim().split("\n").map(line => line.split(",").map(Number));
const six = fn => Array.from({length: 6}, (_,i) => fn(i));
const hardening = {yieldLimits: six(i => i+2), isotropic: six(i => i+4), kinematic: six(i => i+1), maxIterations: 15};
const plasticMatrix = trial => six(i => six(j =>
    i === j ? (64+32*i)*(trial ? 1 : 256) : trial === 2 && i+j === 1 ? .5 : 0));
for (let trial = 0; trial < 3; ++trial) {
    const section = await createCosseratSection(source, {matrix: plasticMatrix(trial)});
    const law = trial ? hardening : {};
    const point = section.plasticity(law);
    const resumed = section.plasticity(law);
    for (let sample = 0; sample < 16; ++sample) {
        const row = plasticRows.shift();
        assert.equal(row.length, 69);
        assert.deepEqual(row.slice(0,2), [trial,sample]);
        const strain = row.slice(2,8);
        const incoming = point.checkpoint();
        const proposed = point.trial(strain);
        const k = point.stiffness(strain, {compiledQuirks: true});
        assert.deepEqual(point.checkpoint(), incoming);
        const r = point.advance(strain);
        assert.deepEqual(r, proposed);
        const block = point.checkpoint();
        assert.deepEqual(Array.from(block), [r.totalFlow,...r.accumulated,...r.plastic]);
        assert.ok(block[0] >= incoming[0]);
        assert.equal(r.accumulated[1], 0); // Chrono's inactive shear Y branch.
        if (trial === 0 && sample === 4) assert.equal(r.force[1], -4608);
        if (sample === 7) {
            assert.ok(r.force[0] < 0); // Residual stress after unloading to zero total strain.
            resumed.restore(row.slice(20,33)); // Restart from the original C++ checkpoint.
        }
        if (sample > 7) assert.deepEqual(resumed.advance(strain), r);
        const actual = [...r.force,...r.torque,...r.elastic,...block,...k.flat()];
        actual.forEach((x,i) => {
            const y = row[i+8];
            assert.ok(Math.abs(x-y) < (i < 25 ? 1e-12 : 1e-14 * Math.max(1, Math.abs(y))), [trial,sample,i,x,y].join(", "));
        });
    }
    point.reset();
    assert.deepEqual(point.checkpoint(), new Float64Array(13));
    assert.ok(resumed.checkpoint()[0] > 0);
}
assert.equal(plasticRows.length, 0);

const coupled = await createCosseratSection(source, {matrix: plasticMatrix(2)});
for (const bad of [null, {yieldLimits: [1]}, {isotropic: six(() => -1)}, {kinematic: six(() => NaN)},
    {tolerance: -1}, {maxIterations: 0}, {maxIterations: 1.5}, {maxIterations: 1001}, {foo: 1}]) {
    assert.throws(() => coupled.plasticity(bad), RangeError);
}
const limited = coupled.plasticity({...hardening, maxIterations: 1});
limited.advance([0,0,.125,0,0,0]);
const frozen = limited.checkpoint();
assert.ok(frozen[0] > 0);
for (const bad of [[.1,.2,0,0,0,0], [0,0,Infinity,0,0,0], [0,0,0], Array(6).fill(Number.MAX_VALUE)]) {
    assert.throws(() => limited.advance(bad), RangeError);
    assert.throws(() => limited.stiffness(bad), RangeError);
    assert.deepEqual(limited.checkpoint(), frozen);
}
for (const bad of [Array(12).fill(0), [1,...Array(12).fill(0)], [...Array(12).fill(0),1]]) {
    assert.throws(() => limited.restore(bad), RangeError);
    assert.deepEqual(limited.checkpoint(), frozen);
}
const rawLaw = [...hardening.yieldLimits, ...zeros, ...zeros, 1e-7, 5];
for (const [mode, payload] of [[0,[...frozen,0]], [1,frozen], [2,[...frozen,0]], [3,[...frozen,0]], [4,[...frozen,...zeros]]]) {
    write([...rawLaw, ...payload]);
    assert.equal(wasm.cosserat_plastic(mode), 0);
}

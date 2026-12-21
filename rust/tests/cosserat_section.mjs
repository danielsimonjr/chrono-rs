import assert from "node:assert/strict";
import {readFile} from "node:fs/promises";
import {createCosseratSection} from "../web/chrono.mjs";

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
assert.equal(wasm.cosserat_section(2), 108);
for (const [type, values] of [[4,input],[2,input.slice(1)],[2,[...input,1]],[2,[...zeros,...zeros,0]]]) {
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
assert.equal(wasm.cosserat_mesh(0,3,1,1), 108);
for (const params of [[0,3,1,2], [0,3,0,1], [3,3,1,1], [0,2**32-1,1,1]]) {
    write(packed);
    assert.equal(wasm.cosserat_mesh(...params), 0);
}
write(pointStrain);
assert.equal(wasm.cosserat_vertex_stresses(), 9);
assert.deepEqual(Array.from(new Float64Array(wasm.memory.buffer, wasm.output_buffer(), 9)), pointStresses.flat());

import assert from "node:assert/strict";
import {readFile} from "node:fs/promises";
import {createIgaBeam} from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("iga-beam.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
const matrices = (await readFile(new URL("iga-krm.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
function operators(beam,nodes,row) {
    const [trial,step,n,delta] = row;
    const accelerations = Array.from({length:n}, (_,i) => {
        const k = 4+6*i;
        return {linear:row.slice(k,k+3),angular:row.slice(k+3,k+6)};
    });
    let offset = 4+6*n;
    function compare(actual,tol) {
        const i0 = offset;
        offset += actual.length;
        const ref = row.slice(i0,offset);
        actual.forEach((x,i) => {
            assert.ok(Math.abs(x-ref[i]) < tol, [trial,step,i0+i,x,ref[i]].join(", "));
        });
    }
    const gravity = beam.gravity(nodes,[1.25,-9.81,.5]);
    compare(gravity.flatMap(l => [...l.force,...l.torque]), 1e-12);
    compare(beam.krm(nodes),1e-13);
    // Subtracting forces magnifies rounding by 1/delta, and by
    // the stiffness scale (512 times larger for the plastic span).
    const error = trial === 0 ? 1e-3 : trial === 4 ? 3e-5 : 5e-7;
    const inertia = {damping:trial !== 0,stiffness:trial !== 1,numerical:trial === 3};
    for (const [stiffness,damping,mass] of [[1,0,0],[0,1,0],[1/4096,1/64,1]]) {
        const tol = (stiffness+damping)*error + 1e-13;
        compare(beam.krm(nodes,{stiffness,damping,mass,delta,accelerations,inertia}),tol);
    }
    assert.equal(offset,row.length);
}
const inertia = {massPerLength: 7, massCenter: [-.04,.1], principal: [.35,.09,-.56]};
const section = {rigidities: [64,96,128,160,192,224], damping: [1,2,3,.25,.375,.5]};
const knotSets = [undefined, [-2,-1,0,1,2,2], new Float64Array([0,1,2,2,4,5,6,7])];
for (let trial = 0; trial < 5; ++trial) {
    let beam;
    const n = Math.min(trial+2,4), count = [1,2,4,1,3][trial];
    for (let step = 0; step < 11; ++step) {
        const row = rows.shift();
        assert.deepEqual(row.slice(0,4), [trial,step,n,count]);
        const nodes = Array.from({length:n}, (_,i) => {
            const k = 6 + 13*i;
            return {position: row.slice(k,k+3), rotation: row.slice(k+3,k+7),
                velocity: row.slice(k+7,k+10), spin: row.slice(k+10,k+13)};
        });
        if (step === 0) {
            beam = await createIgaBeam(source, {
                reference: nodes.map(({position,rotation}) => ({position,rotation})),
                knots: knotSets[trial], integrationPoints: trial < 2 ? undefined : count,
                section: trial !== 4 ? section : {...section, rigidities: section.rigidities.map(x => x*512)},
                inertia, plasticity: trial === 4 ? {} : undefined,
                gyroscopic: trial !== 0, lumpedMass: trial !== 2,
            });
            assert.equal(beam.integrationPoints,count);
            if (knotSets[trial]) assert.deepEqual(beam.knots, Array.from(knotSets[trial]));
        }
        assert.ok(Math.abs(beam.length-row[4]) < 1e-13);
        assert.ok(Math.abs(beam.mass-row[5]) < 1e-12);
        const before = beam.checkpoint();
        assert.equal(beam.nodalMass,beam.mass/n);
        if (matrices[0]?.[0] === trial && matrices[0][1] === step) {
            operators(beam,nodes,matrices.shift());
        }
        const proposal = beam.trial(nodes);
        assert.deepEqual(beam.checkpoint(),before);
        const r = beam.advance(nodes);
        assert.deepEqual(r,proposal);
        const state = beam.checkpoint();
        const actual = [...r.loads.flatMap(l => [...l.force,...l.torque]),
            ...r.points.flatMap(p => [...p.strain,...p.stress]), ...state];
        const expected = row.slice(6+13*n);
        assert.equal(actual.length,expected.length);
        actual.forEach((x,i) => {
            assert.ok(Math.abs(x-expected[i]) < 1e-10, [trial,step,i,x,expected[i]].join(", "));
        });
        if (trial === 4 && step === 5) {
            assert.ok(state[1] > 0);
            const invalid = nodes.slice();
            invalid[n-1] = {...invalid[n-1], rotation: [0,0,0,0]};
            assert.throws(() => beam.advance(invalid),RangeError);
            invalid[n-1] = {...nodes[n-1], velocity: [Number.MAX_VALUE,0,0]};
            assert.throws(() => beam.advance(invalid),RangeError);
            assert.throws(() => beam.advance(nodes.slice(1)),RangeError);
            assert.throws(() => beam.restore(state.slice(1)),RangeError);
            const corrupt = state.slice();
            corrupt[1] += 1;
            assert.throws(() => beam.restore(corrupt),RangeError);
            assert.deepEqual(beam.checkpoint(),state);
            beam.restore(expected.slice(-state.length)); // Restart on the original C++ history.
        }
    }
}
assert.equal(rows.length,0);
assert.equal(matrices.length,0);

const reference = [{position:[0,0,0]}, {position:[1,0,0]}];
const model = {reference,section,inertia};
for (const bad of [null, {reference:[]}, {reference:Array(2).fill(reference[0])},
    {reference:[reference[0],{position:[1,0,0],velocity:[1,0,0]}]}, {knots:[0,1,1,2]},
    {knots:[0,0,1]}, {plasticity:null}, {inertia:null}, {integrationPoints:0},
    {integrationPoints:11}, {gyroscopic:1}, {lumpedMass:1}, {unsupported:true}]) {
    await assert.rejects(createIgaBeam(source, bad && {...model,...bad}),RangeError);
}

// A rigid quarter-turn has no strain. Uniform extension has equal and opposite end loads.
const beam = await createIgaBeam(source,model);
const rotation = [Math.SQRT1_2,0,0,Math.SQRT1_2];
const moved = [{position:[1,2,3],rotation},{position:[1,3,3],rotation}];
assert.ok(beam.trial(moved).points[0].strain.every(x => Math.abs(x) < 1e-14));
const stretch = beam.trial([reference[0],{position:[1.125,0,0]}]);
assert.deepEqual(stretch.loads.map(l => l.force[0]),[8,-8]);

for (const invalid of [null, {delta:0}, {delta:Number.MIN_VALUE}, {mass:Infinity}, {stiffness:"1"},
    {damping:NaN}, {wrong:1}, {inertia:{stiffness:1}}, {accelerations:[{}]},
    {accelerations:[{linear:[0,0,0],angular:[0,0,0]},null]}]) {
    assert.throws(() => beam.krm(reference,invalid),RangeError);
}
assert.throws(() => beam.gravity(reference,[1,Infinity,0]),RangeError);
assert.throws(() => beam.gravity([], [0,0,0]),RangeError);
const gravity = beam.gravity(moved,[0,-2,0]);
for (const {force,torque} of gravity) {
    assert.deepEqual(force,[0,-7,0]);
    assert.ok(Math.abs(torque[1]+.7) < 1e-14 && Math.abs(torque[2]+.28) < 1e-14);
}
const {exports: raw} = await WebAssembly.instantiate(source);
function write(input) {
    const ptr = raw.mesh_values(input.length);
    new Float64Array(raw.memory.buffer,ptr,input.length).set(input);
}
const zeros = Array(6).fill(0);
write([...zeros,...section.rigidities,0]);
assert.equal(raw.cosserat_section(2),108);
const packet = [0,0,0,1,0,0,0, 1,0,0,1,0,0,0, 16,.125];
write(packet);
assert.equal(raw.iga_beam(2,1,0,0),7);
for (const args of [[2,11,0,0],[2,1,16,0],[2**32-1,1,0,0],[2,1,2,0]]) {
    write(packet);
    assert.equal(raw.iga_beam(...args),0);
}
const frame = [0,0,0,1,0,0,0,...zeros];
write(frame);
assert.equal(raw.iga_forces(0),0);
write([...frame,...frame]);
assert.equal(raw.iga_forces(2),0);
write([...frame,1,...frame.slice(1)]);
assert.equal(raw.iga_forces(1),24);

assert.equal(raw.iga_krm(0,0,1,1e-10,3),0); // force output is not a node packet
write([...frame,1,...frame.slice(1),...zeros]);
assert.equal(raw.iga_krm(1,0,0,1e-10,3),0); // acceleration on just one node
write([...frame,1,...frame.slice(1)]);
assert.equal(raw.iga_krm(1,0,0,1e-10,8),0);
assert.equal(raw.iga_krm(1,0,0,0,3),0);
assert.equal(raw.iga_gravity(Infinity,0,0),0);
assert.equal(raw.iga_krm(0,0,1,1e-10,3),144);

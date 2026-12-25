import assert from "node:assert/strict";
import {readFile} from "node:fs/promises";
import {createIgaMotion} from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
async function read(name) {
    const csv = await readFile(new URL(name, import.meta.url), "utf8");
    return csv.trim().split("\n").map(line => line.split(",").map(Number));
}
const rows = [...await read("iga-motion.csv"),...await read("iga-curve.csv"),...await read("iga-sections.csv")];
const projected = await read("iga-project.csv");
const points = [[0,0,0],[.25,.125,0],[.375,.375,.125],[.625,.25,.375],[.75,0,.25],[1,-.125,.25]];
const point = {force:[-.75,.5,-1.25],torque:[.125,.25,-.0625]};
const density = {force:[2,-4,.5],torque:[-.25,.375,.125]};
function additionalLoads(beam) {
    const {loads} = beam.pointLoad(1,-.375,point);
    const line = beam.distributedLoad(2,density);
    for (const key of ["force","torque"]) {
        loads.forEach((l,i) => l[key] = l[key].map((x,j) => x + line[i][key][j]));
    }
    return loads;
}
function verifyStations(beam, step) {
    for (let i = 0; i < 3; ++i) for (const eta of [-1,-.375,0,.625,1]) {
        const ref = projected.shift();
        assert.deepEqual(ref.slice(0,3),[step,i,eta]);
        const {position,rotation} = beam.frame(i,eta);
        const {jacobian,volumeJacobian,loads} = beam.pointLoad(i,eta,point);
        const actual = [...position,...rotation,jacobian,volumeJacobian,
            ...loads.slice(i,i+4).flatMap(l => [...l.force,...l.torque])];
        assert.equal(ref.length,3+actual.length);
        actual.forEach((x,k) => {
            assert.ok(Math.abs(x-ref[k+3]) < (k<7?1e-10:1e-13),[step,i,eta,k,x,ref[k+3]].join(", "));
        });
    }
}
function model(trial) {
    if (trial === 4) {
        const {reference,...base} = model(0);
        return {...base,points,up:[0,0,1],knots:[-1,-1,-1,-1,.25,2,3,3,3,3]};
    }
    const n = trial === 0 ? 4 : trial === 1 ? 5 : 6;
    return {
        degree: trial === 1 ? 2 : 3, fixed: [0], delta:1e-6,
        reference: Array.from({length:n}, (_,i) => ({position:[i/(n-1),0,0]})),
        section: {rigidities:[4000,1200,1050,10,15,20], damping:[2,3,5,.125,.25,.375]},
        inertia: {massPerLength:2, massCenter:[-.01,.02], principal:[.025,.04,-.3]},
        integrationPoints: trial === 2 || trial === 7 ? 4 : undefined, lumpedMass: trial !== 2 && trial !== 7,
        plasticity: trial === 3 ? {yieldLimits:[1000,1000,1000,1000,.5,1000]} : undefined,
    };
}

const hinge = {
    section: {rigidities:[2400,800,700,6,8,10],damping:[4,6,8,.25,.5,.75]},
    inertia: {massPerLength:2.5,massCenter:[.02,-.03],principal:[.035,.06,.4]},
    plasticity: {yieldLimits:[1000,1000,1000,1000,.125,1000]},
    integrationPoints: 3,
};
const stiffTip = {
    section: {rigidities:[6000,1800,1600,15,25,30]},
    inertia: {massPerLength:1,massCenter:[0,0],principal:[.01,.02,0]},
    integrationPoints: 4,
};
for (let trial = 0; trial < 6; ++trial) {
    const definition = model(trial);
    const n = (definition.reference ?? definition.points).length;
    const beam = await createIgaMotion(source,definition);
    assert.equal(beam.spans,n-definition.degree);
    if (trial === 5) {
        beam.setSpan(1,hinge);
        beam.setSpan(2,stiffTip);
        for (const bad of [null,{}, {...stiffTip,knots:[]}, {...stiffTip,integrationPoints:11},
            {...stiffTip,inertia:{...stiffTip.inertia,massPerLength:-1}}]) {
            assert.throws(() => beam.setSpan(1,bad),RangeError);
        }
        assert.throws(() => beam.setSpan(3,hinge),RangeError);
        assert.deepEqual([0,1,2].map(i => beam.spanHistory(i)[0]),[0,3,0]);
    }
    const loads = trial === 4 ? additionalLoads(beam) :
        Array.from({length:n}, () => ({force:[0,0,0],torque:[0,0,0]}));
    const tip = loads[n-1];
    for (let step = 1; step <= 64; ++step) {
        const applied = step <= 32 ? {force:[1,2,-3],torque:[.2,-.05,.125]}
            : {force:[-2,-1,4],torque:[-.125,.25,0]};
        loads[n-1] = {
            force: tip.force.map((x,i) => x+applied.force[i]),
            torque: tip.torque.map((x,i) => x+applied.torque[i]),
        };
        const {time,nodes} = beam.step(1/512,undefined,loads);
        if (trial === 4 && [1,32,64].includes(step)) verifyStations(beam,step);
        if (step !== 1 && step !== 33 && step%4) continue;
        const row = rows.shift();
        assert.deepEqual(row.slice(0,4),[trial,step,time,n]);
        const actual = nodes.flatMap(x => [...x.position,...x.rotation,...x.velocity,...x.spin]);
        actual.push(...nodes[0].reaction.force,...nodes[0].reaction.torque);
        for (let i = 0; i < beam.spans; ++i) {
            const history = beam.spanHistory(i);
            for (let j = 0; j < history[0]; ++j) actual.push(history[1+26*j]);
        }
        assert.equal(actual.length+4,row.length);
        actual.forEach((value,i) => {
            const group = i >= 13*n+6 ? 3 : i >= 13*n ? 2 : +(i%13 >= 7);
            const tol = [1e-10,1e-8,1e-7,1e-10][group];
            assert.ok(Math.abs(value-row[4+i]) < tol,[trial,step,i,value,row[4+i]].join(", "));
        });
        if ((trial === 3 || trial === 5) && step === 48) {
            const index = trial === 5 ? 1 : 0;
            const history = beam.spanHistory(index);
            assert.throws(() => beam.setSpan(index,stiffTip),RangeError);
            assert.ok(history[27] > 0);
            const bad = loads.slice();
            bad[n-1] = {force:[Number.MAX_VALUE,0,0]};
            assert.throws(() => beam.step(2,undefined,bad),RangeError);
            assert.deepEqual(beam.spanHistory(index),history);
            assert.deepEqual(beam.state(),{time,nodes});
        }
    }
}
assert.equal(rows.length,0);
assert.equal(projected.length,0);
for (const bad of [{reference:[]}, {points:null}, {points:[...points,null]}, {up:null}, {up:[1,2,Infinity]}]) {
    await assert.rejects(createIgaMotion(source,{...model(4),...bad}),RangeError);
}

const definition = {...model(0),degree:1,fixed:[],knots:[-1,-1,0,1,2,2]};
for (const bad of [null,{degree:0},{degree:4},{degree:2.5},{fixed:[0,0]},{fixed:[4]},{fixed:[-1]},
    {knots:[-1,-1,0,0,2,2]},{delta:0},{delta:Infinity},{other:1}]) {
    await assert.rejects(createIgaMotion(source,bad && {...definition,...bad}),RangeError);
}
const beam = await createIgaMotion(source,definition);
assert.deepEqual(beam.knots,definition.knots);
const initial = beam.state();
assert.throws(() => beam.spanHistory(beam.spans),RangeError);
assert.throws(() => beam.step(-1),RangeError);
assert.throws(() => beam.step(.01,undefined,[{}]),RangeError);
assert.throws(() => beam.step(.01,undefined,[{moment:[1,0,0]},{},{},{}]),RangeError);
assert.throws(() => beam.pointLoad(beam.spans,0,point),RangeError);
assert.throws(() => beam.pointLoad(0,1.1,point),RangeError);
assert.throws(() => beam.frame(0,NaN),RangeError);
assert.throws(() => beam.distributedLoad(1,{moment:[1,2,3]}),RangeError);
const atEnd = beam.pointLoad(0,1,point).loads;
const atStart = beam.pointLoad(1,-1,point).loads;
for (const key of ["force","torque"]) {
    atEnd.forEach((load,i) => assert.ok(load[key].every((x,j) => x === atStart[i][key][j])));
}
assert.deepEqual(initial,beam.state());
const {nodes} = beam.step(1/128,[0,0,-8]);
for (const node of nodes) {
    assert.ok(Math.abs(node.acceleration[2]+8)<1e-9);
    assert.ok(Math.hypot(...node.angularAcceleration)<1e-9);
}

const {exports:raw} = await WebAssembly.instantiate(source);
function write(packet) {
    const ptr = raw.mesh_values(packet.length);
    new Float64Array(raw.memory.buffer,ptr,packet.length).set(packet);
}
write([...Array(6).fill(0),...definition.section.rigidities,0]);
assert.equal(raw.cosserat_section(2),130);
const init = () => raw.iga_motion(2,1,0,8,0,1);
const frames = [0,0,0,1,0,0,0,1,0,0,1,0,0,0,16,.125];
write([0,...frames]);
assert.equal(init(),4);
for (const bad of [-1,2,NaN,.5]) {
    write([bad,...frames]);
    assert.equal(init(),0);
}
assert.equal(raw.iga_motion_history(1),0);
write([16,.125]);
assert.equal(raw.iga_motion_span(0,1,16,0),0);
assert.equal(raw.iga_motion_span(0,1,2,0),0);
assert.equal(raw.iga_motion_span(1,1,8,0),0);
assert.equal(raw.iga_motion_span(0,1,8,0),1);
write([0,0,-9.81,0]);
assert.equal(raw.iga_motion_step(1/128,1e-6),0);
write([0,0,-9.81]);
assert.equal(raw.iga_motion_step(1/128,1e-6),1);
assert.equal(raw.iga_motion_state(),51);

assert.equal(raw.iga_motion_load(0,0,1),0);
write([1,2,3,4,5,6]);
assert.equal(raw.iga_motion_load(0,0,2),0);
assert.equal(raw.iga_motion_load(0,1,1),0);
assert.equal(raw.iga_motion_load(0,0,0),14);
assert.equal(raw.iga_motion_frame(0,0),7);

// ChLinkMotorLinearSpeed at the first control and ChLinkMotorRotationSpeed
// at the last. Both stiffness and consistent mass couple the prescribed motion.
const driven = await read("iga-supports.csv");
for (const trial of [6,7]) {
    const beam = await createIgaMotion(source,{...model(trial),fixed:[0,5]});
    let work = 0;
    for (let step = 1; step <= 64; ++step) {
        const v = step<=16 ? .125 : step<=32 ? -.25 : step<=48 ? 0 : .0625;
        const w = step<=24 ? .5 : step<=40 ? -.75 : step<=56 ? .25 : 0;
        const loads = Array.from({length:6}, () => ({}));
        loads[3] = step <= 32 ? {force:[1,2,-3],torque:[.2,-.05,.125]}
            : {force:[-2,-1,4],torque:[-.125,.25,0]};
        const commands = [{node:5,spin:[0,w,0]},{node:0,velocity:[0,0,v]}];
        const {time,nodes} = beam.stepWithSupports(1/512,commands,undefined,loads);
        const power = beam.supportPower(0) + beam.supportPower(5);
        work += power/512;
        if (step%4 && step%8 !== 1) continue;
        const expected = driven.shift();
        assert.deepEqual(expected.slice(0,4),[trial,step,time,6]);
        const a = nodes[0].reaction, b = nodes[5].reaction;
        const actual = nodes.flatMap(x => [...x.position,...x.rotation,...x.velocity,...x.spin]);
        actual.push(...a.force,...a.torque,...b.force,...b.torque,v,w,a.force[2],b.torque[1],power,work);
        assert.equal(actual.length+4,expected.length);
        actual.forEach((x,i) => {
            const tol = i===95 ? 5e-11 : i>=78 ? 3e-8 : i%13 >= 7 ? 2e-9 : 5e-12;
            assert.ok(Math.abs(x-expected[i+4]) < tol,[trial,step,i,x,expected[i+4]].join(", "));
        });
    }
}
assert.equal(driven.length,0);

const clamped = await createIgaMotion(source,model(0));
const drive = {node:0,velocity:[1,2,3],spin:[0,.25,.5]};
const moving = clamped.stepWithSupports(1/128,[drive]);
for (const bad of [null,[null],[drive,drive],[{node:1}],[{node:4}],[{node:.5}],
    [{node:0,spin:[0,1,NaN]}],[{node:0,velocity:[Number.MAX_VALUE,0,0]}],[{node:0,force:[0,0,0]}]]) {
    assert.throws(() => clamped.stepWithSupports(1/128,bad), RangeError);
    assert.deepEqual(clamped.state(),moving);
}
assert.throws(() => clamped.supportPower(4),RangeError);
assert.equal(clamped.supportPower(1),0);
const stopped = clamped.step(1/128).nodes[0];
assert.deepEqual(stopped.position,moving.nodes[0].position);
assert.deepEqual(stopped.rotation,moving.nodes[0].rotation);
assert.deepEqual(stopped.acceleration,[-128,-256,-384]);
assert.deepEqual(stopped.angularAcceleration,[0,-32,-64]);
assert.ok(clamped.supportPower(0)===0);

for (const packet of [[0,0,0], [0,0,0,1.5,0,0,1,0,0,0], [0,0,0,0,0,0,1,0,0,0,0]]) {
    write(packet);
    assert.equal(raw.iga_motion_step_supported(.01,1e-6,1),0);
}
assert.ok(Number.isNaN(raw.iga_motion_support_power(2)));

import assert from "node:assert/strict";
import {readFile} from "node:fs/promises";
import {createTaperedTimoshenko} from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("tapered-fpm.csv", import.meta.url),"utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
const lumpedCsv = await readFile(new URL("tapered-lumped.csv", import.meta.url),"utf8");
const lumpedRows = lumpedCsv.trim().split("\n").map(line => line.split(",").map(Number));
const framesCsv = await readFile(new URL("tapered-frames.csv", import.meta.url),"utf8");
const frames = framesCsv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(frames.length,8);
assert.equal(rows.length,3);
assert.equal(lumpedRows.length,3);
for (const [id,row] of rows.entries()) {
    assert.equal(row.length,1968);
    const [trial,length,integrationPoints] = row;
    assert.equal(id,trial);
    let i = 3;
    function take(n) {
        const start = i;
        i += n;
        return row.slice(start,i);
    }
    const matrix = () => Array.from({length:6},() => take(6));
    const sections = Array.from({length:2}, () => ({
        stiffness:matrix(), mass:matrix(), rotation:row[i++],
        centroid:take(2), shearCenter:take(2),
        damping:{coefficients:take(4),alpha:row[i++],shearFactor:row[i++]},
    }));
    const local = take(12);
    const beam = await createTaperedTimoshenko(source,{length,integrationPoints,sections});
    assert.equal(beam.length,length);
    assert.equal(beam.integrationPoints,integrationPoints);
    function compare(values) {
        for (const actual of values.flat()) {
            const expected = row[i++];
            assert.ok(Math.abs(actual-expected)<1e-11,[id,i-1,actual,expected].join(", "));
        }
    }
    for (const prop of ["stiffness","damping","mass"]) compare(beam[prop]);
    for (const eta of [-1,-.625,0,.375,1]) {
        assert.equal(row[i++],eta);
        const station = beam.station(eta,local);
        for (const prop of ["stiffness","damping","mass","shape","strainShape","displacement","strain","wrench"]) {
            compare(station[prop]);
        }
    }
    assert.equal(i,row.length);

    const v = lumpedRows[id];
    assert.equal(v.length,573);
    assert.equal(v[0],trial);
    function check(values,offset,scale=1) {
        values.flat().forEach((actual,index) => {
            const expected = scale*v[offset+index];
            assert.ok(Math.abs(actual-expected)<1e-11,[trial,offset+index,actual,expected].join(", "));
        });
    }
    const laws = sections.map((section,j) => {
        const offset = 1+52*j;
        const [massPerLength,yy,zz,yz,rotation,qy,qz,y,z,artificialInertia] = v.slice(offset,offset+10);
        return {...section,artificialInertia,mass:{massPerLength,moments:[yy,zz,yz],rotation,
            firstMoments:[qy,qz],center:[y,z]}};
    });
    const loaded = await createTaperedTimoshenko(source,{length,integrationPoints,sections:laws,lumpedMass:true});
    assert.equal(beam.lumpedMass,false);
    assert.equal(loaded.lumpedMass,true);
    assert.deepEqual(loaded.stiffness,beam.stiffness);
    for (const [j,ref] of loaded.massReferences.entries()) {
        const offset = 1+52*j;
        check(loaded.station(2*j-1).mass,offset+10);
        check([...ref.moments,ref.rotation,...ref.firstMoments],offset+46);
        assert.deepEqual(ref.center,laws[j].mass.center);
    }
    check(loaded.averageStiffness,105);
    check(loaded.geometricStiffness,141);
    check(loaded.damping,285);
    check(loaded.mass,429,length/2);

    for (const x of frames.filter(x => x[0] === trial)) {
        assert.equal(x.length,125);
        const model = x[1] ? loaded : beam;
        const vec = (offset,n=3) => x.slice(offset,offset+n);
        const pose = index => ({position:vec(index),rotation:vec(index+3,4)});
        const moving = index => ({...pose(index),velocity:vec(index+7),angularVelocity:vec(index+10),
            acceleration:vec(index+13),angularAcceleration:vec(index+16)});
        const state = model.response([pose(3),pose(10)],[moving(25),moving(44)],
            {offsets:[vec(17,4),vec(21,4)],corotate:Boolean(x[2])});
        const actual = [state.referenceRotation,state.rotation,state.displacement,state.velocity,
            state.acceleration,...state.internal.flatMap(load => [load.force,load.torque]),
            model.station(.25,state.displacement).wrench].flat();
        assert.equal(actual.length,62);
        actual.forEach((value,k) => {
            assert.ok(Math.abs(value-x[63+k])<1e-10,[trial,63+k,value,x[63+k]].join(", "));
        });
    }
}

const diagonal = d => d.map((v,i) => d.map((_,j) => i===j ? v : 0));
const section = {
    stiffness:diagonal([4000,1200,1050,10,15,20]),
    mass:diagonal([2,2,2,.065,.025,.04]),
};
const input = {length:2, sections:[section,section]};
const uniform = await createTaperedTimoshenko(source,input);
assert.equal(uniform.integrationPoints,4);
assert.ok(Math.abs(uniform.stiffness[1][1]-30/1.05)<1e-12);
assert.ok(Math.abs(uniform.damping[0][0]-.002)<1e-14);
assert.ok(Math.abs(uniform.mass[0][0]+uniform.mass[0][6]-2)<1e-13);
const rigid = Float64Array.of(0,0,0,0,0,1,0,2,0,0,0,1);
const middle = uniform.station(0,rigid);
assert.ok(Math.abs(middle.displacement[1]-1)<1e-14);
assert.ok(middle.strain.every(x => Math.abs(x)<1e-14));
assert.throws(() => uniform.station(NaN),RangeError);
assert.throws(() => uniform.station(1.0001),RangeError);
assert.throws(() => uniform.station(.5,[0]),RangeError);
assert.throws(() => uniform.station(0,Array(12).fill(Infinity)),RangeError);
assert.deepEqual(middle,uniform.station(0,rigid));

for (const bad of [null,{length:0},{length:Infinity},{integrationPoints:0},{integrationPoints:1.5},
    {integrationPoints:11},{sections:[section]},{other:true}]) {
    await assert.rejects(createTaperedTimoshenko(source,bad && {...input,...bad}),RangeError);
}
const nonsymmetric = section.stiffness.map(row => row.slice());
nonsymmetric[4][3] = .5;
for (const bad of [null,{mass:diagonal([2,2,2,0,1,1])},{stiffness:nonsymmetric},{stiffness:[[1]]},
    {centroid:[2,0]}, {rotation:NaN},{shearCenter:[0]}, {damping:{alpha:-1}},
    {damping:{coefficients:[.1,.3]}},{damping:{shearFactor:Infinity}},{damping:{other:true}}]) {
    const sections = [section,bad && {...section,...bad}];
    await assert.rejects(createTaperedTimoshenko(source,{length:2,sections}),RangeError);
}

const {exports:raw} = await WebAssembly.instantiate(source);
function write(values) {
    const p = raw.mesh_values(values.length);
    new Float64Array(raw.memory.buffer,p,values.length).set(values);
}
assert.equal(raw.tapered_station(0),0);
write(rows[0].slice(3,169));
assert.equal(raw.tapered_fpm(2,4),432);
for (const packet of [rows[0].slice(3,168),rows[0].slice(3,170),Array(166).fill(NaN)]) {
    write(packet);
    assert.equal(raw.tapered_fpm(2,4),0);
    assert.equal(raw.tapered_station(.5),0);
}
write(rigid);
assert.equal(raw.tapered_station(0),270);

const ref = {massPerLength:2,moments:[.025,.04,0]};
const lumped = await createTaperedTimoshenko(source,{...input,lumpedMass:true,sections:[section,{...section,mass:ref}]});
assert.equal(lumped.mass[4][4],.025+.004);
assert.equal(lumped.mass[10][10],lumped.mass[4][4]);
assert.equal(lumped.massReferences[0],null);
await assert.rejects(createTaperedTimoshenko(source,{...input,lumpedMass:1}),RangeError);
for (const bad of [{massPerLength:0},{moments:[1,1,2]},{moments:[1,1]},{center:[1]},
    {rotation:NaN},{firstMoments:[1,Infinity]},{firstMoments:[3,0]},{typo:0}]) {
    const sections = [section,{...section,mass:{...ref,...bad}}];
    await assert.rejects(createTaperedTimoshenko(source,{length:2,sections}),RangeError);
}
for (const lumpedMass of [true,false]) {
    const sections = [section,{...section,artificialInertia:lumpedMass ? -1 : .1}];
    await assert.rejects(createTaperedTimoshenko(source,{length:2,sections,lumpedMass}),RangeError);
}
for (const malformed of [Array(8).fill(0),Array(9).fill(0),Array(10).fill(0),Array(9).fill(Infinity)]) {
    write(malformed);
    assert.equal(raw.tapered_mass_reference(),0);
}
write(rows[0].slice(3,169));
assert.equal(raw.tapered_fpm_lumped(2,4),0);
assert.equal(raw.tapered_averages(),180);
// One bit for each end: 3 is the largest value. A refused call leaves the averages of the element.
for (const ends of [0,1,2,3]) assert.equal(raw.tapered_compiled_average(ends),36);
const averages = () => { assert.equal(raw.tapered_averages(),180);
    return Array.from(new Float64Array(raw.memory.buffer,raw.output_buffer()>>>0,180)); };
const kept = averages();
for (const ends of [4,-1]) assert.equal(raw.tapered_compiled_average(ends),0);
assert.deepEqual(averages(),kept);
const empty = (await WebAssembly.instantiate(source,{})).exports;
assert.equal(empty.tapered_compiled_average(0),0);

const rest = [{},{position:[2,0,0]}];
const pulled = [{},{position:[2.25,0,0]}];
const response = uniform.response(rest,pulled);
assert.ok(Math.abs(response.tension-500)<1e-11);
assert.ok(Math.abs(response.internal[1].force[0]+500)<1e-11);
for (const args of [[rest,rest,{corotate:null}],[rest,rest,{offsets:[[1,0,0,0]]}],
    [rest,rest,{extra:true}],[rest,[{},{}]],[rest,[{angularVelocity:[0,NaN,0]},pulled[1]]],
    [rest,[{rotation:[0,0,0,2]},pulled[1]]],[pulled,rest],[rest,[]]]) {
    assert.throws(() => uniform.response(...args),RangeError);
}
assert.deepEqual(uniform.response(rest,pulled),response);
const packet = [...frames[0].slice(3,63),0,0,.002,0,0,.002];
write(packet);
assert.equal(raw.tapered_response(0,2),0);
assert.equal(raw.tapered_response(0,1),61);
assert.equal(raw.tapered_response(0,1),0);

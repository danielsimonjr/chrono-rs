import assert from "node:assert/strict";
import {readFile} from "node:fs/promises";
import {createTaperedTimoshenko} from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("tapered-fpm.csv", import.meta.url),"utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length,3);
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

import assert from "node:assert/strict";
import {readFile} from "node:fs/promises";
import {createVariables, createDescriptor} from "../web/chrono.mjs";
const source = await WebAssembly.compile(await readFile(process.argv[2] ??
    "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const variables = await Promise.all([0,1].map(() => createVariables(source,{diagonal:true,dof:6})));
const systems = new Map();
for (const k of [3,6,9]) {
    const constraints = Array.from({length:k},(_,i) => ({variables:[0,1],unilateral:i===1,
        jacobian:[Array(6).fill(1),Array(6).fill(-1)]}));
    systems.set(k,await createDescriptor(source,{variables,constraints}));
}
const box = {row:2,lower:-0.5,upper:0.25};
const cone = {row:3,friction:0.5,cohesion:0.125};
const rolling = {...cone,rolling:0.25,spinning:0.125};
const rows = (await readFile(new URL("solver-projection.csv",import.meta.url),"utf8")).trim().split("\n");
assert.equal(rows.length,72);
for (const line of rows) {
    const [,packed,,k,...values] = line.split(",").map(Number);
    const d = systems.get(k);
    const x = values.splice(0,k+(packed ? 12 : 0));
    const rules = k === 3 ? [box] : [box,k === 9 ? rolling : cone];
    const projected = packed ? d.projectUnknowns(x,rules) : d.projectMultipliers(x,rules);
    const actual = [...projected,...d.multipliers()];
    assert.equal(actual.length,values.length);
    actual.forEach((value,i) => assert.ok(Math.abs(value-values[i]) < 1e-13));
}
const d = systems.get(9), before = d.multipliers();
for (const bad of [[box,box],[rolling,box],[{...cone,row:8}],[{...box,lower:1}],
    [{...cone,spinning:-1}],[{...cone,typo:1}],[{...box,row:9}],[{...box,row:1.5}]]) {
    assert.throws(() => d.projectMultipliers(Array(9).fill(1),bad), RangeError);
    assert.deepEqual(d.multipliers(),before);
}

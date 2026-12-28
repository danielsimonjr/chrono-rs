import assert from "node:assert/strict";
import {readFile} from "node:fs/promises";
import {createVariables, createDescriptor} from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(process.argv[2] ??
    "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("solver-schur.csv",import.meta.url),"utf8")).trim().split("\n");
assert.equal(rows.length, 6);

async function system(id) {
    const a = await createVariables(source,{dof:2});
    const b = await createVariables(source,{diagonal:true});
    a.setMass([2,-0.5,-0.5,3]);
    a.setInverseMass([12/23,2/23,2/23,8/23]);
    b.setMass([4]);
    a.setState([0.25,0.5]);
    b.setState([-0.5]);
    a.setForce([3,2]);
    b.setForce([1]);
    b.setDisabled(id === 1 || id === 4);
    const blocks = [3,4,6].includes(id) ?
        [{variables:[0,1],matrix:[1,0,0,0,1,0,0,0,1],hasKR:id===6}] : [];
    const constraints = [2,5].includes(id) ? [] : [
        {variables:[0,1],jacobian:[[1,-2],[0.75]],bias:0.25,lambda:0.5,compliance:0.125},
        {variables:[0,1],jacobian:[[0.5,1],[-1]],bias:-0.5,lambda:-0.25,compliance:0.0625,unilateral:true},
        {variables:[1,0],jacobian:[[0.75],[-1,0]],bias:1,lambda:0.125,disabled:id===1 || id===4}
    ];
    if (id === 1 || id === 4) constraints.unshift(constraints.pop());
    return createDescriptor(source,{variables:[a,b],blocks,constraints});
}

function diagnostics(d) {
    const {violation, complementarity} = d.feasibility();
    return [violation,complementarity];
}

const scaled = (await readFile(new URL("solver-schur-mass.csv", import.meta.url), "utf8")).trim().split("\n");
assert.equal(scaled.length, 12);
for (const [index,row] of rows.concat(scaled).entries()) {
    const id = index % 6;
    const factor = [1, 1.25, 0.5][Math.floor(index / 6)];
    const d = await system(id);
    d.setMassFactor(factor);
    const {activeDofs:n,activeConstraints:k} = d;
    const actual = [id,n,k,Number(d.supportsSchur)];
    if (id >= 3) d.setMassInverse(Array.from({length:n*n},(_,i) =>
        Math.floor(i/n) === i%n ? 0.5/(1+i%n) : 0.0625));
    actual.push(Number(d.hasMassInverse),Number(d.supportsSchur),...diagnostics(d));
    const x = Array.from({length:k},(_,i) => 0.75*i-1);
    const rhs = d.schurRhs();
    const mif = d.state();
    const {product,inverseDiagonal} = d.schurProduct(x,true);
    assert.deepEqual(d.schurProduct(x),{product,inverseDiagonal:null});
    d.schurDiagonal().forEach((a,i) => assert.ok(Math.abs(a*inverseDiagonal[i]-1) < 1e-14));
    actual.push(...rhs,...mif,...product,...inverseDiagonal,...d.state());
    d.schurIncrement(mif);
    actual.push(...d.state());
    d.schurIncrementBy(x);
    actual.push(...d.state());
    d.schurIncrement();
    actual.push(...d.state(),...diagnostics(d));
    const expected = row.split(",").map(Number);
    if (index >= 6) assert.equal(expected.shift(), factor);
    assert.equal(actual.length,expected.length);
    actual.forEach((v,i) => assert.ok(Math.abs(v-expected[i]) < 1e-13, "case " + id + " field " + i));
}

const d = await system(0);
const before = d.state();
for (const factor of [0, -1, Number.MIN_VALUE]) {
    d.setMassFactor(factor);
    assert.throws(() => d.schurRhs());
    assert.throws(() => d.schurDiagonal());
    assert.throws(() => d.schurProduct([1,1,1], true));
    assert.throws(() => d.schurIncrement());
    assert.throws(() => d.schurIncrementBy([1,1,1]));
    assert.deepEqual(d.state(), before);
}
d.setMassFactor(1);
assert.throws(() => d.setMassInverse([1]));
assert.throws(() => d.setMassInverse(Array(9).fill(NaN)));
assert.equal(d.hasMassInverse,false);
assert.throws(() => d.schurIncrement([1]));
assert.throws(() => d.schurIncrementBy([1,2,Infinity]));
assert.throws(() => d.schurProduct([],true));
d.setMassInverse(Array(9).fill(0));
assert.throws(() => d.schurProduct([1,1,1],true));
assert.equal(d.schurProduct([1,1,1]).inverseDiagonal,null);
assert.deepEqual(d.state(),before);
const stiff = await system(6);
stiff.setMassInverse(Array(9).fill(1));
assert.equal(stiff.supportsSchur,false);
assert.throws(() => stiff.schurRhs());
console.log("Replayed 18 C++ local and externally inverted Schur systems");

import assert from "node:assert/strict";
import {readFile} from "node:fs/promises";
import {createVariables, createDescriptor} from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(process.argv[2] ??
    "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("solver-edit.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const d = await createDescriptor(source);
function sample(i) {
    const vars = d.variables(), constraints = d.constraints();
    const row = [i, vars.length, constraints.length, d.activeDofs, d.activeConstraints,
        d.massFactor(), Number(d.supportsSchur)];
    for (const v of vars) {
        row.push(v.offset, Number(v.disabled));
        for (let j = 0; j < v.dof; j++) row.push(v.state[j], v.force[j], v.mass[j]);
    }
    for (const c of constraints) row.push(Number(c.disabled), Number(c.unilateral),
        c.bias, c.compliance, c.lambda, ...c.jacobian[0], ...c.jacobian[1]);
    assert.deepEqual(row, rows[i]);
}
sample(0);
assert.equal(d.unknowns().length, 0);
assert.throws(() => d.setMassInverse([]));
d.setMassFactor(1.25);
const a = await createVariables(source, {diagonal:true, dof:2});
const b = await createVariables(source, {diagonal:true});
a.setMass([2,3]); a.setState([1,2]); a.setForce([4,5]);
b.setMass([4]); b.setState([3]); b.setForce([6]);
const stage = d.beginInsertion();
stage.insertVariables(a);
stage.insertVariables(b);
stage.insertConstraint({variables:[0,1], jacobian:[[1,-1],[0.5]]});
stage.insertConstraint({variables:[1,0], jacobian:[[-1],[-2,1]], unilateral:true});
stage.endInsertion();
assert.equal(rows.length, 9);
for (let i = 1; i <= 8; i++) {
    const edit = d.beginEdit(), stale = d.beginEdit();
    edit.variables[1].disabled = i === 2 || i === 3;
    edit.variables[0].state[1] = -i*0.25;
    edit.variables[1].force[0] = i*0.625;
    edit.constraints.forEach((c,j) => {
        c.disabled = (i+j)%4 === 0;
        c.bias = -2*i+j;
        c.compliance = (2*i+j)/32;
        c.lambda = i*0.125+j;
    });
    edit.constraints[0].jacobian[0][0] = 0.25*i;
    edit.endInsertion();
    assert.throws(() => stale.endInsertion());
    edit.variables[0].mass.fill(0);
    d.constraints()[0].jacobian[0].fill(0);
    sample(i);
}
const stale = d.beginEdit();
d.setMassInverse(Array(9).fill(1));
assert.throws(() => stale.endInsertion());
for (const invalidate of [
    e => { e.variables[0].force[1] = Infinity; },
    e => { e.variables[0].state = [2]; },
    e => { e.variables[0].offset = -1; },
    e => { e.constraints[0].jacobian[1] = [1,2]; },
    e => { e.constraints[1].bias = NaN; },
    e => { e.variables.pop(); },
]) {
    const edit = d.beginEdit();
    invalidate(edit);
    assert.throws(() => edit.endInsertion());
    assert.ok(d.hasMassInverse);
    sample(8);
}
d.beginEdit().endInsertion();
assert.ok(!d.hasMassInverse);
const v = await createVariables(source, {dof:2});
const dense = await createDescriptor(source, {variables:[v], blocks:[
    {variables:[0], hasKR:false, matrix:[1,0,0,1]}]});
const edit = dense.beginEdit();
edit.variables[0].mass[0] = 2;
edit.variables[0].inverseMass[0] = 0.5;
edit.blocks[0].matrix[3] = 4;
edit.endInsertion();
assert.deepEqual([...dense.diagonal()], [3,5]);
assert.deepEqual([...dense.variables()[0].inverseMass], [0.5,0,0,1]);

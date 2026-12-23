import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createVariables, createDescriptor, createSparseMatrix } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(process.argv[3] ?? new URL("solver-descriptor.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 6);
const dumps = (await readFile(process.argv[4] ?? new URL("solver-dump.csv",import.meta.url),"utf8"))
    .trim().split("\n").map(row => row.split(",").map(Number));
assert.equal(dumps.length,109);
function compareFile(id,base,file,actual) {
    const [a,b,c,...bytes] = dumps[file === 9 ? 108 : 18*id+9*base+file];
    assert.deepEqual([a,b,c],[id,base,file]);
    assert.equal(actual,new TextDecoder().decode(Uint8Array.from(bytes)));
}
const sparse = (rows, columns) => createSparseMatrix(module, { rows, columns });
const emit = entries => [entries.length, ...entries.flat()];

for (const [id, expected] of rows.entries()) {
    const [a,b,c] = await Promise.all([createVariables(module,{dof:2}),
        createVariables(module,{diagonal:true}), createVariables(module,{diagonal:true,dof:2})]);
    a.setMass([2,-0.5,-0.5,3]);
    b.setMass([4]);
    c.setMass([5,7]);
    a.setState([0.25,0.5]); b.setState([0.75]); c.setState([1,1.25]);
    a.setForce([3,2]); b.setForce([1]); c.setForce([0,-1]);
    b.setOffset(77); c.setOffset(99);
    b.setDisabled(id === 2 || id === 4);
    c.setDisabled(id === 3);
    const block = (variables,n,seed) => ({
        variables, hasKR: id !== 4, matrix: Array.from({length:n*n}, (_,i) => {
            const r = Math.floor(i/n), c = i%n;
            return ((7*r + 3*c + seed)%9 - 4)/16 + (r === c ? 1.25 : 0);
        })
    });
    const blocks = id === 0 ? [] : [block([2,0],4,1),block([1,0,2],5,5)];
    const constraints = id === 5 ? [] : [
        {variables:[0,2],jacobian:[[1,-2],[0,0.75]],bias:0.25,lambda:0.5,compliance:0.125},
        {variables:[2,1],jacobian:[[0.5,1],[-1]],bias:-0.5,lambda:-0.25,compliance:0.0625,unilateral:true},
        {variables:[1,0],jacobian:[[0.75],[-1,0]],bias:1,lambda:0.125,disabled:id === 3 || id === 4}
    ];
    const d = await createDescriptor(module, { variables:[a,b,c], blocks, constraints });
    const scale = [1,0.5,-2,4,1,1][id];
    d.setMassFactor([1,2,1.25,-1,0,1][id]);
    for (const base of [0,1]) {
        const {H,Cq,E,f,b} = d.matrixBlocks(Boolean(base));
        const assembled = d.matrixFiles(Boolean(base));
        const products = d.matrixFiles(Boolean(base),true);
        [H,Cq,E,f,b,assembled.Z,assembled.rhs,products.Z,products.rhs].forEach((data,i) =>
            compareFile(id,base,i,data));
    }
    const metadata = d.metadataJSON();
    compareFile(0,0,9,metadata);
    const snapshot = d.unknowns();
    d.readMetadata(metadata);
    assert.throws(() => d.readMetadata(metadata.replace(": 0",": 1")));
    assert.throws(() => d.readMetadata("{}"));
    assert.deepEqual(d.unknowns(),snapshot);
    assert.throws(() => d.matrixBlocks(0));
    assert.throws(() => d.matrixFiles(true,1));
    const {activeDofs:n,activeConstraints:k} = d;
    const x = Array.from({length:n+k}, (_,i) => 0.5*i-1);
    const {upper,lower} = d.productParts(x.slice(0,n),x.slice(n),true);
    const {entries,rhs} = d.assemble(scale);
    assert.deepEqual(rhs, d.rhs(scale));
    const y = Array(n+k).fill(0);
    for (const [r,c,v] of d.assemble().entries) y[r] += v*x[c];
    const product = d.product(x);
    y.forEach((value,i) => assert.ok(value === product[i]));
    const actual = [id,n,k,d.massFactor(),scale,Number(d.blockCount > 0),Number(d.supportsSchur),
        ...d.offsets,...d.state(),...d.forces(),...d.biases(),...d.multipliers(),...d.unknowns(),
        ...d.diagonal(),...d.diagonal().slice(0,n),...d.lowerDiagonal(),
        ...product,...upper,...lower,...rhs,...emit(entries)];
    const sub = await sparse(n+k+2,n+k+3);
    sub.setElement(1,2,9);
    d.pasteInto(sub, {row:1,column:2,scale});
    d.pasteInto(sub, {part:"jacobian",row:n+1,column:2,bilateralOnly:true});
    d.pasteInto(sub, {part:"transpose",row:1,column:n+2,bilateralOnly:true});
    d.pasteInto(sub, {part:"compliance",row:n+1,column:n+2,bilateralOnly:true,scale});
    actual.push(...emit(sub.entries()));
    if (id) {
        const second = d.block(1);
        assert.deepEqual(second.variables, blocks[1].variables);
        assert.deepEqual([...second.matrix], blocks[1].matrix);
        const result = d.blockAdd(1,Array(n).fill(1),x.slice(0,n));
        const target = await sparse(n+2,n+3);
        target.setElement(0,0,10);
        target.setElement(1,2,-5);
        d.pasteInto(target,{part:"block",index:1,row:1,column:2,scale,overwrite:id%2 !== 0});
        actual.push(Number(second.hasKR),...result,...d.blockAdd(1,result),...emit(target.entries()));
    }
    actual.push(...d.projectMultipliers(d.multipliers()),...d.projectUnknowns(x));
    d.setUnknowns(x,scale);
    actual.push(...d.state(),...d.multipliers());
    assert.equal(actual.length,expected.length);
    actual.forEach((v,i) => assert.ok(v === expected[i], `case ${id} field ${i}: ${v} != ${expected[i]}`));
    const saved = d.unknowns();
    const stored = sub.entries();
    for (const bad of [
        () => d.setMassFactor(NaN), () => d.setUnknowns(saved,0),
        () => d.setState([]), () => d.setMultipliers([Infinity]), () => d.block(2),
        () => d.projectUnknowns([]), () => d.product([1]), () => d.assemble(0),
        () => d.pasteInto(sub,{column:n+k+2}), () => d.pasteInto(sub,{part:"typo"})
    ]) assert.throws(bad, RangeError);
    assert.deepEqual(saved, d.unknowns());
    assert.deepEqual(stored, sub.entries());
    assert.equal(b.offset(), 77);
}
const v = await createVariables(module);
for (const invalid of [
    {variables:[]}, {variables:[{}]}, {variables:[v],blocks:[{variables:[1],matrix:[0]}]},
    {variables:[v],blocks:[{variables:[0,0],matrix:[1,2,3,4]}]},
    {variables:[v],constraints:[{variables:[0,0],jacobian:[[1],[2]]}]}
]) await assert.rejects(createDescriptor(module,invalid), RangeError);
// The row flags are those of ChConstraint: a negative compliance term is rejected, and a
// unilateral or compliant row built through the export is valid and stays in the solve.
{
    const w = await createVariables(module);
    const row = extra => ({variables:[0,1],jacobian:[[1],[-1]],...extra});
    await assert.rejects(createDescriptor(module,{variables:[v,w],constraints:[row({compliance:-1})]}), RangeError);
    const d = await createDescriptor(module,{variables:[v,w],constraints:[
        row({unilateral:true}), row({compliance:0.5}), row({disabled:true})]});
    assert.equal(d.activeConstraints, 2);
}
const empty = await createDescriptor(module, {variables:[v], blocks:[{variables:[],matrix:[]}]});
assert.deepEqual([...empty.blockAdd(0,[1],[1])],[1]);
empty.setState([2]);
empty.setMultipliers([]);
assert.deepEqual([...empty.state()],[2]);
assert.deepEqual([...v.state()],[0]);

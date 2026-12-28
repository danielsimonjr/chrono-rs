import assert from "node:assert/strict";
import {readFile} from "node:fs/promises";
import {createVariables, createDescriptor} from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(process.argv[2] ??
    "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
for (const legacy of [false, true]) {
    const path = legacy ? "solver-insertion-archive.csv" : "solver-insertion.csv";
    const rows = (await readFile(new URL(path,import.meta.url),"utf8")).trim().split("\n");
    assert.equal(rows.length, 6);
    const a = await createVariables(source, {diagonal:true, dof:2});
    const b = await createVariables(source, {diagonal:true});
    a.setMass([2,3]);
    b.setMass([4]);
    const d = await createDescriptor(source,{variables:[b],massFactor:1.25});
    d.setMassInverse([0.25]);
    const bad = d.beginInsertion();
    bad.insertVariables(b);
    bad.insertConstraint({variables:[0,1],jacobian:[[1],[1]]});
    assert.throws(() => bad.endInsertion());
    assert.ok(d.hasMassInverse);
    const stale = d.beginInsertion();
    for (const [i, line] of rows.entries()) {
        const stage = d.beginInsertion();
        b.setDisabled(i === 2 || i === 3);
        const variables = [i%2,1-i%2];
        assert.equal(stage.insertVariables(i%2 ? b : a),0);
        assert.equal(stage.insertVariables(i%2 ? a : b),1);
        if (i === 0) stage.insertKrmBlock({variables,matrix:[1,0,0,0,1,0,0,0,1]});
        for (let j = 0; j < 9; ++j) {
            const id = stage.insertConstraint({variables,jacobian:[[1+j/4,1-j/2],[-0.5-j]],
                compliance:j/32, disabled:j === 8 && i%2 === 1, unilateral:j === 4});
            assert.equal(id,j);
        }
        stage.endInsertion();
        if (legacy) d.setLegacySchurMassFactor(true);
        assert.throws(() => stage.endInsertion());
        assert.throws(() => stale.insertVariables(b));
        assert.equal(d.blockCount,Number(i === 0));
        assert.equal(d.hasMassInverse,false);
        const values = [i,d.activeDofs,d.activeConstraints,...variables.map(index => d.offsets[index]),
            d.massFactor(),Number(d.supportsSchur),...d.diagonal()];
        if (d.supportsSchur) {
            const x = Array.from({length:d.activeConstraints},(_,j) => j/2-2);
            for (const starts of [[], [1,5], []]) {
                d.setFrictionAveraging(starts);
                for (const invalid of [[7],[2,1],[1,2],[NaN],[1.5],[-1],[9]]) {
                    assert.throws(() => d.setFrictionAveraging(invalid));
                }
                const {product,inverseDiagonal} = d.schurProduct(x,true);
                values.push(...product,...inverseDiagonal);
            }
        }
        const expected = line.split(",").map(Number);
        assert.equal(values.length,expected.length);
        values.forEach((v,j) => assert.ok(Math.abs(v-expected[j]) < 1e-12, "case " + i + " field " + j));
    }
}

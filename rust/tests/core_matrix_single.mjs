import assert from "node:assert/strict";
import {readFile} from "node:fs/promises";
import {createSingleMath} from "../web/chrono.mjs";
const module = await WebAssembly.compile(await readFile(process.argv[2] ??
    "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const m = await createSingleMath(module);
const text = await readFile(new URL("core-matrix-single.csv", import.meta.url), "utf8");
const cases = text.trim().split("\n").map(line => Float32Array.from(line.split(","), Number));
assert.equal(cases.length, 32);
for (const [i,r] of cases.entries()) {
    assert.equal(r.length, 481);
    const rows = r.slice(1,91), cols = r.slice(91,163), x = r.slice(163,169);
    const a = m.readBlock6(rows,9,10,i%4,i%5);
    const b = m.readBlock6(cols,8,9,i%3,i%4,true);
    const at = m.transpose6(a);
    assert.deepEqual(a,r.slice(169,205));
    assert.deepEqual(b,r.slice(205,241));
    assert.deepEqual(at,r.slice(241,277));
    const products = [...m.multiply6(a,b), ...m.transform6(a,x)];
    assert.equal(products.length,42);
    products.forEach((x,j) => assert.ok(Math.abs(x-r[277+j]) <= 2e-6, "case " + i + " product " + j));
    assert.deepEqual(m.writeBlock6(rows,9,10,i%4,i%5,at), r.slice(319,409));
    assert.deepEqual(m.writeBlock6(cols,8,9,i%3,i%4,a,true), r.slice(409));
    assert.deepEqual(rows,r.slice(1,91));
    assert.deepEqual(cols,r.slice(91,163));
}
const a = new Float32Array(36).fill(2);
for (const bad of [1,-1,0.5,2**32,NaN]) {
    assert.throws(() => m.readBlock6(a,6,6,0,bad));
    assert.throws(() => m.writeBlock6(a,6,6,bad,0,a));
}
assert.throws(() => m.transform6(a,[1,2]));
assert.throws(() => m.readBlock6(a,6,7,0,0));
assert.throws(() => m.transpose6(Array(36).fill(1e40)));
assert.throws(() => m.multiply6(a,Array(36).fill(1e38)));

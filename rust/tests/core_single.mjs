import assert from "node:assert/strict";
import {readFile} from "node:fs/promises";
import {createSingleMath} from "../web/chrono.mjs";
const module = await WebAssembly.compile(await readFile(process.argv[2] ??
    "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const m = await createSingleMath(module);
const rows = (await readFile(new URL("core-single.csv",import.meta.url),"utf8")).trim().split("\n");
assert.equal(rows.length,64);
const b = [0.25,-2.125,0.75], p = [-0.5,0.5,0.5,0.5];
for (const row of rows) {
    const r = row.split(",").map(Number);
    const a = m.vector(r.slice(1,4)), raw = m.quaternion(r.slice(4,8));
    assert.ok(a instanceof Float32Array && raw instanceof Float32Array);
    const axis = m.normalizeVector(a), {ok,value:q} = m.normalizeQuaternion(raw);
    const matrix = m.matrix(q);
    const values = [...a,...raw,...m.add(a,b),...m.subtract(a,b),...m.cross(a,b),m.dot(a,b),
        Number(axis.ok),...axis.value,Number(ok),...q,...m.multiply(q,p),
        ...m.rotate(q,b),...m.rotateBack(q,b),...matrix,...m.transform(matrix,b)];
    assert.equal(values.length,r.length-8);
    values.forEach((v,i) => assert.ok(v === r[8+i], "case "+r[0]+" result "+i));
}
for (const fail of [() => m.vector([0,1]), () => m.quaternion([1,2,3,Number.MAX_VALUE]),
    () => m.dot([NaN,1,2],b), () => m.normalizeVector([1e38,1,1]), () => m.multiply(p,b)]) {
    assert.throws(fail,RangeError);
}

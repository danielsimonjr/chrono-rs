import assert from "node:assert/strict";
import {readFile} from "node:fs/promises";
import {createSingleMath} from "../web/chrono.mjs";
const module = await WebAssembly.compile(await readFile(process.argv[2] ??
    "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const m = await createSingleMath(module);
const text = await readFile(new URL("core-single-frames.csv", import.meta.url), "utf8");
const rows = text.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 48);
for (const r of rows) {
    const a = r.slice(1, 8), b = r.slice(8, 15);
    const w = r.slice(15, 21), v = w.slice(0, 3);
    const p = r.slice(21, 23), q = [0.3, -0.875];
    const ints = r.slice(24, 27), pair = r.slice(27, 29);
    const {ok, value} = m.normalizePlanar(p);
    const values = [
        ...m.integerMask(ints).map(Number), ...m.integerMask(pair).map(Number),
        ...m.scaleInteger(ints, r[23]),
        ...m.planar(p), ...m.planarAdd(p,q), ...m.planarSubtract(p,q),
        ...m.planarMultiply(p,q), m.planarDot(p,q), Number(ok), ...value,
        ...m.compose(a,b), ...m.relative(a,b), ...m.inverse(a), ...m.compose(a,b),
        ...m.transformPoint(a,v), ...m.inverseTransformPoint(a,v),
        ...m.transformDirection(a,v), ...m.inverseTransformDirection(a,v),
        ...m.transformWrench(a,w), ...m.inverseTransformWrench(a,w),
        ...m.transformWrench(a,w), ...m.inverseTransformWrench(a,w),
    ];
    assert.equal(values.length, 84);
    values.forEach((x,i) => assert.ok(x === r[29+i], "row " + r[0] + " column " + (i+29)));
}
assert.deepEqual(Array.from(m.scaleInteger([2147483647,-2147483648,16777217], 0.5)),
    [1073741823.5, -1073741824, 8388608.5]);
assert.throws(() => m.integerMask([0, 4294967296]));
assert.throws(() => m.scaleInteger([1, 2.5, 3], 1));
assert.throws(() => m.compose([0, 0, 0], [0, 0, 0]));
assert.throws(() => m.normalizePlanar([1e39, 1]));

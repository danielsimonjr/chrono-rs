import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createVector3Math } from "../web/chrono.mjs";

const math = await createVector3Math(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const trace = await readFile(new URL("./core-vector3.csv", import.meta.url), "utf8");
for (const line of trace.trim().split("\n")) {
    const [x,y,z,u,v,w,s,...expected] = line.split(",").map(Number);
    const a = [x,y,z], b = [u,v,w];
    const { valid, direction } = math.normalize(a);
    const { norm, squared, infinity, chronoMaxComponent } = math.lengths(a);
    const { equal, within, lt, le, gt, ge } = math.compare(a,b,Math.abs(s));
    const { yz, polar, rx } = math.unitAngles(direction);
    const values = [
        ...math.add(a,b), ...math.subtract(a,b), ...math.multiply(a,b), ...math.divide(a,b),
        ...math.negate(a), ...math.scale(a,s), ...math.divideScalar(a,s),
        ...math.min(a,b), ...math.max(a,b), ...math.cross(a,b),
        math.dot(a,b), norm, squared, infinity, +valid, ...direction,
        ...math.chronoOrthogonal(a), ...math.withLength(a,s), ...math.abs(a),
        chronoMaxComponent, +math.compare(a,[0,0,0]).equal, +equal, +within, +lt, +le, +gt, +ge,
        yz, polar, rx, ...math.fromPolar(s,v),
    ];
    assert.equal(values.length, expected.length);
    values.forEach((actual,i) => {
        const target = expected[i];
        assert.ok(Math.abs(actual-target) <= 4e-15*Math.max(1,Math.abs(target)),
            `${a} field ${i} ${actual} vs ${target}`);
    });
}
assert.throws(() => math.unitAngles([2,0,0]), RangeError);
assert.throws(() => math.add([1,0], [0,0,1]), RangeError);
assert.throws(() => math.fromPolar(0, NaN), RangeError);
assert.throws(() => math.divideScalar([1,2,3],0), RangeError);

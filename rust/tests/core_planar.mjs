import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createPlanarMath } from "../web/chrono.mjs";

const plane = await createPlanarMath(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
async function rows(file) {
    const csv = await readFile(new URL(file, import.meta.url), "utf8");
    return csv.trim().split("\n").map(line => line.split(",").map(Number));
}
function compare(values, expected) {
    assert.equal(values.length, expected.length);
    values.forEach((x, i) => {
        const y = expected[i];
        assert.ok(Math.abs(x - y) <= 3e-15 * Math.max(1, Math.abs(y)), `${i}: ${x} vs ${y}`);
    });
}

for (const [x, y, u, v, s, ...expected] of await rows("./core-planar.csv")) {
    const a = [x,y], b = [u,v];
    const { norm, squared, infinity, maxComponent } = plane.lengths(a);
    const { valid, direction } = plane.normalize(a);
    const { equal, within, lt, le, gt, ge } = plane.compare(a, b, Math.abs(s));
    compare([
        ...plane.add(a,b), ...plane.subtract(a,b), ...plane.multiply(a,b), ...plane.divide(a,b),
        ...plane.negate(a), ...plane.scale(a,s), ...plane.divideScalar(a,s), plane.dot(a,b),
        norm, squared, infinity, +valid, ...direction, ...plane.orthogonal(a), ...plane.withLength(a,s),
        ...plane.rotate(a,s), ...plane.abs(a), maxComponent, +plane.compare(a,[0,0]).equal,
        +equal, +within, +lt, +le, +gt, +ge,
    ], expected);
}
for (const [n, ...row] of await rows("./planar-hull.csv")) {
    const input = Array.from({length:n}, (_,i) => row.slice(2*i, 2*i+2));
    const { perimeter, area, points } = plane.jarvis(input);
    compare([perimeter,area,points.length,...points.flat()], row.slice(2*n));
    assert.deepEqual(plane.graham(input), { perimeter, area, points });
    const compiled = plane.graham(input, { compiledQuirks: true });
    assert.deepEqual(compiled, n > 3 ? { perimeter: 0, area: 0, points: [] } : { perimeter, area, points });
}
assert.throws(() => plane.graham([]), RangeError);
assert.throws(() => plane.graham([[0, 0]], { compiledQuirks: 1 }), RangeError);
assert.throws(() => plane.jarvis([]), RangeError);
assert.throws(() => plane.jarvis([[NaN,0]]), RangeError);
assert.throws(() => plane.divide([1,1],[1,0]), RangeError);
assert.throws(() => plane.compare([1,1],[1,1],-1), RangeError);
assert.equal(plane.compare([1,3],[1,1],2).within, false);

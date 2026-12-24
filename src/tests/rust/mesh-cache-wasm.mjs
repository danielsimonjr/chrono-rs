// node mesh-cache-wasm.mjs /path/to/wasm-runtime [path/to/cache.csv]
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { resolve } from "node:path";
import { pathToFileURL } from "node:url";

const runtime = pathToFileURL(resolve(process.argv[2]) + "/");
const { createSystem } = await import(new URL("chrono.mjs", runtime));
const world = await createSystem(await readFile(new URL("chrono_rs.wasm", runtime)));
const input = await readFile(process.argv[3] ?? "cache.csv", "utf8");
const pose = (r, i) => ({position: r.slice(i, i + 3), orientation: r.slice(i + 3, i + 7)});
const point = (r, i) => ({
    localA: r.slice(i, i + 3),
    localB: r.slice(i + 3, i + 6),
    normalOnB: r.slice(i + 6, i + 9),
    distance: r[i + 9],
});

const operations = [0, 0, 0], sizes = [0, 0, 0, 0, 0];
let points = [], currentCase, frame;
for (const line of input.trim().split(/\r?\n/).slice(1)) {
    const r = line.split(",").map(Number);
    const [id, step, op, threshold] = r, count = r[28];
    const label = "case " + id + " frame " + step;
    assert.ok(r.every(Number.isFinite) && [0, 1, 2].includes(op), label);
    assert.ok(Number.isInteger(count) && count >= 0 && count <= 4, label);
    assert.equal(r.length, 29 + 10 * count, label);
    if (op === 0) {
        points = [];
        currentCase = id;
        frame = 0;
    }
    assert.equal(id, currentCase, label);
    assert.equal(step, frame, label);
    if (op !== 0) {
        const candidate = op === 1 ? point(r, 18) : null;
        points = world.updateContactManifold(points, pose(r, 4), pose(r, 11), candidate, threshold);
    }
    // Feed the actual cache into the next frame. Compare every slot in
    // order, treating positive and negative zero as the same coordinate.
    assert.equal(points.length, count, label);
    for (const [i, actual] of points.entries()) {
        const expected = point(r, 29 + 10 * i);
        for (const field of ["localA", "localB", "normalOnB"]) {
            assert.equal(actual[field].length, 3, label);
            for (let j = 0; j < 3; ++j) {
                assert.ok(actual[field][j] === expected[field][j],
                    label + " slot " + i + " " + field + "[" + j + "] got " +
                    actual[field][j] + " expected " + expected[field][j]);
            }
        }
        assert.ok(actual.distance === expected.distance, label + " slot " + i + " distance");
    }
    operations[op]++;
    sizes[count]++;
    frame++;
}
console.log({resets: operations[0], updates: operations[1], refreshOnly: operations[2], sizes});
assert.deepEqual(operations, [10, 506, 58]);
assert.ok(sizes.every(n => n > 0));

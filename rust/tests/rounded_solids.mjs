import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { join } from "node:path";
import {
    roundedBoxProperties, roundedCylinderProperties, readRoundedArchive
} from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("rounded-solids.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 56);

let peak = 0;
function close(actual, expected) {
    assert.equal(actual.length, expected.length);
    for (const [i, x] of expected.entries()) {
        const error = Math.abs(x - actual[i]);
        assert.ok(error <= 5e-15 * Math.abs(x), `${actual[i]} vs ${x}`);
        if (x) peak = Math.max(peak, error / Math.abs(x));
    }
}

const uvw = [0.125, 0.75, 1];
for (const row of rows) {
    const [kind, a, b, c, r] = row;
    const shape = kind === 0
        ? await roundedBoxProperties(source, [a,b,c], r, uvw)
        : await roundedCylinderProperties(source, a, b, r);
    close(kind === 0 ? shape.lengths : [shape.radius, shape.height, 0], row.slice(1,4));
    const [x,y,z] = shape.gyration;
    close([shape.sphereRadius, shape.volume, x,0,0, 0,y,0, 0,0,z,
        ...shape.bounds.min, ...shape.bounds.max, shape.boundingRadius, ...shape.center], row.slice(4,25));
    assert.equal(shape.effectiveRadius, Math.min(r, ...shape.bounds.max));
    if (kind === 0) close(shape.point, row.slice(25));
    else assert.equal(shape.point, undefined);
    assert.deepEqual(await readRoundedArchive(source, shape.archive, uvw), shape);
}

for (const name of ["rounded-box.json", "rounded-cylinder.json"]) {
    const text = await readFile(new URL(name, import.meta.url), "utf8");
    const solid = await readRoundedArchive(source, text);
    assert.deepEqual(JSON.parse(solid.archive), JSON.parse(text));
    if (process.argv[3]) await writeFile(join(process.argv[3], name), solid.archive);
    await assert.rejects(readRoundedArchive(source, text.replace("ChGeometry__Type", "wrong")));
    await assert.rejects(readRoundedArchive(source, text.replace("solid", "other")));
}
for (const r of [1e-90, 1, 1e90]) {
    for (const p of [await roundedBoxProperties(source, [2*r,2*r,2*r], 3*r),
                     await roundedCylinderProperties(source, r, 2*r, 3*r)]) {
        close([p.volume, p.boundingRadius, ...p.gyration], [4*Math.PI*r*r*r/3, r, ...Array(3).fill(0.4*r*r)]);
    }
}
for (const r of [-1, NaN, Infinity]) {
    await assert.rejects(roundedBoxProperties(source, [1,1,1], r));
    await assert.rejects(roundedCylinderProperties(source, 1, 1, r));
}
await assert.rejects(roundedBoxProperties(source, [0,1,2], 0));
await assert.rejects(roundedCylinderProperties(source, 1, -1, 0));
await assert.rejects(roundedBoxProperties(source, [1,2,3], 0, [0,0,Number.MAX_VALUE]));
await assert.rejects(roundedCylinderProperties(source, 1e200, 1e200, 1));
console.log(`Rounded solids match ${rows.length} C++ records, peak relative difference ${peak}`);

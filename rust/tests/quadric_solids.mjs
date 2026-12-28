import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { join } from "node:path";
import {
    coneProperties, ellipsoidProperties, meshMassProperties, readQuadricArchive
} from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("quadric-solids.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 24);
function compare(actual, expected, tolerance) {
    assert.equal(actual.length, expected.length);
    const error = Math.max(...actual.map((x, i) => Math.abs(x - expected[i])));
    assert.ok(error <= tolerance, `${error} exceeds ${tolerance}`);
    return error;
}

const cone = await coneProperties(source, 1, 4);
assert.deepEqual(cone.center, [0, 0, -1]);
assert.deepEqual(cone.chronoBarycenter, [0, 0, 0]);
assert.deepEqual(cone.gyration, [0.75, 0.75, 0.3]);
assert.deepEqual(cone.chronoGyration, [1.75, 1.75, 0.3]);

let peak = 0;
for (const row of rows) {
    const [kind, x,y,z] = row;
    const [segments, bands, vertices, faces] = row.slice(21,25);
    const p = kind === 0 ? await coneProperties(source, x, y, {segments})
        : await ellipsoidProperties(source, [x,y,z], {segments, bands});
    const moment = kind === 0 ? p.chronoGyration : p.gyration;
    compare([p.volume, ...moment, ...moment,
        ...p.center, ...p.bounds.min, ...p.bounds.max, p.boundingRadius], row.slice(4,21), 1e-14);
    if (kind === 0) {
        assert.deepEqual(p.center, [0,0,-y/4]);
        assert.deepEqual(p.chronoBarycenter, [0,0,0]);
        compare(p.gyration, p.chronoGyration.map((v,i) => i === 2 ? v : v - y*y/16), 1e-15);
    } else {
        assert.deepEqual(p.center, [0,0,0]);
        assert.deepEqual(p.gyration, p.chronoGyration.map(v => v*4));
    }
    assert.equal(p.mesh.positions.length, 3*vertices);
    assert.equal(p.mesh.indices.length, 3*faces);
    assert.ok(p.mesh.closed);
    const m = await meshMassProperties(source, p.mesh);
    peak = Math.max(peak, compare([m.mass, ...m.center, ...m.inertia.flat()], row.slice(25), 5e-13));
    compare(m.center, p.center, 1e-12);
    if (segments === 128) {
        const actual = [m.mass, ...m.inertia.map((r, i) => r[i] / m.mass)];
        const exact = [p.volume, ...p.gyration];
        actual.forEach((value, i) => assert.ok(Math.abs(value / exact[i] - 1) < 0.002));
    }
}
for (const name of ["quadric-cone.json", "quadric-ellipsoid.json"]) {
    const text = await readFile(new URL(name, import.meta.url), "utf8");
    const p = await readQuadricArchive(source, text);
    assert.equal(p.mesh, null);
    assert.deepEqual(JSON.parse(p.archive), JSON.parse(text));
    if (process.argv[3]) await writeFile(join(process.argv[3], name), p.archive);
    await assert.rejects(readQuadricArchive(source, text.replace("solid", "wrong")));
    await assert.rejects(readQuadricArchive(source, text.replace("ChGeometry__Type", "other")));
}
for (const segments of [-1, 2, 1.5, 32769, 2**32 + 4]) {
    await assert.rejects(coneProperties(source, 1, 1, {segments}));
}
await assert.rejects(ellipsoidProperties(source, [1,2,3], {segments:256, bands:256}));
await assert.rejects(ellipsoidProperties(source, [1,2,3], {segments:8, bands:1}));
await assert.rejects(ellipsoidProperties(source, [1,2,0]));
await assert.rejects(coneProperties(source, -1, 1));
await assert.rejects(coneProperties(source, 1, 1, 8));
await assert.rejects(coneProperties(source, 1, 1, {segment: 8}));
console.log(`Cone and ellipsoid C++ replay passed. Maximum absolute mesh integral difference ${peak}.`);

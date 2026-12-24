import assert from "node:assert/strict";
import {readFile} from "node:fs/promises";
import {createDataPaths} from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
assert.deepEqual(WebAssembly.Module.imports(module), []);
const read = file => readFile(new URL(file, import.meta.url), "utf8");
const curveName = "vehicle/paths/curve.txt";
const objName = "testing/dem/one_facet.obj";
const assets = new Map([
    ["data/" + curveName, await read("core-data-curve.txt")],
    ["data/" + objName, await read("core-data-facet.txt")],
]);
const directories = [], requests = [];
const paths = await createDataPaths(module, {
    createDirectory(path) {
        directories.push(path);
        if (path === "file/child") throw new Error("not a directory");
        return Boolean(path) && path !== "file";
    },
    async readText(key) {
        requests.push(key);
        if (!assets.has(key)) throw new Error("asset missing");
        return assets.get(key);
    },
});

const rows = (await read("core-data-path.csv")).trim().split("\n");
for (const [i, row] of rows.entries()) {
    const [data, name, file, output, test] = row.split(",");
    if (i) {
        paths.setDataPath(data);
        paths.setOutputPath(output);
        paths.setTestOutputPath(test);
    }
    assert.equal(paths.getDataPath(), data);
    assert.equal(paths.getDataFile(name), file);
    assert.equal(directories.length, i * 2);
    assert.equal(paths.getOutputPath(), output);
    assert.equal(paths.getTestOutputPath(), test);
    assert.deepEqual(directories.slice(-2), [output, test]);
}
for (const path of ["x/y", "x/y", "file", "file/child", ""]) {
    assert.equal(paths.createOutputDirectory(path), path === "x/y");
}
assert.deepEqual(requests, []);

paths.setDataPath("data");
assert.equal(paths.getDataFile("../a"), "data../a");
assert.equal(paths.resource("π/shoe 2.obj"), "data/π/shoe 2.obj");
for (const bad of ["", "/file", "a/", "a//b", "a/./b", "..", "a/../b", "C:/b", "a\\b",
    "a?b", "%2e%2e/b", "x#y", "x\0", "x\n", "a /b"]) {
    assert.throws(() => paths.resource(bad), RangeError);
    await assert.rejects(paths.readText(bad), RangeError);
}
for (const bad of [null, undefined, {}, "x\0y", "\ud800", "é".repeat(2049)]) {
    assert.throws(() => paths.setDataPath(bad), RangeError);
    assert.throws(() => paths.setOutputPath(bad), RangeError);
    assert.throws(() => paths.setTestOutputPath(bad), RangeError);
    assert.throws(() => paths.getDataFile(bad), RangeError);
    assert.equal(paths.getDataPath(), "data");
}
await assert.rejects(paths.loadPath(curveName, 1), RangeError);
assert.deepEqual(requests, []);
// Concurrent requests capture the prefix at lookup. Independent loaders retain
// their own geometry even when paths or the host resource map change.
const pending = Promise.all([paths.loadPath(curveName), paths.loadObj(objName)]);
paths.setDataPath("");
const [curve, mesh] = await pending;
assert.deepEqual(requests, [...assets.keys()]);
const samples = (await read("core-data-samples.csv")).trim().split("\n").map(s => s.split(",").map(Number));
assert.deepEqual([mesh.positions.length / 3, mesh.indices.length / 3, mesh.area], samples.shift());
assert.equal(samples.length, 13);
for (const [t, ...expected] of samples) {
    const {position} = curve.sample(t);
    expected.forEach((value, i) => assert.ok(Math.abs(position[i] - value) < 1e-12));
}
await assert.rejects(paths.loadObj(objName), /asset missing/);
assets.set("nontext", new Uint8Array(8));
await assert.rejects(paths.readText("nontext"), RangeError);
const isolated = await createDataPaths(module);
assert.equal(isolated.getDataPath(), "../data/");
assert.equal(isolated.getOutputPath(), "DEMO_OUTPUT/");
assert.equal(isolated.createOutputDirectory("test"), false);
await assert.rejects(isolated.readText(curveName), RangeError);
// ChVehicleDataPath: a prefix of its own, joined by plain concatenation.
assert.equal(isolated.getVehicleDataPath(), "../data/vehicle/");
assert.equal(isolated.getVehicleDataFile("hmmwv/a.json"), "../data/vehicle/hmmwv/a.json");
isolated.setVehicleDataPath("veh");
assert.equal(isolated.getVehicleDataFile("a.json"), "veha.json");
assert.equal(isolated.getDataPath(), "../data/");
assert.throws(() => isolated.setVehicleDataPath("a\0b"), RangeError);
assert.equal(isolated.getVehicleDataPath(), "veh");

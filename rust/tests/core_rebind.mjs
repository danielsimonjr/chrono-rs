import assert from "node:assert/strict";
import {readFile, writeFile} from "node:fs/promises";
import {createFunctionLibrary} from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const read = file => readFile(new URL(file, import.meta.url), "utf8");
const constructors = await createFunctionLibrary(module);
const defaults = (await read("core-rebind-defaults.csv")).trim().split("\n");
assert.equal(defaults.length, 36);
for (const [i, line] of defaults.entries()) {
    const [tag, time, value, derivative] = line.split(",");
    const copy = "copy." + tag;
    if (i % 4 === 0) {
        constructors.create(tag, tag);
        assert.equal(constructors.className(tag), tag);
        assert.equal(constructors.cast(tag, "ChFunction"), constructors.identity(tag));
        assert.equal(constructors.cast(tag, tag), constructors.identity(tag));
        constructors.load(copy, constructors.toJson(tag));
    }
    for (const key of [tag, copy]) {
        const sample = constructors.sample(key, +time);
        assert.equal(sample.length, 4);
        assert.ok(Math.abs(sample[0] - value) < 1e-12 && Math.abs(sample[1] - derivative) < 1e-12, line);
    }
}
constructors.registerClass("TestRamp", "ChFunctionRamp");
const id = constructors.create("test", "TestRamp");
assert.equal(constructors.registeredClass("TestRamp"), "ChFunctionRamp");
assert.equal(constructors.cast("test", "TestRamp"), id);
assert.throws(() => constructors.cast("test", "ChFunctionConst"), RangeError);
const tagged = (await read("core-owner.json")).replaceAll('"ChFunctionRamp"', '"TestRamp"');
constructors.load("tagged", tagged);
const custom = constructors.alias("custom", "tagged", [1]);
assert.equal(constructors.alias("leaf", "tagged", [0, 0]), custom);
assert.equal(constructors.cast("custom", "TestRamp"), custom);
assert.equal(constructors.unregisterClass("TestRamp"), true);
assert.throws(() => constructors.registeredClass("TestRamp"), RangeError);
assert.equal(constructors.cast("custom", "ChFunctionRamp"), custom);
assert.ok(!constructors.toJson("tagged").includes("TestRamp"));
assert.throws(() => constructors.load("retry", tagged), RangeError);
assert.equal(constructors.unregisterClass("TestRamp"), false);
assert.equal(constructors.className("test"), "ChFunctionRamp");
assert.equal(constructors.alias("same", "test"), id);
assert.equal(constructors.sample("test", .5)[0], .5);
assert.throws(() => constructors.create("new", "TestRamp"), RangeError);
assert.notEqual(constructors.alias("left", "ChFunctionOperator", [0]),
    constructors.alias("right", "ChFunctionOperator", [1]));
constructors.setConstant("left", 2);
constructors.compose("product", "MUL", "ChFunctionOperator", "same");
assert.equal(constructors.sample("product", 3)[0], 6);

const lib = await createFunctionLibrary(module);
const owner = await read("core-owner.json");
const client = await read("core-client.json");
const bindings = [[17, "sum"], [18, "ramp"]];
function bind(target, a, b) {
    target.load("owner", a);
    const sum = target.alias("sum", "owner", [0]);
    const ramp = target.alias("ramp", "owner", [1]);
    target.alias("constant", "sum", [1]);
    target.load("client", b, bindings);
    assert.equal(target.alias("edit", "client", [0, 1]), ramp);
    assert.equal(target.alias("again", "client", [1, 0]), sum);
    assert.equal(target.alias("nested", "again", [0]), ramp);
}
bind(lib, owner, client);
lib.load("flat", await read("core-flat.json"));
assert.equal(lib.toJson("flat"), lib.toJson("client"));
assert.notEqual(lib.alias("independent", "flat", [0, 1]), lib.identity("ramp"));
if (process.argv[3]) {
    for (const key of ["owner", "client", "flat"]) {
        const text = lib.toJson(key, key === "client" ? bindings : []);
        await writeFile(process.argv[3] + "/core-" + key + ".json", text);
    }
}
const names = ["owner", "client", "sum", "ramp", "constant", "flat"];
const rows = (await read("core-rebind.csv")).trim().split("\n");
assert.equal(rows.length, 15);
for (const [i, line] of rows.entries()) {
    const [phase, time, ...expect] = line.split(",").map(Number);
    assert.equal(phase, Math.floor(i / 5));
    assert.equal(expect.length, 12);
    if (i === 5) lib.setRamp("edit", -2, 1.5);
    if (i === 10) lib.setConstant("constant", -.125);
    for (const [j, name] of names.entries()) {
        const sample = lib.sample(name, time);
        for (let k = 0; k < 2; k++) assert.ok(Math.abs(sample[k] - expect[2*j + k]) < 1e-12, line);
    }
}
const next = await createFunctionLibrary(module);
bind(next, lib.toJson("owner"), lib.toJson("client", bindings));
assert.deepEqual(next.sample("client", .5), lib.sample("client", .5));
assert.equal(lib.load("root", lib.toJson("sum", bindings), bindings), lib.identity("sum"));
lib.load("local", owner.replaceAll("1000000003", "18"), bindings);
assert.notEqual(lib.alias("child", "local", [1]), lib.identity("ramp"));
const before = lib.toJson("client");
for (const invalid of [
    () => lib.registerClass("ChBody", "ChFunctionRamp"),
    () => lib.registerClass("Bad", "ChBody"),
    () => lib.create("bad", "ChFunction"),
    () => lib.create("bad\0name", "ChFunctionConst"),
    () => lib.alias("bad", "ramp", [0]),
    () => lib.alias("bad", "owner", ["1"]),
    () => lib.compose("bad", "invalid", "sum", "ramp"),
    () => lib.load("bad", owner.replace("MUL", "BAD")),
    () => lib.load("bad", owner.replace("1000000002", "1000000001")),
    () => lib.load("bad", client),
    () => lib.load("bad", client, [[17, "ramp"], [18, "sum"]]),
    () => lib.load("bad", client + "\0" + "17\0sum\0" + "18\0ramp"),
    () => lib.setRamp("ramp", 1, Infinity),
    () => lib.setRamp("ramp", 2),
    () => lib.setConstant("constant", NaN),
    () => lib.setConstant("ramp", 42),
    () => lib.toJson("client", [[17, "sum"], [17, "ramp"]]),
    () => lib.toJson("client", [[17, "sum"], [18, "again"]]),
    () => lib.toJson("client", [[1.5, "sum"]]),
    () => lib.toJson("client", [[0, "ramp"]]),
]) assert.throws(invalid, RangeError);
assert.equal(lib.toJson("client"), before);
assert.throws(() => lib.identity("bad"), RangeError);

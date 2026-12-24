// The exporter of FmuChronoComponentBase through Wasm (fmiExportDescription): the FMI 2 and
// FMI 3 probes of fmi-description.csv (the descriptions that fmu-forge writes) with the
// families, addDerivative and addDependencies, and the probes that the C++ refuses.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { fmiExportDescription } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("fmi-description.csv", import.meta.url), "utf8");
function split(line) {
    const out = [""];
    let quoted = false;
    for (let i = 0; i < line.length; i++) {
        const c = line[i];
        if (c === '"' && quoted && line[i + 1] === '"') { out[out.length - 1] += '"'; i++; }
        else if (c === '"') quoted = !quoted;
        else if (c === "," && !quoted) out.push("");
        else out[out.length - 1] += c;
    }
    return out;
}
const fixture = name => csv.trimEnd().split("\n").map(split).filter(r => r[0] === name).map(r => r.slice(1));
function probe(version) {
    const two = version === 2, auto = two ? "none" : "";
    const ops = [
        ["add", "mass", "real", 2.5, "kg", "mass", "parameter", "fixed", ""],
        ["add", "count", "integer", 3, "1", "count", "parameter", "fixed", ""],
        ["add", "flag", "boolean", true, "1", "flag", "input", "discrete", ""],
        ["add", "file", "string", 'a,b "q"', "1", "file, quoted", "parameter", "fixed", ""],
        ["family", "vec", "force", [1, 2, 3], "N", "", "force", "input", "continuous", auto],
        ["family", "quat", "q", [1, 0, 0, 0], "1", "", "rotation", "output", "continuous", "exact"],
        ["family", "csys", "frame", [4, 5, 6, 1, 0, 0, 0], "m", "", "frame", "output", "continuous", "exact"],
        ["family", "framemoving", "ref", [0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0], "m", "m/s", "reference", "input", "continuous", auto],
        ["add", "x", "real", 0.5, "m", "state", "local", "continuous", ""],
    ];
    if (two) ops.push(["add", "der(x)", "real", 0, "m/s", "rate", "local", "continuous", ""]);
    ops.push(["family", "vec", "v", [0, 0, 0], "m/s", "", "speed", "local", "continuous", auto]);
    if (two) ops.push(["family", "vec", "a", [0, 0, 0], "m/s2", "", "acceleration", "local", "continuous", auto]);
    ops.push(["add", "out", "real", 0, "N", "output", "output", "continuous", ""],
        ["add", "calc", "real", 7, "m", "calculated", "calculatedParameter", "fixed", ""]);
    if (two) ops.push(["derivative", "der(x)", "x", ["v"]], ["derivative", "a", "v", ["x", "force"]],
        ["dependencies", "out", ["mass", "q"]], ["dependencies", "out", ["x"]]);
    else ops.push(["dependencies", "out", ["mass", "ref"]], ["dependencies", "v", ["x"]]);
    ops.push(["dependencies", "calc", ["mass"]]);
    return ops;
}
const options = version => ({ version, modelIdentifier: "probe", token: "probe-guid", modelExchange: version === 2 });
for (const version of [2, 3]) {
    assert.deepEqual(await fmiExportDescription(module, options(version), probe(version)), fixture(`fmi${version}-probe`));
}
// Refused probes: a derivative of a coordinate system and an unknown dependency.
assert.deepEqual(fixture("fmi2-csys-derivative"), [["reject"]]);
await assert.rejects(() => fmiExportDescription(module, options(2), [...probe(2), ["derivative", "frame", "frame", []]]));
await assert.rejects(() => fmiExportDescription(module, options(2), [...probe(2), ["dependencies", "out", ["nothing"]]]));
// The compiled FMI 3 addDerivative refuses every declaration (fmi3-derivative).
const derivative = [["add", "x", "real", 0.5, "m", "", "local", "continuous", ""],
    ["add", "der(x)", "real", 0, "m/s", "", "local", "continuous", ""],
    ["dependencies", "x", []], ["dependencies", "der(x)", ["x"]], ["derivative", "der(x)", "x", ["x"]]];
assert.deepEqual(fixture("fmi3-derivative"), [["reject"]]);
await assert.rejects(() => fmiExportDescription(module, { ...options(3), modelExchange: false, compiledQuirks: true }, derivative));
assert.ok((await fmiExportDescription(module, { ...options(3), modelExchange: false }, derivative)).some(r => r[0] === "derivative"));
for (const bad of [[["add", "m", "real", NaN, "kg", "", "parameter", "fixed", ""]], [["bogus"]],
    [["family", "vec", "f", [1, 2], "N", "", "", "input", "continuous", ""]], [["add", "a\tb", "real", 1, "", "", "local", "continuous", ""]]]) {
    await assert.rejects(() => fmiExportDescription(module, options(2), bad));
}
console.log("fmi_export: FMI 2 and FMI 3 probes equal to fmu-forge");

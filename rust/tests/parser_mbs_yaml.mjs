// The typed description of the multibody YAML files through Wasm, against the members of
// the real ChParserMbsYAML (parser-mbs-yaml.csv, made by src/tests/rust/parser-mbs-yaml.sh).
// Tolerance, declared before the comparison: text and counts are equal; numbers are equal
// to 1e-15 absolute for values below one and 1e-15 relative above one.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { describeMbsYaml } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const root = path => new URL("../../" + path, import.meta.url);
const csv = await readFile(new URL("parser-mbs-yaml.csv", import.meta.url), "utf8");

const reference = new Map();
for (const line of csv.trimEnd().split("\n")) {
    const [file, path, ...rest] = line.split(",");
    if (!reference.has(file)) reference.set(file, new Map());
    reference.get(file).set(path, rest.join(","));
}

const number = text => {
    const special = /^([+-]?)(inf|infinity|nan)$/i.exec(text);
    if (special) return special[2].toLowerCase() === "nan" ? NaN : special[1] === "-" ? -Infinity : Infinity;
    return /^[+-]?(\d+\.?\d*|\.\d+)(e[+-]?\d+)?$/i.test(text) ? Number(text) : null;
};
const same = (a, b) => {
    const x = number(a), y = number(b);
    if (x === null || y === null) return a === b;
    if (Number.isNaN(x) || Number.isNaN(y)) return Number.isNaN(x) && Number.isNaN(y);
    return x === y || Math.abs(x - y) <= 1e-15 * Math.max(Math.abs(x), Math.abs(y), 1);
};

const basename = label => label.slice(label.lastIndexOf("/") + 1);
const folder = label => label.slice(0, label.lastIndexOf("/"));
const kindOf = label => basename(label).includes("solver") ? "solver"
    : basename(label).includes("model") ? "model" : "wrapper";
const group = path => /^sim\.(contact_method|solver\.|integrator\.)/.test(path) ? "solver"
    : /^(sim\.|vis_type|visual\.|output\.)/.test(path) ? "sim" : "model";

const texts = new Map();
for (const label of reference.keys()) texts.set(label, await readFile(root(label), "utf8"));
const siblings = label => Object.fromEntries([...texts]
    .filter(([other]) => folder(other) === folder(label) && other !== label)
    .map(([other, text]) => [basename(other), text]));
const describe = label => describeMbsYaml(source, kindOf(label), label, texts.get(label),
    kindOf(label) === "wrapper" ? siblings(label) : {}, "<ref>");

let compared = 0;
for (const [label, theirs] of reference) {
    const kind = kindOf(label);
    if (theirs.size === 1 && theirs.has("error")) {
        await assert.rejects(describe(label), `${label}: the original parser rejects the file`);
        continue;
    }
    const { rows } = await describe(label);
    const keep = path => ({ sim: kind === "wrapper", solver: kind !== "model", model: kind !== "solver" })[group(path)];
    const ours = new Map([...rows].filter(([path]) => keep(path)));
    // The reference library has no HDF5 writer: the original reader then drops an HDF5
    // request. The description keeps the request of the file, so apply the same rule.
    if (ours.get("output.format") === "HDF5") {
        ours.set("output.format", "NONE");
        ours.set("output.mode", "FRAMES");
        ours.set("output.fps", "100");
    }
    const missing = [...theirs.keys()].filter(path => !ours.has(path)).slice(0, 8);
    const extra = [...ours.keys()].filter(path => !theirs.has(path)).slice(0, 8);
    assert.deepEqual([missing, extra], [[], []], `${label}: rows only in the original, rows only here`);
    for (const [path, value] of theirs) {
        assert.ok(same(ours.get(path), value), `${label}: ${path}: here ${ours.get(path)} against ${value}`);
        compared++;
    }
}
assert.ok(compared > 3000, `compared ${compared} values`);

// Keys that the original never reads are reported, not rejected.
const beams = await describe("data/yaml/fea/model_beams.yaml");
assert.ok(beams.ignored.some(path => path.endsWith("model.FEA_beams")), String(beams.ignored));
const model = await describe("rust/tests/parser-mbs-model.yaml");
assert.ok(model.notes.some(note => note.includes("repeated body name")), String(model.notes));

// A malformed document, a missing key and an unknown kind are refused.
await assert.rejects(describeMbsYaml(source, "model", "m.yaml", "chrono-version: 11.0\nmodel: [\n"));
await assert.rejects(describeMbsYaml(source, "solver", "s.yaml", "chrono-version: 11.0\n"), /contact_method/);
await assert.rejects(describeMbsYaml(source, "unknown", "s.yaml", "chrono-version: 11.0\n"));

console.log(`parser_mbs_yaml: ${reference.size} files, ${compared} values`);

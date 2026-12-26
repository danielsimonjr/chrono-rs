// The typed description of the multibody, vehicle and wheel rig YAML files through Wasm,
// against the members of the real parsers (parser-mbs-yaml.csv, made by
// src/tests/rust/parser-mbs-yaml.sh).
// Tolerance, declared before the comparison: text and counts are equal; numbers are equal
// to 1e-15 absolute for values below one and 1e-15 relative above one.
import assert from "node:assert/strict";
import { readFile, readdir } from "node:fs/promises";
import { normalize } from "node:path";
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
// Cylinder rotations come from ChMatrix33::GetQuaternion without trigonometry: bit-equal.
const same = (path, a, b) => {
    const x = number(a), y = number(b);
    if (x === null || y === null) return a === b;
    if (Number.isNaN(x) || Number.isNaN(y)) return Number.isNaN(x) && Number.isNaN(y);
    if (path.includes("_cylinders.") && path.includes(".rot.")) return x === y;
    return x === y || Math.abs(x - y) <= 1e-15 * Math.max(Math.abs(x), Math.abs(y), 1);
};

const basename = label => label.slice(label.lastIndexOf("/") + 1);
const folder = label => label.slice(0, label.lastIndexOf("/"));
const kindOf = label => {
    const name = basename(label);
    if (name.startsWith("fsi_")) return "fsi";
    if (name === "vehicle.yaml" || name.startsWith("parser-vehicle-sim")) return "vehicle";
    if (/wheel_rig|wheel_suspension_rig|^parser-rig-sim/.test(name)) return "wheelrig";
    return name.includes("solver") ? "solver" : name.includes("model") ? "model" : "wrapper";
};
const group = path => /^sim\.(contact_method|solver\.|integrator\.)/.test(path) ? "solver"
    : /^(sim\.|vis_type|visual\.|output\.)/.test(path) ? "sim" : "model";

// The caller reads the files: every YAML file of the folder by its name, and every JSON file
// that a data_path of the folder resolves, by the full name that the original builds.
const catalogOf = async label => {
    const dir = folder(label);
    const names = (await readdir(root(dir))).filter(n => n.endsWith(".yaml") && n !== basename(label));
    const catalog = {};
    const jsons = [];
    for (const name of names) {
        const text = await readFile(root(`${dir}/${name}`), "utf8");
        catalog[name] = text;
        const relative = /data_path:\s*\n\s*type:\s*RELATIVE\s*\n\s*root:\s*"([^"]*)"/.exec(text);
        const absolute = /data_path:/.test(text) && !relative;
        for (const [, json] of text.matchAll(/_json:\s*"([^"]+)"/g)) {
            jsons.push(absolute ? json : relative ? `${dir}/${relative[1]}/${json}` : json);
        }
    }
    for (const json of jsons) {
        try {
            catalog[json] = await readFile(root(normalize(json).replaceAll("\\", "/")), "utf8");
        } catch {
            // A name that is not a file stays out of the catalog: the original refuses it too.
        }
    }
    return catalog;
};

const texts = new Map();
for (const label of reference.keys()) texts.set(label, await readFile(root(label), "utf8"));
const describe = async label => {
    const kind = kindOf(label);
    const catalog = ["wrapper", "vehicle", "wheelrig", "fsi"].includes(kind) ? await catalogOf(label) : {};
    // The fluid files of an FSI wrapper are read as the compiled ChParserSphYAML reads them.
    return describeMbsYaml(source, kind, label, texts.get(label), catalog,
        ["vehicle", "wheelrig", "fsi"].includes(kind) ? folder(label) : "<ref>", 
        // The reference build has no CRM terrain; rig_crm_yaml.mjs replays the parser built with it.
        { compiledQuirks: kind === "fsi", crm: kind !== "wheelrig" });
};

let compared = 0;
for (const [label, theirs] of reference) {
    const kind = kindOf(label);
    if (theirs.size === 1 && theirs.has("error")) {
        await assert.rejects(describe(label), `${label}: the original parser rejects the file`);
        continue;
    }
    const { rows } = await describe(label);
    const keep = path => {
        const g = group(path);
        if (g === "sim") return kind !== "model" && kind !== "solver";
        if (g === "solver") return kind !== "model";
        return kind !== "solver" && (!["vehicle", "wheelrig"].includes(kind) ||
            path.startsWith("vehicle.") || path.startsWith("rig."));
    };
    const ours = new Map([...rows].filter(([path]) => keep(path)));
    // The reference library has no HDF5 writer: the original reader then drops an HDF5
    // request. The description keeps the request of the file, so apply the same rule.
    for (const prefix of ["", "fsi."]) {
        if (ours.get(`${prefix}output.format`) === "HDF5") {
            ours.set(`${prefix}output.format`, "NONE");
            ours.set(`${prefix}output.mode`, "FRAMES");
            ours.set(`${prefix}output.fps`, "100");
        }
    }
    const missing = [...theirs.keys()].filter(path => !ours.has(path)).slice(0, 8);
    const extra = [...ours.keys()].filter(path => !theirs.has(path)).slice(0, 8);
    assert.deepEqual([missing, extra], [[], []], `${label}: rows only in the original, rows only here`);
    for (const [path, value] of theirs) {
        assert.ok(same(path, ours.get(path), value), `${label}: ${path}: here ${ours.get(path)} against ${value}`);
        compared++;
    }
}
assert.ok(compared > 3000, `compared ${compared} values`);

// Keys that the original never reads are reported, not rejected.
const beams = await describe("data/yaml/fea/model_beams.yaml");
assert.ok(beams.ignored.some(path => path.endsWith("model.FEA_beams")), String(beams.ignored));
const model = await describe("rust/tests/parser-mbs-model.yaml");
assert.ok(model.notes.some(note => note.includes("repeated body name")), String(model.notes));

// yaml-cpp reads a number with `>> std::noskipws` and then allows trailing white space (convert.h:148, :162): a
// quoted scalar with trailing spaces is the same number, one with leading spaces is refused.
{
    const label = "data/yaml/mbs/solver_nonstiff.yaml";
    const text = await readFile(root(label), "utf8");
    const plain = (await describeMbsYaml(source, "solver", label, text)).rows;
    const spaced = text.replace("time_step: 1e-4", "time_step: '1e-4  '").replace("max_iterations: 100", "max_iterations: \"100 \"");
    assert.notEqual(spaced, text);
    assert.deepEqual([...(await describeMbsYaml(source, "solver", label, spaced)).rows], [...plain]);
    for (const bad of ["time_step: ' 1e-4'", "time_step: '1e-4 x'"]) {
        await assert.rejects(describeMbsYaml(source, "solver", label, text.replace("time_step: 1e-4", bad)), bad);
    }
    await assert.rejects(describeMbsYaml(source, "solver", label, text.replace("max_iterations: 100", "max_iterations: ' 100'")));
}

// A malformed document, a missing key and an unknown kind are refused.
await assert.rejects(describeMbsYaml(source, "model", "m.yaml", "chrono-version: 11.0\nmodel: [\n"));
await assert.rejects(describeMbsYaml(source, "solver", "s.yaml", "chrono-version: 11.0\n"), /contact_method/);
await assert.rejects(describeMbsYaml(source, "unknown", "s.yaml", "chrono-version: 11.0\n"));
// ReadYamlFileType: each kind of wrapper takes the files of its own type only.
const types = { wrapper: "MBS", vehicle: "VEHICLE", wheelrig: "WHEEL_RIG", fsi: "FSI" };
for (const [kind, own] of Object.entries(types)) for (const type of Object.values(types)) {
    const refused = new RegExp(`the file is not of type ${own}`);
    const call = () => describeMbsYaml(source, kind, "f.yaml", `chrono-version: 11.0\ntype: ${type}\n`);
    await assert.rejects(call, e => refused.test(e.message) === (type !== own));
}

console.log(`parser_mbs_yaml: ${reference.size} files, ${compared} values`);

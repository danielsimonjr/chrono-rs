// The CRM terrain of a WHEEL_RIG file (LoadTerrainSPH, read by WheelRigDescription::load_with) through Wasm (describeMbsYaml)
// against the compiled ChParserWheelRigYAML (rig-crm-yaml.csv, made by src/tests/rust/rig-crm-yaml.sh with stand-in headers
// of Chrono::FSI). The cases and the tolerance of rig_crm_yaml.rs.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createWheelRigYamlParser, describeMbsYaml } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
// The last instance that the module made: it holds the data of the last call.
const { instantiate } = WebAssembly;
let last;
WebAssembly.instantiate = async (...args) => (last = await instantiate(...args));
const text = name => readFile(new URL(name, import.meta.url), "utf8");
const scenes = Object.fromEntries((await text("rig-crm-scenes.txt")).split(/^=== /m).slice(1).map(s => {
    const end = s.indexOf("\n");
    return [s.slice(0, end), s.slice(end + 1)];
}));
const TOLERANCE = Number(/const TOLERANCE: f64 = (\S+);/.exec(await text("rig_crm_yaml.rs"))[1]);
assert.ok(TOLERANCE > 0);
const reference = new Map();
for (const line of (await text("rig-crm-yaml.csv")).trimEnd().split("\n")) {
    const [file, path, ...value] = line.split(",");
    if (!reference.has(file)) reference.set(file, []);
    reference.get(file).push([path, value.join(",")]);
}

// The files that a rig file names, directly or through its rig and terrain files, by the names in the documents.
async function filesOf(folder, body) {
    const files = {}, open = [body];
    while (open.length > 0) {
        for (const [, name] of open.pop().matchAll(/^\s*(?:rig|terrain|model|solver|wheel_json|tire_json|suspension_json): "([^"]+)"/gm)) {
            if (name in files) continue;
            const json = name.endsWith(".json");
            const found = folder === "scenes" ? scenes[name]
                : await text(json ? `../../data/${name}` : `../../${folder}/${name}`);
            if (found === undefined) continue;
            files[json ? `${folder}/../../../${name}` : name] = found;
            if (!json) open.push(found);
        }
    }
    return files;
}
async function load(file, options, change = s => s) {
    const at = file.lastIndexOf("/"), folder = file.slice(0, at), name = file.slice(at + 1);
    const body = folder === "scenes" ? scenes[name] : await text(`../../${file}`);
    const files = Object.fromEntries(Object.entries(await filesOf(folder, body)).map(([n, s]) => [n, change(s)]));
    return describeMbsYaml(source, "wheelrig", file, body, files, folder, options);
}
async function refused(file, options, theirs) {
    await assert.rejects(load(file, options), e => theirs === "assertion" ||
        e.message.toLowerCase().includes(theirs.toLowerCase()), `${file}: ${theirs}`);
}

let compared = 0, errors = 0, notes = 0;
for (const [file, rows] of reference) {
    const theirs = rows.filter(r => r[0] !== "without_crm");
    for (const [, why] of rows.filter(r => r[0] === "without_crm")) {
        await refused(file, { crm: false }, why);
        errors += 1;
    }
    if (theirs[0][0] === "error") {
        await refused(file, { compiledQuirks: true }, theirs[0][1]);
        errors += 1;
        continue;
    }
    const all = (await load(file, { compiledQuirks: true })).rows;
    const ours = new Map([...all].filter(([p]) => p === "rig.terrain" || /^rig\.(patch|crm)\./.test(p)));
    assert.equal(ours.size, theirs.length, file);
    for (const [path, want] of theirs) {
        const got = ours.get(path), [a, b] = [got, want].map(Number);
        assert.ok(got !== undefined && (Number.isFinite(b) ? Math.abs(a - b) <= TOLERANCE * Math.abs(b) : got === want),
            `${file} ${path}: ${got} against ${want}`);
        compared += 1;
        notes += path.startsWith("rig.crm.note.");
    }
}
assert.deepEqual([errors, notes], [12, 4]);
assert.ok(compared > 300);

// The documented defaults: boundary markers are shown, with the map JET. The walls: every side but the top.
const bare = (await load("scenes/rig_bare.yaml", {})).rows;
assert.deepEqual(["sph_visual.bndry_bce_markers", "sph_visual.color_map", "sides"].map(k => bare.get(`rig.crm.${k}`)), ["1", "JET", "65519.0"]);
assert.equal((await load("scenes/rig_walls.yaml", {})).rows.get("rig.crm.sides"), "38.0");
assert.equal((await load("scenes/rig_full.yaml", {})).rows.get("rig.crm.sph_visual.color_map"), "BROWN");
await load("data/yaml/vehicle/wheel_rig/wheel_rig_crm.yaml", {});

// Refused files. An instance keeps its memory below 96 MiB with the largest text.
for (const [from, to] of [
    ["[2, 1, 0.25]", "[2, 1]"], ["[2, 1, 0.25]", "[2, .nan, 0.25]"], ["[2, 1, 0.25]", "[2, 0, 0.25]"], ["[2, 1, 0.25]", "[2, 1, 1e999]"],
    ["physics_problem: CRM", "physics_problem: SAND"], ["geometry_type", "geometry"],
    ["initial_spacing: 0.04", "initial_spacing: -1"], ["type: SPH", "type: MUD"], ["model:\n", "model: [\n"],
]) await assert.rejects(load("scenes/rig_bare.yaml", {}, s => s.replaceAll(from, to)), to);
const padded = size => s => s.includes("physics_problem") ? `${s}\n#${"x".repeat(size - s.length - 2)}` : s;
await load("scenes/rig_bare.yaml", {}, padded(2 ** 20));
const memory = last.exports.memory.buffer.byteLength;
await assert.rejects(load("scenes/rig_bare.yaml", {}, padded(2 ** 20 + 1)));
assert.ok(memory < 96 * 2 ** 20, `${memory}`);
for (const options of [{ crm: 1 }, { crm: false, compiledQuirks: true }]) await assert.rejects(load("scenes/rig_bare.yaml", options));

// The stock Polaris patch exceeds the Wasm marker capacity. Construction must leave the parser empty.
{
    const folder = "data/yaml/vehicle/wheel_rig";
    const body = await text(`../../${folder}/wheel_rig_crm.yaml`), files = await filesOf(folder, body);
    const tire = JSON.parse(files[Object.keys(files).find(n => /Tire\.json$/.test(n))].replace(/^\s*\/\/.*$/gm, ""));
    if (tire["Contact Mesh"] ?? tire["Mesh Filename"]) {
        const mesh = tire["Contact Mesh"]?.["Mesh Filename"] ?? tire["Mesh Filename"];
        files[mesh] = await text(`../../data/vehicle/${mesh}`);
    }
    const parser = await createWheelRigYamlParser(source, body, files, folder);
    assert.throws(() => parser.createRig(), /cannot build CRM rig .*requires a rigid mesh tire and a supported SPH patch/);
    assert.equal(parser.info().hasRig, false);
}
console.log(`rig_crm_yaml: ${compared} members and ${errors} refusals match, memory ${memory} bytes`);

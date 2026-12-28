// The typed description of the SPH and TDPF fluid YAML files through Wasm, against the
// members of the real ChParserSphYAML and ChParserTdpfYAML (parser-fluid-yaml.csv, made by
// src/tests/rust/parser-fluid-yaml.sh). The same files and modes as parser_fluid_yaml.rs.
// Tolerance, declared before the comparison: text, flags and counts are equal; numbers are
// equal to 1e-15 relative (absolute below one).
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createHeave, createHeaveFromYaml, describeMbsYaml, readBemioHeaveModel } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const root = path => new URL("../../" + path, import.meta.url);
const csv = await readFile(new URL("parser-fluid-yaml.csv", import.meta.url), "utf8");
const list = await readFile(new URL("parser-fluid-yaml.list", import.meta.url), "utf8");
const TOLERANCE = 1e-15;

const reference = new Map();
for (const line of csv.trimEnd().split("\n")) {
    const [file, path, ...rest] = line.split(",");
    if (!reference.has(file)) reference.set(file, []);
    reference.get(file).push([path, rest.join(",")]);
}

const cases = [
    ...["baffle_flow/sph", "cylinder_drop/sph", "dam_break/sph", "flexible_cable/sph_cfd", "flexible_cable/sph_crm",
        "flexible_cable_shaking_tank/sph", "sphere_drop/sph"].map(f => ["sph", "ok", `data/yaml/fsi/${f}.yaml`]),
    ["sph", "ok", "data/yaml/fsi/wave_tank/sph.yaml"],
    ["tdpf", "ok", "data/yaml/fsi/sphere_decay/tdpf.yaml"],
    ["tdpf", "ok", "data/yaml/fsi/sphere_regular_waves/tdpf.yaml"],
    ...list.trim().split("\n").map(l => l.split(/\s+/)).map(([k, m, n]) => [k, m, `rust/tests/${n}`]),
];
assert.equal(cases.length, reference.size);

const number = text => {
    const special = /^([+-]?)(inf|infinity|nan)$/i.exec(text);
    if (special) return special[2].toLowerCase() === "nan" ? NaN : special[1] === "-" ? -Infinity : Infinity;
    return /^[+-]?(\d+\.?\d*|\.\d+)(e[+-]?\d+)?$/i.test(text) ? Number(text) : null;
};
const error = (a, b) => {
    if (a === b) return 0;
    const x = number(a), y = number(b);
    if (x === null || y === null) return Infinity;
    if (Number.isNaN(x) && Number.isNaN(y) || x === y) return 0;
    return Math.abs(x - y) / Math.max(Math.abs(x), Math.abs(y), 1);
};

const describe = async (kind, label, compiledQuirks) => {
    const text = await readFile(root(label), "utf8");
    const dir = label.slice(0, label.lastIndexOf("/"));
    const catalog = {};
    for (const key of ["model", "solver"]) {
        const name = new RegExp(`^${key}:\\s*"?([^"\\s]+)"?`, "m").exec(text)?.[1];
        if (name) {
            try {
                catalog[name] = await readFile(root(`${dir}/${name}`), "utf8");
            } catch {
                // A missing file is the reader's error.
            }
        }
    }
    const { rows } = await describeMbsYaml(source, kind, label, text, catalog, dir, { compiledQuirks });
    // The reference build has no HDF5: ChOutput::Settings turns an HDF5 output into NONE and
    // skips mode and fps.
    const out = [...rows];
    if (out.some(([p, v]) => p.endsWith(".output.format") && v === "HDF5"))
        for (const row of out) {
            if (row[0].endsWith(".output.format")) row[1] = "NONE";
            if (row[0].endsWith(".output.mode")) row[1] = "FRAMES";
            if (row[0].endsWith(".output.fps")) row[1] = "100";
        }
    return out;
};
const attempt = (kind, label, quirks) => describe(kind, label, quirks).then(r => ({ rows: r }), e => ({ error: e }));

const compare = (rows, expected) => {
    if (rows.length !== expected.length) return { message: `${rows.length} rows, expected ${expected.length}` };
    let worst = 0;
    for (let i = 0; i < rows.length; i++) {
        const [path, value] = rows[i], [refPath, refValue] = expected[i];
        if (path !== refPath) return { message: `path ${path}, expected ${refPath}` };
        const e = error(value, refValue);
        if (!(e <= TOLERANCE)) return { message: `${path} = ${value}, expected ${refValue}` };
        worst = Math.max(worst, e);
    }
    return { worst };
};

// The compiled rows with the documented defaults of two plugin settings, see `documented` of the native test.
const documented = async (label, rows) => {
    const text = await readFile(root(label), "utf8");
    return rows.map(([path, value]) => {
        for (const [name, key, other] of [["bndry_bce_markers", "bndry_bce_markers:", "1"], ["color_map", " map:", "JET"]])
            if (path === `sph.sph_visual.${name}` && !text.includes(key)) {
                assert.notEqual(value, other, `${label}: no quirk`);
                return [path, other];
            }
        return [path, value];
    });
};

let worst = 0, values = 0;
for (const [kind, mode, label] of cases) {
    const expected = reference.get(label);
    const rejected = expected.length === 1 && expected[0][0] === "error";
    assert.equal(rejected, mode === "error", `${label}: mode ${mode}`);
    const quirks = await attempt(kind, label, true), strict = await attempt(kind, label, false);
    if (rejected) {
        assert.ok(quirks.error && strict.error, `${label} must be rejected`);
        continue;
    }
    assert.ok(quirks.rows, `${label}: ${quirks.error}`);
    const result = compare(quirks.rows, expected);
    assert.ok(result.worst !== undefined, `${label}: ${result.message}`);
    worst = Math.max(worst, result.worst);
    values += quirks.rows.length;
    if (mode === "ok") assert.deepEqual(strict.rows, await documented(label, quirks.rows), `${label}: the strict reading differs`);
    else assert.ok(strict.error || compare(strict.rows, expected).message, `${label}: no quirk`);
}
assert.ok(values > 1500);

// Rejections and limits: an unknown key, the largest profile and one point more.
const sim = "chrono-version: 11.0\ntype: SPH\nmodel: m.yaml\nsolver: s.yaml\n";
const tank = n => `chrono-version: 11.0\nmodel:\n  physics_problem: CFD\n  geometry_type: CARTESIAN\n  wave_tank:\n` +
    `    type: PISTON\n    tank_dimensions: [1, 1, 1]\n    water_depth: 0.5\n` +
    `    profile: [${Array.from({ length: n }, (_, i) => `[${i}, 0]`).join(", ")}]\n` +
    `    actuation_function:\n      type: CONSTANT\n      value: 0\n`;
const solver = "chrono-version: 11.0\nkernel:\n  initial_spacing: 0.02\n";
const shifting = async (block, compiledQuirks = false) => {
    const files = { "m.yaml": tank(2), "s.yaml": solver + block };
    const { rows } = await describeMbsYaml(source, "sph", "x/sim.yaml", sim, files, "x", { compiledQuirks });
    return rows.get("sph.sph.shifting_method");
};
assert.equal(await shifting(""), "XSPH");
for (const name of ["none", "PPST", "Xsph", "PPST_XSPH", "Diffusion", "diffusion_xsph"])
    assert.equal(await shifting(`particle_shifting:\n  shifting_method: ${name}\n`), name.toUpperCase());
const typo = await readFile(new URL("parser-fluid-sph-shifting-invalid.yaml", import.meta.url), "utf8");
for (const name of ["DIFUSSION", "typo"])
    await assert.rejects(shifting(typo.replace("DIFUSSION", name)),
        new RegExp(`particle_shifting[.]shifting_method.*unknown value '${name}'; valid values: NONE, PPST, XSPH, PPST_XSPH, DIFFUSION, DIFFUSION_XSPH`));
assert.equal(await shifting(typo, true), "XSPH");
const big = await describeMbsYaml(source, "sph", "x/sim.yaml", sim, { "m.yaml": tank(10000), "s.yaml": solver }, "x");
assert.equal(big.rows.get("sph.wavetank.profile.n"), "10000.0");
await assert.rejects(describeMbsYaml(source, "sph", "x/sim.yaml", sim, { "m.yaml": tank(10001), "s.yaml": solver }, "x"),
    /more than 10000/);
await assert.rejects(describeMbsYaml(source, "sph", "x/sim.yaml", sim + "extra: 1\n", { "m.yaml": tank(2), "s.yaml": solver }, "x"),
    /unknown key/);
// GetSphVisualizationSettings without a visualization block (sph_visual): the documented and the compiled defaults.
for (const [compiledQuirks, markers, map] of [[false, "1", "JET"], [true, "0", "FAST"]]) {
    const { rows } = await describeMbsYaml(source, "sph", "x/sim.yaml", sim, { "m.yaml": tank(2), "s.yaml": solver }, "x", { compiledQuirks });
    assert.equal(rows.get("sph.sph_visual.bndry_bce_markers"), markers);
    assert.equal(rows.get("sph.sph_visual.color_map"), map);
}
const loose = await describeMbsYaml(source, "sph", "x/sim.yaml", sim + "extra: 1\n", { "m.yaml": tank(2), "s.yaml": solver },
    "x", { compiledQuirks: true });
assert.deepEqual(loose.ignored, ["x/sim.yaml.extra"]);
await assert.rejects(describeMbsYaml(source, "model", "m", "a", {}, ".", { compiledQuirks: true }));
// At most 10,000 reference points: over 90,000 fit in 1 MiB, and 130,000 took 80 MiB of Wasm memory in one call.
const tdpfSim = "chrono-version: 11.0\ntype: TDPF\nmodel: m.yaml\nsolver: s.yaml\n";
const points = n => `chrono-version: 11.0\nmodel:\n  h5_file: a.h5\n  h5_reference_points: [${Array(n).fill("[0, 0, 1]").join(", ")}]\n`;
const tdpfSolver = "chrono-version: 11.0\n";
const most = await describeMbsYaml(source, "tdpf", "x/sim.yaml", tdpfSim, { "m.yaml": points(10000), "s.yaml": tdpfSolver }, "x");
assert.equal(most.rows.get("tdpf.h5_reference_points.n"), "10000.0");
for (const n of [10001, 90000])
    await assert.rejects(describeMbsYaml(source, "tdpf", "x/sim.yaml", tdpfSim, { "m.yaml": points(n), "s.yaml": tdpfSolver }, "x"),
        /more than 10000/);
console.log(`parser-fluid-yaml: ${values} values, largest relative error ${worst}`);

// The heave model of a TDPF wrapper, against the same model built by hand from the HDF5 file, with
// the buoyancy and the hydrostatic stiffness scaled from the 9.81 m/s² of the file to the FSI gravity.
{
    const dir = "data/yaml/fsi/sphere_regular_waves";
    const names = ["mbs.yaml", "mbs_model.yaml", "mbs_solver.yaml", "tdpf.yaml", "tdpf_model.yaml", "tdpf_solver.yaml"];
    const catalog = {};
    for (const name of names) catalog[name] = await readFile(root(`${dir}/${name}`), "utf8");
    const wrapper = await readFile(root(`${dir}/fsi_sphere_regular_waves.yaml`), "utf8");
    const built = await createHeaveFromYaml(source, wrapper, catalog, dir);
    assert.equal(built.timeStep, 0.01);
    const file = await readBemioHeaveModel(source, new Uint8Array(await readFile(root("data/fsi-tdpf/sphere_5.0/sphere.h5"))));
    const scaled = g => ({ ...file, buoyancy: file.buoyancy * (g / 9.81), stiffness: file.stiffness * (g / 9.81) });
    const byHand = await createHeave(source, {
        mass: 261800, gravity: -9.8, position: -1, velocity: 0, damping: 0, amplitude: 1.5, period: 5, phase: 0,
        model: scaled(9.8),
    });
    for (let i = 0; i < 300; i++) assert.deepEqual(built.step(built.timeStep), byHand.step(0.01));
    assert.notEqual(built.state().position, -1);
    // A sphere of the displaced mass at the reference height in still water stays at rest at any gravity.
    const neutral = await createHeaveFromYaml(source, wrapper.replace("gravity: [0, 0, -9.8]", "gravity: [0, 0, -4.905]"), {
        ...catalog,
        "mbs_model.yaml": catalog["mbs_model.yaml"].replace("location: [0, 0, -1.0]", "location: [0, 0, -2.0]")
            .replace("mass: 261800", "mass: 261724"),
        "tdpf_model.yaml": catalog["tdpf_model.yaml"].replace("height: 3.0", "height: 0.0"),
    }, dir);
    for (let i = 0; i < 200; i++) neutral.step(neutral.timeStep);
    assert.ok(Math.abs(neutral.state().position + 2) < 1e-9, `${neutral.state().position}`);
    await assert.rejects(createHeaveFromYaml(source, wrapper.replace("gravity: [0, 0, -9.8]", "gravity: [0, 0, 9.8]"),
        catalog, dir), /downward/);
    const bad = { ...catalog, "tdpf_model.yaml": catalog["tdpf_model.yaml"].replace("sphere_5.0", "sphere_0.12") };
    await assert.rejects(createHeaveFromYaml(source, wrapper, bad, dir), /sphere_5\.0/);
}

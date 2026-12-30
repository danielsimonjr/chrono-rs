// The wheel test rig of a YAML file through Wasm (createWheelRigYamlParser) against the real ChParserWheelRigYAML of
// src/tests/rust/wheel-rig-yaml.sh: the cases and tolerances of wheel_rig_yaml.rs.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createWheelRigYamlParser } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const text = name => readFile(new URL(name, import.meta.url), "utf8");
const sections = all => Object.fromEntries(all.split(/^=== /m).slice(1).map(s => {
    const end = s.indexOf("\n");
    return [s.slice(0, end), s.slice(end + 1)];
}));
const scenes = sections(await text("wheel-rig-yaml-scenes.txt")), texts = sections(await text("wheel-rig-yaml.txt"));
const table = (await text("wheel-rig-yaml.csv")).trim().split("\n").map(l => l.split(",").map(Number));
const rows = (kind, k) => table.filter(r => r[0] === kind && r[1] === k);

// The tolerances stand once, in the native test.
const native = await text("wheel_rig_yaml.rs");
const block = /const TOLERANCES[^=]*= \[\n([^]*?)\n\];/.exec(native)[1].replace(/\/\/.*$/gm, "");
const TOLERANCES = JSON.parse(`[${block.trim().replace(/,\s*(?=\]|$)/g, "")}]`);
assert.ok(TOLERANCES.length === 4 && TOLERANCES.every(t => t.length === 7));

// The files of data/ that the scenes name, and the mesh by the name in the tire file.
const data = name => text(`../../data/${name}`);
const files = {};
for (const [name, body] of Object.entries(scenes)) if (!/^\d/.test(name)) files[name] = body;
for (const name of ["wheel/HMMWV_Wheel", "tire/HMMWV_TMeasyTire", "tire/HMMWV_RigidMeshTire_Coarse",
    "suspension/HMMWV_DoubleWishboneFront"]) files[`vehicle/hmmwv/${name}.json`] = await data(`vehicle/hmmwv/${name}.json`);
const mesh = JSON.parse(files["vehicle/hmmwv/tire/HMMWV_RigidMeshTire_Coarse.json"])["Contact Mesh"]["Mesh Filename"];
files[mesh] = await data(`vehicle/${mesh}`);
const suspension = await data("vehicle/generic/suspension/MultiLink.json");
const wheel = files["vehicle/hmmwv/wheel/HMMWV_Wheel.json"], tire = files["vehicle/hmmwv/tire/HMMWV_TMeasyTire.json"];

const QUIRKS = { compiledQuirks: true };
const open = (scene, extra = {}) => createWheelRigYamlParser(source, scenes[`${scene}.yaml`], { ...files, ...extra }, "", QUIRKS);
const STEPS = [[60, 4], [60, 4], [60, 6], [60, 4], [10, 5], [1, 1], [1, 1], [1, 1], [10, 5]];
const NAMES = ["measuring", "long_slip", "slip_angle", "camber_angle", "steering_angle", "steering_actuator", "wheel_force_x",
    "wheel_force_y", "wheel_force_z", "wheel_moment_x", "wheel_moment_y", "wheel_moment_z", "drawbar_pull", "drive_torque",
    "wheel_angular_speed", "carrier_speed", "carrier_position", "hub_position_x", "hub_position_y", "hub_position_z", "sinkage",
    "suspension_travel"];
const group = name => name === "measuring" ? 0 : /slip|camber|steering_angle/.test(name) ? 1 : /force|drawbar/.test(name) ? 2
    : /moment|torque/.test(name) ? 3 : /speed/.test(name) ? 4 : 5;

async function start(k) {
    const p = await open(k === 8 ? 5 : k);
    p.setOutputDir("OUT");
    assert.equal(p.writeOutput(0, 0), false);
    assert.equal(p.info().hasRig, false);
    if (k === 8) {
        p.registerWheelAssembly("nobody", () => null);
        p.registerWheelAssembly("nobody", () => ({ wheel, tire }));
    }
    if (k !== 5) p.registerWheelAssembly("json_files", a => {
        assert.deepEqual(a, { wheel: "hmmwv/wheel/HMMWV_Wheel.json", tire: "hmmwv/tire/HMMWV_TMeasyTire.json",
            suspension: "generic/suspension/MultiLink.json" });
        return { wheel, tire, suspension };
    });
    p.createRig();
    return p;
}

function sameText(name, here, there, tolerance) {
    let worst = 0;
    const a = here.trimEnd().split("\n"), b = there.trimEnd().split("\n");
    assert.equal(a.length, b.length, `${name}: count of lines`);
    a.forEach((line, n) => {
        if (line === b[n]) return;
        const x = line.split(" "), y = b[n].split(" ");
        assert.equal(x.length, y.length, `${name} line ${n}`);
        x.forEach((word, i) => {
            if (word === y[i]) return;
            const [u, v] = [word, y[i]].map(w => w === "" ? NaN : Number(w));
            worst = Math.max(worst, Math.abs(u - v) / (1 + Math.abs(v)));
            assert.ok(worst <= tolerance, `${name} line ${n}: ${word} against ${y[i]}`);
        });
    });
    return worst;
}

let used = 0, memory = 0;
const worst = Array.from({ length: 4 }, () => Array(7).fill(0));
for (const k of [0, 1, 2, 3, 4, 8]) {
    const p = await start(k), reference = rows(1, k), [steps, every] = STEPS[k];
    const s = rows(0, k)[0], step = p.info().rigStep;
    assert.deepEqual([p.info().outputEnabled, p.info().plotsEnabled, step, p.state().normalLoad], [!!s[2], !!s[3], s[6], s[7]]);
    assert.equal(p.info().custom, k === 3 || k === 8);
    for (let i = 0; i <= steps; i++) {
        if (i % every === 0) {
            const r = reference[i / every], state = p.state();
            assert.ok(r[2] === i && Math.abs(state.time - r[3]) <= 1e-12);
            assert.equal(state.channels.length, k === 1 || k === 3 ? 22 : 21);
            state.channels.forEach((v, c) => {
                const error = Math.abs(v - r[4 + c]), g = group(NAMES[c]);
                if (k < 4) worst[k][g] = Math.max(worst[k][g], error);
                assert.ok(error <= (k < 4 ? TOLERANCES[k][g] : 1e-12), `case ${k} step ${i} ${NAMES[c]}: ${v} against ${r[4 + c]}`);
            });
            assert.equal(p.writeOutput(i / every, state.time), true);
        }
        p.advance(step);
    }
    const { plots, warnings } = p.generatePlots();
    assert.equal(warnings.map(w => `${w}\n`).join(""), texts[`warnings ${k}`]);
    const made = plots.map(r => {
        assert.equal(r.command, `gnuplot "${r.file}"${k === 3 ? " -persist" : ""} &`);
        assert.equal(r.windowsCommand, `start /b gnuplot "${r.file}"${k === 3 ? " -persist" : ""}`);
        return [r.file, r.script];
    });
    const output = p.outputFile();
    if (output) made.push([output.name, new TextDecoder().decode(output.bytes)]);
    assert.equal(made.length, Object.keys(texts).filter(t => t.startsWith(`${k}/`)).length);
    for (const [name, body] of made) {
        const key = name.replace("OUT/", `${k}/`);
        const error = sameText(key, body, texts[key], k < 4 ? TOLERANCES[k][6] : 1e-12);
        if (k < 4) worst[k][6] = Math.max(worst[k][6], error);
        used++;
    }
    memory = Math.max(memory, p.memoryBytes());
}
assert.equal(used, 10);

// CreateRig refuses what the compiled parser refuses.
for (const [k, code, message] of [[5, 1, /Unregistered custom wheel assembly/], [6, 2, /Incompatible tire and terrain/],
    [7, 2, /Incompatible tire and terrain/]]) {
    assert.equal(rows(2, k)[0][2], code);
    await assert.rejects(start(k), message);
}

// A refused call keeps the parser.
{
    const p = await open(4);
    p.createRig();
    const before = p.state();
    for (const step of [0, -1, NaN, Infinity, 5]) assert.throws(() => p.advance(step), RangeError);
    for (const [frame, time] of [[0.5, 0], [2 ** 31, 0], [0, NaN], [0, Infinity]])
        assert.throws(() => p.writeOutput(frame, time), RangeError);
    assert.throws(() => p.registerWheelAssembly("a", {}), RangeError);
    assert.deepEqual(p.state(), before);
    const granular = (length, width, depth, radius, solver = files["solver_smc.yaml"]) => open(7, {
        "solver_smc.yaml": solver,
        "rig_wheel.yaml": files["rig_mesh.yaml"],
        "terrain_granular.yaml": `chrono-version: 11.0
type: GRANULAR
patch:
  length: ${length}
  width: ${width}
  depth: ${depth}
granular:
  radius: ${radius}
`,
    });
    const large = await granular(3, 1, 0.24, 0.02);
    assert.throws(() => large.createRig(), /4096 particles/);
    for (const solver of [files["solver_smc.yaml"], files["solver_nsc.yaml"].replace("SPARSE_QR", "PSOR")]) {
        const small = await granular(1.6, 0.35, 0.1, 0.05, solver);
        small.createRig();
        small.advance(1e-4);
        assert.equal(small.state().time, 1e-4);
    }
    const custom = await open(3);
    for (const bad of [() => null, () => ({ wheel }), () => ({ wheel, tire: wheel }), () => ({ wheel, tire, suspension: "{" })]) {
        custom.registerWheelAssembly("json_files", bad);
        assert.throws(() => custom.createRig(), RangeError);
    }
    assert.equal(custom.info().hasRig, false);
    await assert.rejects(createWheelRigYamlParser(source, "", files, "", QUIRKS), RangeError);
    await assert.rejects(createWheelRigYamlParser(source, scenes["0.yaml"], {}, "", QUIRKS), RangeError);
}

// The largest input: 8 MiB of files, and one byte more.
{
    const wrapper = scenes["0.yaml"], parts = Object.entries(files);
    const size = [wrapper, "", ...parts.flat()].reduce((n, t) => n + t.length + 1, 0);
    const room = 8 * 1024 * 1024 - size - "filler".length - 2;
    const p = await open(0, { filler: "x".repeat(room) });
    p.createRig();
    memory = Math.max(memory, p.memoryBytes());
    await assert.rejects(open(0, { filler: "x".repeat(room + 1) }), RangeError);
}
// The most frames with plots and a SERIES database, and one more.
{
    const p = await open(4, {});
    p.createRig();
    for (let i = 0; i < 100_000; i++) assert.ok(p.writeOutput(i, 0));
    assert.throws(() => p.writeOutput(0, 0), RangeError);
    assert.equal(p.generatePlots().warnings.length, 1);
    memory = Math.max(memory, p.memoryBytes());
}
assert.ok(memory < 96 * 2 ** 20, `${memory} bytes`);
console.log(`wheel_rig_yaml.mjs: ${worst.map(w => w.map(e => e.toExponential(1)).join(" ")).join(" | ")}; ${(memory / 2 ** 20).toFixed(1)} MiB`);

// The same bounded continuum patch and rigid mesh tire as the native CRM replay.
{
    const extra = {};
    for (const name of ["terrain_crm.yaml", "terrain_crm_model.yaml", "terrain_crm_solver.yaml"]) {
        extra[name] = (await data(`yaml/vehicle/wheel_rig/${name}`))
            .replace("[10, 1, 0.2]", "[1.6, 0.4, 0.2]")
            .replace("initial_spacing: 0.02", "initial_spacing: 0.1");
    }
    const wrapper = scenes["7.yaml"].replace("terrain_granular.yaml", "terrain_crm.yaml")
        .replace("mode: SUSPEND", "mode: TEST\n  settling_time: 0\n  drop_speed: 2.0");
    const load = rig => createWheelRigYamlParser(source, wrapper.replace("rig_wheel.yaml", rig),
        { ...files, ...extra }, "", QUIRKS);
    const handling = await load("rig_wheel.yaml");
    assert.throws(() => handling.createRig());
    for (const domain of ["AUTO", "BOX\n      size: [1.6, 0.5, 1]"]) {
        const trial = wrapper.replace("rig_wheel.yaml", "rig_mesh.yaml")
            .replace("settling_time: 0", "settling_time: 0.01\n  angular_speed:\n    type: CONSTANT\n    value: 4")
            + `\ncoupling:\n  crm:\n    active_domain:\n      type: ${domain}\n`;
        const m = await createWheelRigYamlParser(source, trial, { ...files, ...extra }, "", QUIRKS);
        m.createRig();
        m.advance(0.0015);
        assert.ok(Math.abs(m.state().time - 0.0015) < 1e-14);
        assert.ok(Math.abs(m.crmPatch().time - 0.0015) < 1e-14);
    }
    const p = await load("rig_mesh.yaml");
    p.createRig();
    const bounds = /const CRM_LOAD_BOUNDS[^=]*= \[\n([^]*?)\n\];/.exec(native)[1].replace(/\/\/.*$/gm, "");
    const loads = JSON.parse(`[${bounds.trim().replace(/,\s*$/, "")}]`);
    assert.ok(loads.length === 3 && loads.every(row => row.length === 2));
    const reference = (await text("wheel-rig-crm.csv")).trim().split("\n").map(row => row.split(",").map(Number));
    for (let step = 0; step <= 60; ++step) {
        if (step) p.advance(1e-3);
        const s = p.state(), patch = p.crmPatch();
        assert.equal(patch.particles, 17 * 5 * 3);
        assert.ok(patch.tireMarkers > 0);
        assert.ok(Math.abs(s.time - patch.time) < 1e-14);
        const values = [step, s.time, s.terrainHeight, s.terrainOffset, ...patch.min, ...patch.max,
            patch.particles, patch.boundaryMarkers, patch.tireMarkers, s.wheelPos[2], s.hub.linVel[2],
            ...s.tireForce, ...s.tireMoment, ...s.wheelForce, ...s.wheelMoment];
        if (step < 56) assert.ok(values.slice(15, 21).every(x => x === 0));
        else assert.ok(s.tireForce[0] < 0 && s.tireForce[2] > 0);
        assert.ok(values.slice(21).every(x => x === 0));
        if ([0, 1, 2, 5, 10, 55, 56, 57, 60].includes(step)) {
            const expected = reference.shift();
            assert.equal(expected.length, 27);
            assert.equal(values.length, 27);
            values.forEach((v, j) => {
                const bound = j === 0 || (j >= 10 && j <= 12) || j >= 21 ? 0
                    : j < 15 ? 1e-11 : step < 56 ? 0 : loads[[56, 57, 60].indexOf(step)][j < 18 ? 0 : 1];
                assert.ok(Math.abs(v - expected[j]) <= bound, `step ${step} field ${j}: ${v} vs ${expected[j]}`);
            });
        }
    }
    assert.equal(reference.length, 0);
    const before = p.state(), patch = p.crmPatch();
    assert.throws(() => p.advance(5));
    assert.deepEqual(p.state(), before);
    assert.deepEqual(p.crmPatch(), patch);
}

// The parsers of fluid files and FSI wrappers through Wasm (createFluidYamlParser, createFsiYamlParser) against the calls that the
// real ChParserSphYAML, ChParserTdpfYAML and ChParserFsiYAML make on stand-in Chrono::FSI headers (parser-fsi-yaml.csv, made by
// src/tests/rust/parser-fsi-yaml.sh). The cases and tolerances of parser_fsi_yaml.rs.
import assert from "node:assert/strict";
import { readFile, readdir } from "node:fs/promises";
import { createFluidYamlParser, createFsiYamlParser, createSphFsiFromYaml, createSphRun, createTdpfHydro, describeMbsYaml, parseMbsYaml } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const text = name => readFile(new URL(name, import.meta.url), "utf8");
const scenes = Object.fromEntries((await text("parser-fsi-scenes.txt")).split(/^=== /m).slice(1).map(s => {
    const end = s.indexOf("\n");
    return [s.slice(0, end), s.slice(end + 1)];
}));
const native = await text("parser_fsi_yaml.rs");
const constant = name => Number(new RegExp(`const ${name}: f64 = (\\S+);`).exec(native)[1]);
const list = name => JSON.parse(`[${new RegExp(`const ${name}: [^=]*= \\[([^]*?)\\];`).exec(native)[1]
    .replace(/(\d)\.(?=[,\s]|$)/g, "$1.0").trim().replace(/,$/, "")}]`);
const TOLERANCE = constant("TOLERANCE"), TIMES = list("TIMES"), BALL = list("BALL"), FLOAT = list("FLOAT");
assert.ok(TOLERANCE > 0 && TIMES.length === 13 && BALL.length === 3 && FLOAT.length === 3);

const reference = new Map();
for (const line of (await text("parser-fsi-yaml.csv")).trimEnd().split("\n")) {
    const [label, path, ...value] = line.split(",");
    if (!reference.has(label)) reference.set(label, []);
    reference.get(label).push([path, value.join(",")]);
}
const dir = label => label.slice(0, label.lastIndexOf("/"));
// The other YAML files of the folder of a file.
const folders = new Map([["scenes", scenes]]);
async function files(label) {
    const at = dir(label);
    if (!folders.has(at)) {
        const names = (await readdir(new URL(`../../${at}/`, import.meta.url))).filter(n => n.endsWith(".yaml"));
        const wanted = names.filter(n => at !== "rust/tests" || n.startsWith("parser-fluid-"));
        folders.set(at, Object.fromEntries(await Promise.all(wanted.map(async n => [n, await text(`../../${at}/${n}`)]))));
    }
    return folders.get(at);
}
const own = async label => (await files(label))[label.slice(dir(label).length + 1)];
const compiled = { compiledQuirks: true };
const h5 = new Uint8Array(await readFile(new URL("../../data/fsi-tdpf/sphere_0.12/sphere.h5", import.meta.url)));
const data = { "sphere.h5": h5 };
const wrapper = async (label, options = {}) => createFsiYamlParser(source, await own(label), await files(label), dir(label), { data, ...options });
const fluid = async (label, options = {}) => createFluidYamlParser(source, await own(label), await files(label), dir(label), { data, ...options });
const describe = async (kind, label) => (await describeMbsYaml(source, kind, label, await own(label), await files(label), dir(label),
    kind === "wrapper" ? {} : compiled)).rows;
const key = (body, name) => new RegExp(`^${name}:\\s*"?([^"\\s]+)"?`, "m").exec(body)?.[1];

function record(rows) {
    const calls = [];
    for (const [path, value] of rows) {
        const m = /^calls\.(\d+)\.([^.]+)(?:\.(.+))?$/.exec(path);
        if (!m) continue;
        if (m[3] === undefined) {
            assert.equal(Number(m[1]), calls.length);
            calls.push([m[2], {}]);
        } else {
            assert.equal(calls.at(-1)[0], m[2]);
            calls.at(-1)[1][m[3]] = value;
        }
    }
    return calls;
}
const below = (rows, from, to) => Object.fromEntries([...rows].filter(([p]) => p.startsWith(from)).map(([p, v]) => [to + p.slice(from.length), v]));
const vec = (name, v) => Object.fromEntries(["x", "y", "z"].map((a, i) => [`${name}.${a}`, v[i]]));

// The functions of the wave makers of the files, at a time in s.
function evaluate(rows, at, t) {
    const n = name => Number(rows.get(`${at}.${name}`));
    switch (rows.get(`${at}.type`)) {
        case "SINE": return n("amplitude") * Math.sin(n("angular_rate") * t + n("phase")) + n("shift");
        case "RAMP": return n("intercept") + n("slope") * t;
        case "REPEAT": return evaluate(rows, `${at}.base`, n("start") + (((t + n("shift")) % n("width")) + n("width")) % n("width"));
        default: throw new Error("a function without a formula");
    }
}

function sphCalls(rows) {
    const get = (from, to) => below(rows, `sph.${from}`, to);
    const is = name => rows.get(`sph.${name}`) === "1";
    const box = rows.get("sph.geometry_type") === "CARTESIAN", tank = is("has_wavetank");
    const calls = [
        [tank ? "ChFsiProblemWavetank" : box ? "ChFsiProblemCartesian" : "ChFsiProblemCylindrical",
            { initial_spacing: rows.get("sph.sph.initial_spacing") }],
        ["SetVerbose", { verbose: "0" }],
        ["SetGravitationalAcceleration", get("sim.gravity", "gravity")],
        ["SetStepSizeCFD", { step: rows.get("sph.sim.time_step") }],
        ["SetSPHParameters", get("sph.", "sph.")],
        rows.get("sph.physics_problem") === "CFD" ? ["SetCfdSPH", get("fluid.", "fluid.")] : ["SetCrmSPH", get("soil.", "soil.")],
    ];
    const depth = is("depth_based_pressure");
    if (depth && !Number.isFinite(Number(rows.get("sph.zero_height")))) return calls;
    if (depth || is("initial_velocity")) calls.push(["RegisterParticlePropertiesCallback", {}]);
    if (tank) {
        if (is("wavetank.has_profile")) {
            const points = Array.from({ length: Number(rows.get("sph.wavetank.profile.n")) },
                (_, i) => ["x", "y"].map(a => Number(rows.get(`sph.wavetank.profile.${i}.${a}`))));
            const height = x => {
                if (x <= points[0][0]) return points[0][1];
                const i = points.findIndex(p => p[0] >= x);
                if (i < 0) return points.at(-1)[1];
                const [[x0, y0], [x1, y1]] = [points[i - 1], points[i]];
                return y0 + (x - x0) * (y1 - y0) / (x1 - x0);
            };
            calls.push(["SetProfile", { ...get("wavetank.end_wall", "wavetank.end_wall"),
                ...Object.fromEntries(Array.from({ length: 6 }, (_, i) => [`height.${i}`, height(-1 + 1.7 * i)])) }]);
        }
        const delay = Number(rows.get("sph.wavetank.actuation_delay"));
        // ChFunction::GetDer: the second-order forward difference over 4e-6 s.
        const rate = t => {
            const h = t + 4e-6 - t, y = law(t);
            return (4 * (law(t + h) - y) - (law(t + 2 * h) - y)) / (2 * h);
        };
        const law = t => t >= delay ? evaluate(rows, "sph.wavetank.actuation", t - delay) : 0;
        calls.push(["ConstructWaveTank", {
            ...Object.assign({}, ...["type", "origin", "dimensions", "depth"].map(k => get(`wavetank.${k}`, `wavetank.${k}`))),
            ...Object.fromEntries(Array.from({ length: 6 }, (_, i) => [
                [`actuation.${i}`, law(0.35 * i)], [`actuation_rate.${i}`, rate(0.35 * i)]]).flat()) }]);
        return calls;
    }
    if (is("has_fluid_domain")) calls.push(["Construct", get("fluid_domain.", "domain.")]);
    if (is("has_container")) calls.push([box ? "AddBoxContainer" : "AddCylindricalContainer", get("container.", "domain.")]);
    if (is("has_computational_domain")) calls.push(["SetComputationalDomain", get("computational_domain.", "domain.")]);
    return calls;
}

// The state that SPHPropertiesCallback or the default callback gives three particles (ChFsiFluidSystemSPH.h:446 and :871).
function initialize(rows, gravity) {
    const n = name => Number(rows.get(`sph.${name}`));
    const cfd = rows.get("sph.physics_problem") === "CFD", mcc = !cfd && rows.get("sph.soil.rheology_model") === "MCC";
    const density = n(cfd ? "fluid.density" : "soil.density"), viscosity = cfd ? n("fluid.viscosity") : 0.001;
    const sound = cfd ? 10 * n("sph.max_velocity") : Math.sqrt(n("soil.Young_modulus") / (3 * (1 - 2 * n("soil.Poisson_ratio"))) / density);
    const velocity = rows.get("sph.initial_velocity") === "1" ? ["x", "y", "z"].map(a => n(`velocity.${a}`)) : [0, 0, 0];
    const args = {};
    [-0.5, 0.25, 30].forEach((z, i) => {
        let p = mcc ? 1e3 : 0, rho = density, pc = mcc ? 1.01 * p : 0;
        if (rows.get("sph.depth_based_pressure") === "1") {
            const gz = Math.abs(gravity[2]);
            p = density * gz * (n("zero_height") - z);
            rho = density + p / (sound * sound);
            if (mcc) {
                p = Math.max(p, density * gz * n("sph.initial_spacing") / 4);
                pc = 1.01 * p;
            }
        }
        Object.assign(args, { [`particle.${i}.p0`]: p, [`particle.${i}.rho0`]: rho, [`particle.${i}.mu0`]: viscosity,
            ...vec(`particle.${i}.v0`, velocity), ...vec(`particle.${i}.tau_diag`, [-p, -p, -p]),
            ...vec(`particle.${i}.tau_offdiag`, [0, 0, 0]), [`particle.${i}.consolidation_pressure`]: pc });
    });
    return ["Initialize", args];
}

function tdpfCalls(rows) {
    const get = name => below(rows, `tdpf.${name}`, name);
    const kernel = get("radiation."), space = {};
    delete kernel["radiation.method"];
    delete kernel["radiation.truncation_time"];
    for (const name of ["max_order", "r2_threshold", "max_hankel_size", "r2_num_samples"]) {
        space[`radiation.${name}`] = kernel[`radiation.${name}`];
        delete kernel[`radiation.${name}`];
    }
    const positive = name => Number(rows.get(`tdpf.${name}`)) > 0;
    return [
        ["SetHydroFilename", get("h5_file")],
        ["SetHydroReferencePoints", get("h5_reference_points.")],
        ["ChFsiFluidSystem::SetGravitationalAcceleration", get("gravity.")],
        ["SetSeaState", get("sea_state.")],
        ...positive("ramp_duration") ? [["SetRampDuration", get("ramp_duration")]] : [],
        ["SetRadiationMethod", get("radiation.method")],
        ["SetRadiationKernelProcessing", kernel],
        ["SetStateSpaceOptions", space],
        ["SetExcitationMethod", get("excitation.method")],
        ["SetExcitationInterpolation", get("excitation.interpolation")],
        ...positive("radiation.truncation_time") ? [["SetRadiationTruncationTime", get("radiation.truncation_time")]] : [],
        ...positive("excitation.truncation_time") ? [["SetExcitationTruncationTime", get("excitation.truncation_time")]] : [],
        ...rows.get("tdpf.diagnostics_output_dir") ? [["SetDiagnosticsOutputDir", get("diagnostics_output_dir")]] : [],
        ["ChFsiSystemTDPF", { has_multibody_system: "0", has_fluid_system: "1" }],
        ["ChFsiSystem::SetVerbose", { verbose: "0" }],
        ["ChFsiSystem::SetStepSizeCFD", { step: "1" }],
    ];
}

const gravityOf = (rows, at) => ["x", "y", "z"].map(a => Number(rows.get(`${at}.${a}`)));
async function portCalls(label) {
    const body = await own(label);
    if (/^type:\s*FSI/m.test(body)) return wrapperCalls(label, body);
    if (/^type:\s*TDPF/mi.test(body)) return [...tdpfCalls(await describe("tdpf", label)), ["ChFsiSystem::Initialize", {}]];
    const rows = await describe("sph", label), calls = sphCalls(rows);
    return calls.length === 6 && rows.get("sph.depth_based_pressure") === "1" ? calls : [...calls, initialize(rows, gravityOf(rows, "sph.sim.gravity"))];
}

async function wrapperCalls(label, body) {
    const rows = await describe("fsi", label);
    const fluidLabel = `${dir(label)}/${key(body, "fluid")}`;
    const sph = rows.get("fsi.fluid_type") === "SPH";
    const mbs = await describe("wrapper", `${dir(label)}/${key(body, "mbs")}`);
    const fluidRows = await describe(sph ? "sph" : "tdpf", fluidLabel);
    const calls = sph ? sphCalls(fluidRows) : tdpfCalls(fluidRows);
    const meshes = [...rows.keys()].filter(p => /^fsi\.meshes\[\d+\]\.name$/.test(p)).map(p => p.slice(0, -5));
    const frame = rows.get("fsi.sim.has_frame_acceleration") === "1";
    if (!sph && (meshes.length || frame) || sph && calls.length === 6 && !/ChFsiProblemCyl/.test(calls[0][0]) && fluidRows.get("sph.zero_height") === "NaN"
        && fluidRows.get("sph.depth_based_pressure") === "1") return calls;
    const on = name => sph ? name : `ChFsiSystem::${name}`;
    const gravity = below(rows, "fsi.sim.gravity", "gravity");
    const bodies = [...mbs.keys()].filter(p => /^body\.[^.]+\.pos\.x$/.test(p));
    calls.push([sph ? "SetGravitationalAcceleration" : "ChFsiFluidSystem::SetGravitationalAcceleration", gravity]);
    calls.push([on("AttachMultibodySystem"), { ...gravity, bodies: bodies.length }]);
    for (let i = 0; rows.has(`fsi.bodies[${i}].name`); i++) {
        const name = rows.get(`fsi.bodies[${i}].name`);
        if (!mbs.has(`body.${name}.pos.x`)) continue;
        calls.push([on("AddRigidBody"), { name, check_embedded: "1", ...below(mbs, `body.${name}.pos.`, "pos."),
            ...below(rows, `fsi.bodies[${i}].geometry`, "geometry") }]);
    }
    if (meshes.length) calls.push(["UseNodeDirections", { mode: rows.get("fsi.node_directions") }]);
    for (const m of meshes) {
        const remove_center = rows.get(`${m}.remove_center`), name = rows.get(`${m}.name`);
        calls.push(["SetBcePattern1D", { pattern: rows.get(`${m}.bce_pattern_1D`), remove_center }]);
        calls.push(["SetBcePattern2D", { pattern: rows.get(`${m}.bce_pattern_2D`), remove_center }]);
        if (mbs.has(`beam.${name}.num_elements`))
            calls.push(["AddFeaMesh", { name, nodes: Number(mbs.get(`beam.${name}.num_elements`)) + 1, check_embedded: rows.get(`${m}.check_embedded`) }]);
    }
    calls.push(sph ? initialize(fluidRows, gravityOf(rows, "fsi.sim.gravity")) : ["ChFsiSystem::Initialize", {}]);
    if (frame) calls.push(["ChFsiSystem::SetFrameAcceleration", below(rows, "fsi.sim.frame_acceleration.", "")]);
    return calls;
}

function compare(label, port, cpp) {
    const names = c => c.map(x => x[0]);
    if (names(port).join() !== names(cpp).join()) return { message: `${label}: ${names(port)}, expected ${names(cpp)}` };
    const worst = [0, 0];
    for (let i = 0; i < port.length; i++) {
        const [name, p] = port[i], c = cpp[i][1];
        const keys = Object.keys(c).sort();
        if (Object.keys(p).sort().join() !== keys.join()) return { message: `${label} ${name}: ${Object.keys(p).sort()}, expected ${keys}` };
        for (const k of keys) {
            const a = String(p[k]), b = c[k], x = Number(a), y = Number(b);
            // The compiled parser gives the name below the folder of its file handler.
            const same = a === b || a !== "" && b !== "" && x === y || k === "h5_file" && a !== "" && b.endsWith(a);
            const e = same ? 0 : a === "" || b === "" || Number.isNaN(x) || Number.isNaN(y) ? Infinity
                : Math.abs(x - y) / Math.max(Math.abs(x), Math.abs(y), 1);
            const rate = Number(k.startsWith("actuation_rate"));
            // The laws and the pressure are formulas of this test: two roundings more than those of the port.
            if (!(e <= [4 * TOLERANCE, 1e-9][rate])) return { message: `${label} ${name}.${k} = ${a}, expected ${b}` };
            worst[rate] = Math.max(worst[rate], e);
        }
    }
    return { worst };
}

// Every recorded call with all its arguments, and the type of each fluid file.
const worst = [0, 0];
let count = 0, values = 0;
for (const [label, rows] of reference) {
    const cpp = record(rows);
    const type = rows.find(r => r[0] === "type")?.[1];
    if (type === "refused") await assert.rejects(async () => fluid(label), `${label} is refused`);
    if (cpp.length === 0) continue;
    const { worst: e, message } = compare(label, await portCalls(label), cpp);
    assert.ok(e, message);
    e.forEach((x, i) => { worst[i] = Math.max(worst[i], x); });
    count++;
    values += cpp.reduce((n, c) => n + Object.keys(c[1]).length, 0);
    assert.ok(rows.filter(r => r[0].startsWith("get.")).every(r => r[1] === "1"));
    if (type !== undefined) assert.equal((await fluid(label, compiled)).type, ["SPH", "TDPF"][type]);
}
assert.equal(count, 45);
assert.ok(values > 2500);
{
    const port = await portCalls("scenes/both.yaml"), cpp = record(reference.get("scenes/both.yaml"));
    const other = structuredClone(port);
    other[7][1]["domain.dimensions.z"] = "0.40000000000001";
    assert.ok(compare("", other, cpp).message);
    [other[2], other[3]] = [port[3], port[2]];
    assert.ok(compare("", other, cpp).message);
    assert.ok(compare("", port.slice(1), cpp).message);
}

// The particles of a new fluid have the state of the recorded callback.
function particlesMatch(state, label) {
    const set = record(reference.get(label)).find(c => c[0] === "Initialize")[1];
    const at = (i, name) => Number(set[`particle.${i}.${name}`]);
    const line = (name, z) => at(0, name) + (at(1, name) - at(0, name)) * (z + 0.5) / 0.75;
    const particles = state.markers.filter(m => m.code === -1);
    for (const m of particles) {
        const z = m.position[2];
        for (const [value, expected, scale] of [[m.rho, line("rho0", z), at(0, "rho0")], [m.pressure, line("p0", z), at(0, "p0")],
            [m.viscosity, at(0, "mu0"), 1], [m.velocity[2], at(0, "v0.z"), 1]])
            assert.ok(Math.abs(value - expected) / scale < 1e-12, `${label}: ${value}, expected ${expected}`);
    }
    return particles.length;
}
const near = (p, expected) => assert.ok(Math.hypot(...p.map((x, i) => x - expected[i])) < 1e-13, `${p}, expected ${expected}`);

// create: the fluid of a file takes the steps of createSphRun with numbers in place of the file.
{
    const run = (await fluid("scenes/sph.yaml")).create();
    assert.ok(particlesMatch(run.state(), "scenes/sph.yaml") > 300);
    const hand = viscosity => createSphRun(source, { spacing: 0.05, h: 1.1 * 0.05, density: 1000, viscosity, soundSpeed: 30,
        viscosityMethod: "artificialUnilateral", artificialViscosity: 0.03, densityDelta: 0.1, gravity: [0, 0, -5],
        shifting: { method: "xsph" }, densityReinitSteps: 200000000, zeroHeight: 0.4,
        box: { size: [0.4, 0.4, 0.4], pos: [0, 0, 0], sides: 47 } });
    const same = await hand(1), other = await hand(1.000001);
    for (let i = 0; i < 5; i++) for (const r of [run, same, other]) r.step(1e-4);
    assert.deepEqual(run.state(), same.state());
    assert.notDeepEqual(run.state(), other.state());
}
// createFsiSystem with an SPH fluid.
{
    const p = await wrapper("scenes/both.yaml");
    assert.equal(p.info().type, "SPH");
    const s = p.createFsiSystem();
    assert.ok(particlesMatch(s.state(), "scenes/both.yaml") > 300);
    for (let i = 0; i < 5; i++) s.step(1e-3);
    near(p.multibodySystem().bodies[0].position, BALL);
    assert.deepEqual(p.multibodySystem().bodies[0].position, s.state().bodies[0].position);
}
// createFsiSystem with a potential-flow fluid takes the steps of createTdpfHydro(...).float(...) with numbers in place of the files.
{
    const p = await wrapper("scenes/fluid_only.yaml");
    assert.equal(p.info().type, "TDPF");
    const s = p.createFsiSystem();
    const half = Math.PI / 12, [c, d] = [Math.cos(half), Math.sin(half)];
    const hand = async mass => (await createTdpfHydro(source, h5, 1, { gravity: [0, 0, -9.8], rampDuration: 0.5,
        seaState: { type: "regular", amplitude: 0.025, omega: 2 * Math.PI / 1.5 }, radiation: { truncationTime: 2 } }))
        .float([{ mass, inertia: [[0.02, 0, 0], [0, 0.03, 0], [0, 0, 0.04]], position: [0.05, 0, 0.3], rotation: [c, d, 0, 0],
            velocity: [0.1, 0, -0.2], angularVelocity: s.state().bodies[0].angularVelocity }], [0, 0, -9.8], [[0, 0, 0.25]]);
    // The (0, 0, 1) rad/s of the file, after one turn to absolute axes and back.
    near(s.state().bodies[0].angularVelocity, [0, 0, 1]);
    const same = await hand(3.5), other = await hand(3.5000000035);
    for (let i = 0; i < 50; i++) for (const r of [s, same, other]) r.step(2e-3);
    assert.deepEqual(s.state(), same.state());
    assert.notDeepEqual(s.state(), other.state());
    near(p.multibodySystem().bodies[0].position, FLOAT);
    assert.ok(p.memoryBytes() < 96 * 1024 * 1024);
}

// The blocks of an output file, see `blocks` of the native test.
function blocks(all) {
    const frames = [];
    for (const line of all.split("\n").filter(l => l !== "")) {
        if (line.startsWith("====")) frames.push([]);
        else if (line.startsWith("Body ")) frames.at(-1).push(line.replace(/^Body \d+ /, "Body "));
        else if (line.startsWith("  ")) frames.at(-1)[frames.at(-1).length - 1] += `\n${line}`;
        else {
            if (frames.length === 0) frames.push([]);
            frames.at(-1).push(line);
        }
    }
    return frames.map(f => f.sort());
}

// outputEnabled, visualizationEnabled, setOutputDir and output.
for (const name of ["both", "mbs_only", "fluid_only", "neither"]) {
    const label = `scenes/${name}.yaml`, rows = reference.get(label);
    const get = path => rows.find(r => r[0] === `output.${path}`)[1];
    const p = await wrapper(label, compiled);
    const s = p.createFsiSystem();
    assert.equal(p.info().outputEnabled, get("enabled") === "1");
    assert.equal(p.info().visualizationEnabled, get("visualization") === "1");
    if (get("missing") === "") p.setOutputDir("missing", false);
    else {
        const before = p.settings();
        assert.throws(() => p.setOutputDir("missing", false), new RegExp(get("missing")));
        assert.deepEqual(p.settings(), before);
    }
    p.setVerbose(true);
    const set = p.setOutputDir("run");
    assert.equal(set.text.replaceAll("\n", "|"), get("text"));
    const all = rows.filter(r => r[0].startsWith("output.files.")).map(r => r[0].slice(13));
    assert.deepEqual(set.create.map(c => `${c}/`).sort(), all.filter(f => f.endsWith("/")));
    const last = [];
    TIMES.forEach((t, k) => {
        s.step(p.info().step);
        const frames = p.output(t);
        for (const phase of ["mbs", "fluid"]) assert.equal(String(frames[phase] ?? -1), get(`${k}.${phase}`), `${name} ${k}`);
        last.push(frames);
    });
    const written = [];
    for (const file of Object.values(p.outputFiles())) {
        if (file === null) continue;
        const prefix = `output.lines.${file.name}.`;
        const cpp = blocks(rows.filter(r => r[0].startsWith(prefix)).map(r => r[1]).join("\n"));
        const port = blocks(new TextDecoder().decode(file.bytes));
        assert.equal(port.length, cpp.length);
        port.forEach((frame, i) => {
            assert.equal(frame.length, cpp[i].length);
            frame.forEach((block, k) => {
                // The reference moves the bodies without a fluid load.
                if (name === "both" && cpp[i][k].startsWith("Body 'ball'")) assert.ok(block.startsWith("Body 'ball'") && block !== cpp[i][k]);
                else assert.equal(block, cpp[i][k]);
            });
        });
        written.push(file.name);
    }
    assert.deepEqual(written.sort(), all.filter(f => !f.endsWith("/")));
    // Reuse the process with a new wrapper. Both child schedules restart independently.
    const second = await wrapper(label, compiled);
    second.createFsiSystem();
    second.setOutputDir("run");
    assert.throws(() => second.setFrames({ mbs: -1, fluid: 0 }));
    TIMES.forEach((t, k) => {
        const frames = second.output(t);
        for (const phase of ["mbs", "fluid"]) {
            const expected = get(`second.${k}.${phase}`);
            assert.equal(expected, get(`${k}.${phase}`));
            assert.equal(String(frames[phase] ?? -1), expected, `${name} ${k}`);
        }
    });
    second.setFrames({ mbs: 0, fluid: 0 });
    assert.deepEqual(second.info().frames, { mbs: 0, fluid: 0 });
}

// writeOutput of a fluid file opens the file and writes nothing.
{
    const p = await fluid("scenes/tdpf.yaml");
    p.setOutputDir("out");
    assert.equal(p.outputFile(), null);
    assert.equal(p.writeOutput(), true);
    assert.equal(p.outputFile().name, "out/Small sphere.FRAMES.txt");
    assert.equal(p.outputFile().bytes.length, 0);
    const quiet = await fluid("scenes/sph_quiet.yaml");
    assert.equal(quiet.writeOutput(), false);
    assert.equal(quiet.outputFile(), null);
}

// Wrapper overrides and rejections, as in the native test.
{
    const cube = await text("parser-fsi-hull.obj");
    const changed = (name, edits, compiledQuirks = false) => {
        const all = { ...scenes, "scenes/./cube.obj": cube };
        for (const [file, from, to] of edits) {
            assert.ok(all[file].includes(from));
            all[file] = all[file].replace(from, to);
        }
        return createFsiYamlParser(source, all[name], all, "scenes", { data, compiledQuirks });
    };
    // Independent C++ fluid and multibody integration with the pinned SEA-Stack.
    const seaCases = (await text("parser-fsi-sea.yaml")).split(/^# case /m).slice(1);
    assert.equal(seaCases.length, 36);
    // Finite-difference bushing loads. See the C++ LU/QR comparison in parser-fsi-sea.sh.
    const mountLimits = [5e-12, 5e-12, 5e-12, 1e-9, 1e-9, 1e-9, 5e-11, 5e-11, 5e-11, 5e-11,
        1e-8, 1e-8, 1e-8, 2e-9, 2e-9, 2e-9, 1e-9, 1e-9, 1e-9];
    await replaySea("parser-fsi-sea.csv", "EULER_IMPLICIT_LINEARIZED");
    await replaySea("parser-fsi-sea-projected.csv", "EULER_IMPLICIT_PROJECTED");
    await replaySea("parser-fsi-sea-implicit.csv", "EULER_IMPLICIT");
    await replaySea("parser-fsi-sea-hht.csv", "HHT");
    async function replaySea(file, integrator) {
        const previous = integrator === "HHT" ? await text("parser-fsi-sea-hht-legacy.csv")
            : integrator === "EULER_IMPLICIT" ? await text("parser-fsi-sea-implicit-legacy.csv")
                : await text("parser-fsi-sea-legacy.csv");
        const historical = previous.trim().split("\n").map(line => line.split(",").map(Number));
        assert.equal(historical.length, 160);
        const sea = (await text(file)).trim().split("\n").map(line => line.split(",").map(Number));
        assert.equal(sea.length, 720);
        for (const compiledQuirks of [false, true]) {
            let peak = 0;
            for (const [test, entry] of seaCases.entries()) {
                const name = entry.slice(0, entry.indexOf("\n"));
                const block = entry.slice(entry.indexOf("\n") + 1);
                const bushing = block.includes("bushing_data:");
                const prefix = block.includes("  bodies:\n") ? block : block + "  bodies:\n";
                const wrapper = await changed("fluid_only.yaml", [
                    ["mbs_model.yaml", "  bodies:\n", prefix],
                    ["solver.yaml", "BARZILAI_BORWEIN", "SPARSE_LU"],
                    ["solver.yaml", "EULER_IMPLICIT_LINEARIZED", integrator],
                    ["solver.yaml", "1e-3", "2e-3"],
                ], compiledQuirks);
                const system = wrapper.createFsiSystem();
                let first;
                for (let step = 1; step <= 20; ++step) {
                    const current = sea[test * 20 + step - 1];
                    const old = bushing ? historical[(test - 28) * 20 + step - 1] : current;
                    const row = compiledQuirks ? old : current;
                    assert.equal(row.length, 21);
                    assert.deepEqual(row.slice(0, 2), [test, step]);
                    const state = system.step(0.002);
                    if (step === 1) first = state;
                    const { bodies: [b], loads: [{ force, torque }] } = state;
                    const values = [...b.position, ...b.velocity, ...b.rotation, ...b.angularVelocity, ...force, ...torque];
                    assert.equal(values.length, 19);
                    values.forEach((x, j) => {
                        const y = row[j + 2], error = Math.abs(x - y);
                        const tolerance = bushing ? mountLimits[j] : (j < 3 || (j >= 6 && j < 10) ? 1e-12 : 1e-9);
                        if (step === 20 && j === 9 && ["bushing_lock", "bushing_universal"].includes(name)) {
                            const other = compiledQuirks ? current : old;
                            assert.ok(error < Math.abs(x - other[j + 2]), name + " wrong damping residual");
                        }
                        assert.ok(error < tolerance, `${name} step ${step} field ${j}: ${x} vs ${y}`);
                        peak = Math.max(peak, error);
                    });
                }
                if ((test >= 1 && test <= 8) || bushing || block.includes("type: DISTANCE") || block.includes("type: RSDA")) {
                    system.reset();
                    assert.deepEqual(system.step(0.002), first);
                }
            }
            console.log(integrator, "720 SEA-Stack records, peak error", peak);
        }
    }

    // HHT integrates the command independently of the fluid mass.
    {
        const entry = seaCases[10];
        assert.ok(entry.startsWith("LINEAR SPEED\n"));
        const parser = await changed("fluid_only.yaml", [
            ["mbs_model.yaml", "  bodies:\n", entry.slice(entry.indexOf("\n") + 1) + "  bodies:\n"],
            ["solver.yaml", "BARZILAI_BORWEIN", "SPARSE_LU"],
            ["solver.yaml", "1e-3", "2e-3"],
            ["solver.yaml", "EULER_IMPLICIT_LINEARIZED", "HHT\n  use_stepsize_control: true\n  use_modified_newton: true"],
        ]);
        const system = parser.createFsiSystem();
        const h = 0.002, rate = i => 0.08 + 0.8 * i * h;
        let z = 0.3, old = 0, first;
        for (let i = 1; i <= 20; ++i) {
            const next = 0.8 * rate(i) + 0.2 * rate(i - 1);
            z += h * (0.3 * old + 0.7 * next);
            old = next;
            const state = system.step(h);
            if (i === 1) first = state;
            assert.ok(Math.abs(state.bodies[0].position[2] - z) < 1e-12);
        }
        system.reset();
        assert.deepEqual(system.step(h), first);
    }

    // An exhausted Newton budget leaves the accepted state and fluid history intact.
    {
        const parser = await changed("fluid_only.yaml", [
            ["solver.yaml", "BARZILAI_BORWEIN", "SPARSE_LU"],
            ["solver.yaml", "EULER_IMPLICIT_LINEARIZED", "EULER_IMPLICIT\n  max_iterations: 1"],
        ]);
        const system = parser.createFsiSystem();
        const initial = system.state();
        for (let i = 0; i < 2; ++i) {
            assert.throws(() => system.step(0.002));
            assert.deepEqual(system.state(), initial);
        }
        const accepted = system.step(1e-8);
        system.reset();
        assert.deepEqual(system.step(1e-8), accepted);
    }

    // The off-center point has y = sin(angle). Keep the velocity reaction
    // separate from the one Newton correction in projected Euler.
    for (const projected of [false, true]) {
        const parser = await changed("fluid_only.yaml", [
            ["solver.yaml", "BARZILAI_BORWEIN", "SPARSE_LU"],
            ["solver.yaml", "1e-3", "2e-3"],
            ["solver.yaml", "EULER_IMPLICIT_LINEARIZED", projected ? "EULER_IMPLICIT_PROJECTED" : "EULER_IMPLICIT_LINEARIZED"],
        ]);
        const system = parser.createFsiSystem();
        const start = system.state().bodies[0], [x, y, z] = start.position;
        const center = { position: start.position, rotation: [1, 0, 0, 0] };
        const arm = offset => ({ position: [x + 1, y + offset, z], rotation: [Math.SQRT1_2, -Math.SQRT1_2, 0, 0] });
        system.links([
            { kind: "revolute", body1: 0, body2: null, frame1: center, frame2: center },
            { kind: "pointPlane", body1: 0, body2: null, frame1: arm(0), frame2: arm(0.2) },
        ]);
        const h = 0.002, end = system.step(h).bodies[0];
        const spin = projected ? 0.2 / h : 0.6;
        let angle = h * spin;
        if (projected) angle += (0.2 - Math.sin(angle)) / Math.cos(angle);
        // World Z in the sphere's local frame, tilted 30 degrees about X.
        const local = [0, spin / 2, spin * Math.sqrt(3) / 2];
        const [qw, qx, qy, qz] = start.rotation, c = Math.cos(angle / 2), s = Math.sin(angle / 2);
        const expected = [c * qw - s * qz, c * qx - s * qy, c * qy + s * qx, c * qz + s * qw];
        assert.ok(Math.hypot(...end.angularVelocity.map((v, i) => v - local[i])) < 1e-9);
        assert.ok(Math.hypot(...end.rotation.map((v, i) => v - expected[i])) < 1e-12);
        assert.ok(Math.hypot(...end.position.map((v, i) => v - start.position[i])) < 1e-12);
    }

    // One hydrodynamic sphere and a dry payload. Multibody declaration
    // order is the reverse of the order in the floating system.
    const dryRows = (await text("parser-fsi-dry.csv")).trim().split("\n").map(line => line.split(",").map(Number));
    const dryLoads = (await text("parser-fsi-dry-loads.txt")).trim().split("\n").map(line => line.split(/\s+/).map(Number));
    assert.equal(dryRows.length, 100);
    assert.equal(dryLoads.length, 100);
    let dryPeak = 0;
    for (let test = 0; test < 5; ++test) {
        let header = "";
        if (test >= 1 && test <= 3) {
            const kind = ["LOCK", "PRISMATIC", "REVOLUTE"][test - 1];
            const [a, b] = test === 3 ? ["payload", "ball"] : ["ball", "payload"];
            header = `  joints:\n    - name: guide\n      type: ${kind}\n      body1: ${a}\n      body2: ${b}\n` +
                "      location: [0.1, 0, 0.3]\n      axis: [0, 0, 1]\n";
        } else if (test === 4) {
            header = "  tsdas:\n    - name: s\n      type: TSDA\n      body1: ball\n      body2: payload\n" +
                "      point1: [0.05, 0.1, 0.3]\n      point2: [0.3, 0.1, -0.2]\n" +
                "      free_length: 0.4\n      spring_coefficient: 900\n      damping_coefficient: 12\n";
        }
        header += "  bodies:\n    - name: payload\n      location: [0.3, 0, -0.2]\n      mass: 1\n" +
            "      inertia:\n        moments: [1, 1, 1]\n        products: [0, 0, 0]\n";
        const wrapper = await changed("fluid_only.yaml", [["mbs_model.yaml", "  bodies:\n", header]]);
        const system = wrapper.createFsiSystem();
        const initial = system.state(), mass = system.massMatrix();
        assert.equal(initial.bodies.length, 2);
        assert.equal(mass.length, 12);
        for (let i = 6; i < 12; ++i) for (let j = 0; j < 12; ++j) {
            assert.equal(mass[i][j], Number(i === j));
            assert.equal(mass[j][i], Number(i === j));
        }
        for (let step = 1; step <= 20; ++step) {
            const index = 20 * test + step - 1, row = dryRows[index];
            const { bodies, loads } = system.step(0.002);
            assert.equal(loads.length, 2);
            assert.deepEqual(loads[1], { force: [0, 0, 0], torque: [0, 0, 0] });
            [...loads[0].force, ...loads[0].torque].forEach((x, i) => assert.ok(Math.abs(x - dryLoads[index][i]) < 1e-9));
            assert.equal(row.length, 28);
            assert.deepEqual(row.slice(0, 2), [test, step]);
            const model = wrapper.multibodySystem();
            for (const [id, b] of bodies.entries()) {
                assert.deepEqual(model.bodies[1 - id].position, b.position);
                assert.deepEqual(model.bodies[1 - id].velocity, b.velocity);
                [...b.position, ...b.velocity, ...b.rotation, ...b.angularVelocity].forEach((x, j) => {
                    const y = row[2 + 13 * id + j], error = Math.abs(x - y);
                    const tol = (j >= 3 && j < 6) || j >= 10 ? 1e-9 : 1e-12;
                    assert.ok(error < tol, `dry ${test} step ${step} body ${id} field ${j}: ${x} vs ${y}`);
                    dryPeak = Math.max(dryPeak, error);
                });
            }
            if (test === 0) assert.ok(Math.abs(bodies[1].velocity[2] + 9.8 * 0.002 * step) < 1e-12);
        }
        assert.deepEqual(system.reset(), initial);
        assert.throws(() => system.setAddedMassBlocks([Array(72).fill(0), Array(72).fill(0)]));
        assert.deepEqual(system.massMatrix(), mass);
        system.setAddedMassBlocks([Array(36).fill(0)]);
        assert.equal(system.massMatrix()[0][0], 3.5);
    }
    console.log("100 dry payload records, peak state error", dryPeak);

    // ChBodyAuxRef reports the dry state in COM axes. The payload precedes
    // the sphere in the YAML but follows it in the floating solve.
    const frames = (await text("parser-fsi-dry-frames.yaml")).split(/^# case /m).slice(1);
    const frameRows = (await text("parser-fsi-dry-frames.csv")).trim().split("\n").map(line => line.split(",").map(Number));
    assert.equal(frames.length, 2);
    assert.equal(frameRows.length, 40);
    const comState = b => [...b.position, ...b.velocity, ...b.rotation, ...b.angularVelocity];
    let framePeak = 0;
    for (const compiledQuirks of [false, true]) {
        for (const [test, entry] of frames.entries()) {
            const block = entry.slice(entry.indexOf("\n") + 1);
            const wrapper = await changed("fluid_only.yaml", [
                ["mbs_model.yaml", "  bodies:\n", block],
                ["solver.yaml", "BARZILAI_BORWEIN", "SPARSE_LU"],
                ["solver.yaml", "1e-3", "2e-3"],
            ], compiledQuirks);
            const system = wrapper.createFsiSystem();
            const initial = system.state();
            for (let step = 1; step <= 20; ++step) {
                const row = frameRows[test * 20 + step - 1];
                assert.equal(row.length, 34);
                assert.deepEqual(row.slice(0, 2), [test, step]);
                const { bodies, loads } = system.step(0.002);
                assert.deepEqual(loads[1], { force: [0, 0, 0], torque: [0, 0, 0] });
                const values = [...comState(bodies[0]), ...loads[0].force, ...loads[0].torque, ...comState(bodies[1])];
                assert.equal(values.length, 32);
                values.forEach((x, j) => {
                    const k = j >= 19 ? j - 19 : j;
                    const tol = k < 3 || (k >= 6 && k < 10) ? 1e-12 : 1e-9;
                    const y = row[j + 2], error = Math.abs(x - y);
                    assert.ok(error < tol, 'frame ' + [test, step, j, x, y]);
                    framePeak = Math.max(framePeak, error);
                });
            }
            assert.deepEqual(system.reset(), initial);
        }
    }
    console.log("40 dry frame records in both modes, peak error", framePeak);

    const anchored = (await text("parser-fsi-anchored.yaml")).split(/^# case /m).slice(1);
    const fixedRows = (await text("parser-fsi-anchored.csv")).trim().split("\n").map(line => line.split(",").map(Number));
    assert.equal(anchored.length, 5);
    assert.equal(fixedRows.length, 100);
    const modelText = scenes["mbs_model.yaml"];
    const original = modelText.slice(modelText.indexOf("  bodies:"), modelText.indexOf("      mass: 3.5"));
    let fixedPeak = 0;
    for (const compiledQuirks of [false, true]) {
        for (const [test, entry] of anchored.entries()) {
            const block = entry.slice(entry.indexOf("\n") + 1);
            const wrapper = await changed("fluid_only.yaml", [
                ["mbs_model.yaml", original, block],
                ["solver.yaml", "BARZILAI_BORWEIN", "SPARSE_LU"],
                ["solver.yaml", "1e-3", "2e-3"],
            ], compiledQuirks);
            const system = wrapper.createFsiSystem();
            const initial = system.state();
            let first;
            for (let step = 1; step <= 20; ++step) {
                const row = fixedRows[test * 20 + step - 1];
                const result = system.step(0.002);
                if (step === 1) first = result;
                const { bodies, loads } = result;
                assert.deepEqual(row.slice(0, 2), [test, step]);
                assert.equal(bodies.length, test < 2 ? 1 : 2);
                assert.deepEqual(bodies[0], initial.bodies[0]);
                const values = [...comState(bodies[0]), ...loads[0].force, ...loads[0].torque];
                if (test >= 2) {
                    assert.deepEqual(loads[1], { force: [0, 0, 0], torque: [0, 0, 0] });
                    values.push(...comState(bodies[1]));
                }
                assert.equal(values.length + 2, row.length);
                values.forEach((x, j) => {
                    const k = j >= 19 ? j - 19 : j;
                    const tol = k < 3 || (k >= 6 && k < 10) ? 1e-12 : 1e-9;
                    const y = row[j + 2], error = Math.abs(x - y);
                    assert.ok(error < tol, "fixed " + [test, step, j, x, y]);
                    fixedPeak = Math.max(fixedPeak, error);
                });
            }
            assert.deepEqual(system.reset(), initial);
            assert.deepEqual(system.step(0.002), first);
        }
    }
    console.log("100 fixed wet records in both modes, peak error", fixedPeak);

    const [rope, ...attachments] = (await text("parser-fsi-dry-cable.yaml")).split(/^# case /m);
    assert.ok(attachments[2].startsWith("ball\n"));
    const anchor = attachments[2].slice("ball\n".length);
    const plain = attachments.map((entry, test) => ({ entry, test, linked: false }));
    const mixed = seaCases[28].replace("name: guide", "name: mount") + seaCases[3].split("  joints:\n")[1];
    const mounted = [...seaCases.slice(1, 20), ...seaCases.slice(28, 36), mixed].map((entry, test) => ({ entry, test, linked: true }));
    const guideOutput = frame => frame.split("\n").slice(0, 3).flatMap(l => l.split(":")[1].trim().split(/\s+/))
        .filter(x => x !== "|").map(Number);
    const cableBounds = ["FREE", "FLOOR", "BALL", "JOINT", "MOTOR", "ROD", "BUSHING", "LEGACY"].map(name => list("CABLE_" + name));
    const reactionLimit = constant("CABLE_REACTION");
    for (const [integrator, files] of [
        ["EULER_IMPLICIT_LINEARIZED", ["parser-fsi-dry-cable.csv", "parser-fsi-cable-links.csv", "parser-fsi-cable-links-legacy.csv"]],
        ["EULER_IMPLICIT_PROJECTED", ["parser-fsi-dry-cable-projected.csv", "parser-fsi-cable-links-projected.csv", "parser-fsi-cable-links-projected-legacy.csv"]],
        ["EULER_IMPLICIT", ["parser-fsi-dry-cable-implicit.csv", "parser-fsi-cable-links-implicit.csv", "parser-fsi-cable-links-implicit-legacy.csv"]],
        ["HHT", ["parser-fsi-dry-cable-hht.csv", "parser-fsi-cable-links-hht.csv", "parser-fsi-cable-links-hht-legacy.csv"]],
    ]) {
        const cableRows = (await text(files[0])).trim().split("\n").map(line => line.split(",").map(Number));
        assert.equal(attachments.length, 8);
        assert.equal(cableRows.length, 160);
        const linkedRows = (await text(files[1])).trim().split("\n").map(line => line.split(",").map(Number));
        assert.equal(linkedRows.length, 560);
        const legacyLinked = (await text(files[2])).trim().split("\n").map(line => line.split(",").map(Number));
        assert.equal(legacyLinked.length, 180);
        const compiledLinked = [...linkedRows.slice(0, 380), ...legacyLinked];
        let cablePeak = 0;
        for (const solver of ["SPARSE_LU", "SPARSE_QR"]) for (const compiledQuirks of [false, true]) {
            const activeLinked = compiledQuirks ? compiledLinked : linkedRows;
            const alternate = compiledQuirks ? linkedRows : compiledLinked;
            for (const { test, entry, linked } of [...plain, ...mounted]) {
                const command = !linked && test >= 6;
                if (command && (test === 7) !== compiledQuirks) continue;
                const guide = linked && (test < 8 || test === 27);
                const category = linked ? (test < 8 ? 3 : test < 14 ? 4 : test < 19 ? 5 : compiledQuirks ? 7 : 6) : Math.min(test, 2);
                const limits = cableBounds[category];
                const [block, support] = entry.slice(entry.indexOf("\n") + 1).split("  bodies:\n");
                const model = support ? modelText.replace("  bodies:\n", "  bodies:\n" + support) : modelText;
                const extended = model + rope + (linked ? anchor : "") + block;
                const edits = [
                    ["mbs_model.yaml", modelText, extended],
                    ["solver.yaml", "BARZILAI_BORWEIN", solver],
                    ["solver.yaml", "1e-3", "2e-3"],
                ];
                if (integrator !== "EULER_IMPLICIT_LINEARIZED") edits.push(["solver.yaml", "EULER_IMPLICIT_LINEARIZED", integrator]);
                if (guide) edits.push(["fluid_only.yaml", "mbs_quiet.yaml", "mbs.yaml"], ["mbs.yaml", "fps: 25", "fps: 500"]);
                const parser = await changed("fluid_only.yaml", edits, compiledQuirks);
                if (guide) parser.setOutputDir("run");
                const system = parser.createFsiSystem();
                if (guide) assert.equal(parser.output(0).mbs, 0);
                assert.throws(() => parser.cableNode(1, 0));
                assert.throws(() => parser.cableNode(0, 3));
                assert.throws(() => parser.cableNode(0, -1));
                let first;
                for (let step = 1; step <= 20; ++step) {
                    const row = (linked ? activeLinked : cableRows)[20 * test + step - 1];
                    assert.equal(row.length, guide ? 57 : support ? 52 : 39);
                    assert.deepEqual(row.slice(0, 2), [test, step]);
                    if (command && [1, 4, 9, 14].includes(step)) {
                        const scale = { 1: 0.5, 4: 1, 9: -0.75, 14: 0 }[step];
                        system.setLoad("push", [3 * scale, -4 * scale, 2 * scale]);
                        assert.throws(() => system.step(0));
                    }
                    const state = system.step(0.002);
                    if (guide) assert.equal(parser.output(step / 500).mbs, step);
                    const { bodies: [b], loads: [{ force, torque }] } = state;
                    const values = [...comState(b), ...force, ...torque];
                    for (let i = 0; i < 3; ++i) {
                        const node = parser.cableNode(0, i);
                        values.push(...node.position, ...node.velocity);
                    }
                    if (step === 1) first = [state, parser.cableNode(0, 0)];
                    assert.equal(state.bodies.length, support ? 2 : 1);
                    if (support) {
                        assert.deepEqual(state.loads[1], { force: [0, 0, 0], torque: [0, 0, 0] });
                        values.push(...comState(state.bodies[1]));
                    }
                    assert.equal(values.length, support ? 50 : 37);
                    values.forEach((x, j) => {
                        const y = row[j + 2], error = Math.abs(x - y);
                        const k = j >= 37 ? j - 37 : j;
                        const field = k < 3 ? 0 : k < 6 ? 1 : k < 10 ? 2 : k < 13 ? 3 : k < 19 ? 4 :
                            (k - 19) % 6 < 3 ? 5 : 6;
                        const tol = limits[field];
                        if (linked && (test === 19 || test === 22) && step === 20 && j === 20) {
                            assert.ok(error < Math.abs(x - alternate[20 * test + step - 1][j + 2]), "wrong damping residual");
                        }
                        assert.ok(error < tol, "cable " + [test, step, j, x, y]);
                        cablePeak = Math.max(cablePeak, error);
                    });
                }
                system.reset();
                if (guide) {
                    assert.equal(parser.output(21 / 500).mbs, 21);
                    const file = new TextDecoder().decode(parser.outputFiles().mbs.bytes);
                    const frames = file.split("Joint 1 'guide'\n").slice(1);
                    assert.equal(frames.length, 22);
                    frames.forEach((frame, step) => {
                        const actual = guideOutput(frame);
                        assert.equal(actual.length, 12 + [6, 5, 5, 3, 4, 2, 1, 4][test === 27 ? 2 : test]);
                        if (!step || step === 21) return assert.ok(actual.slice(0, 12).every(x => x === 0));
                        const row = activeLinked[20 * test + step - 1];
                        actual.forEach((x, k) => {
                            const y = row[39 + k], bound = (k < 12 ? reactionLimit : 1e-12) + 5e-6 * Math.abs(y);
                            assert.ok(Math.abs(x - y) <= bound, "linked output " + [test, step, k, x, y]);
                        });
                    });
                }
                if (command) system.setLoad("push", [1.5, -2, 1]);
                assert.deepEqual([system.step(0.002), parser.cableNode(0, 0)], first);
            }
            const bad = await changed("fluid_only.yaml", [["mbs_model.yaml", modelText, modelText + rope]], compiledQuirks);
            assert.throws(() => bad.createFsiSystem());
        }
        console.log(integrator, "720 dry cable records per solver across both modes, peak error", cablePeak);
    }

    // A duplicate lock distinguishes full-rank QR from the regularized LU path.
    const lock = seaCases[1].slice("LOCK\n".length);
    const copy = lock.slice("  joints:\n".length).replace("name: guide", "name: copy");
    for (const solver of ["SPARSE_LU", "SPARSE_QR"]) {
        const parser = await changed("fluid_only.yaml", [
            ["mbs_model.yaml", modelText, modelText + rope + anchor + lock + copy],
            ["solver.yaml", "BARZILAI_BORWEIN", solver],
            ["solver.yaml", "1e-3", "2e-3"],
        ], false);
        const system = parser.createFsiSystem();
        if (solver === "SPARSE_LU") system.step(0.002);
        else {
            const initial = parser.cableNode(0, 0);
            for (let i = 0; i < 2; ++i) {
                assert.throws(() => system.step(0.002));
                assert.deepEqual(parser.cableNode(0, 0), initial);
            }
        }
    }

    const wetFrames = (await text("parser-fsi-wet-frames.yaml")).split(/^# case /m).slice(1);
    const wetRows = (await text("parser-fsi-wet-frames.csv")).trim().split("\n").map(line => line.split(",").map(Number));
    assert.equal(wetFrames.length, 4);
    assert.equal(wetRows.length, 80);
    let wetPeak = 0;
    for (const compiledQuirks of [false, true]) {
        for (const [test, entry] of wetFrames.entries()) {
            const name = entry.slice(0, entry.indexOf("\n"));
            const edits = [
                ["mbs_model.yaml", "      initial_angular_velocity: [0, 0, 1]\n", entry.slice(entry.indexOf("\n") + 1)],
                ["solver.yaml", "BARZILAI_BORWEIN", "SPARSE_LU"],
                ["solver.yaml", "1e-3", "2e-3"],
            ];
            if (name === "no_h5_point") edits.push(["tdpf_model.yaml", "  h5_reference_points:\n    - [0, 0, 0.25]\n", ""]);
            // The documented velocity is at REF. The spin contributes -0.025 m/s along X at the COM.
            if (name === "spin" && !compiledQuirks) edits.push(["mbs_model.yaml", "[0.1, 0, -0.2]", "[0.125, 0, -0.2]"]);
            const system = (await changed("fluid_only.yaml", edits, compiledQuirks)).createFsiSystem();
            const mass = system.massMatrix();
            let first;
            for (let step = 1; step <= 20; ++step) {
                const row = wetRows[test * 20 + step - 1];
                assert.equal(row.length, 21);
                assert.deepEqual(row.slice(0, 2), [test, step]);
                const state = system.step(0.002);
                if (step === 1) first = state;
                const { bodies: [b], loads: [{ force, torque }] } = state;
                const values = [...comState(b), ...force, ...torque];
                assert.equal(values.length, 19);
                values.forEach((x, j) => {
                    const y = row[j + 2], error = Math.abs(x - y);
                    const tol = j < 3 || (j >= 6 && j < 10) ? 1e-12 : 1e-9;
                    assert.ok(error < tol, name + " step/field " + [step, j, x, y]);
                    wetPeak = Math.max(wetPeak, error);
                });
            }
            system.reset();
            assert.deepEqual(system.massMatrix(), mass);
            assert.deepEqual(system.step(0.002), first);
        }
    }
    console.log("80 wet frame records in both modes, peak error", wetPeak);

    const [tensorBodies, ...tensorCases] = (await text("parser-fsi-inertia.yaml")).split(/^# case /m);
    const tensorRows = (await text("parser-fsi-inertia.csv")).trim().split("\n").map(line => line.split(",").map(Number));
    assert.equal(tensorCases.length, 7);
    assert.equal(tensorRows.length, 140);
    const oldBodies = modelText.slice(modelText.indexOf("  bodies:"), modelText.indexOf("    - name: floor"));
    let tensorPeak = 0;
    for (const compiledQuirks of [false, true]) {
        for (const [test, entry] of tensorCases.entries()) {
            const block = entry.slice(entry.indexOf("\n") + 1);
            const name = entry.slice(0, entry.indexOf("\n"));
            let model = name.endsWith(" spin") ? tensorBodies + block : block + tensorBodies;
            if (name === "moving spin" && !compiledQuirks) {
                // Undo the velocity of the COM offset for documented REF input.
                const z = -0.2 - 0.01 * Math.cos(Math.PI / 6);
                model = model.replace("[0.1, 0, -0.2]", "[0.085, 0.005, " + z + "]");
            }
            const wrapper = await changed("fluid_only.yaml", [
                ["mbs_model.yaml", oldBodies, model],
                ["solver.yaml", "BARZILAI_BORWEIN", "SPARSE_LU"],
                ["solver.yaml", "1e-3", "2e-3"],
            ], compiledQuirks);
            const system = wrapper.createFsiSystem();
            const initial = system.state();
            const mass = system.massMatrix();
            for (let i = 6; i < 12; ++i) for (let j = 0; j < 6; ++j) {
                assert.equal(mass[i][j], 0);
                assert.equal(mass[j][i], 0);
            }
            assert.equal(mass[9][10], -0.01);
            assert.equal(mass[9][11], 0.02);
            assert.equal(mass[11][10], 0.015);
            for (let step = 1; step <= 20; ++step) {
                const row = tensorRows[test * 20 + step - 1];
                const { bodies, loads } = system.step(0.002);
                // MBS order is payload first. Its spin is absolute, unlike the COM-local floating spin.
                const mbs = wrapper.multibodySystem().bodies;
                for (const [i, body] of bodies.entries()) {
                    const view = mbs[1 - i];
                    assert.deepEqual(view.position, body.position);
                    assert.deepEqual(view.velocity, body.velocity);
                    view.rotation.forEach((q, j) => assert.ok(Math.abs(q - body.rotation[j]) < 1e-12));
                    const [s, x, y, z] = body.rotation;
                    const [a, b, c] = body.angularVelocity;
                    const world = [
                        (1 - 2 * (y*y + z*z)) * a + 2 * (x*y - s*z) * b + 2 * (x*z + s*y) * c,
                        2 * (x*y + s*z) * a + (1 - 2 * (x*x + z*z)) * b + 2 * (y*z - s*x) * c,
                        2 * (x*z - s*y) * a + 2 * (y*z + s*x) * b + (1 - 2 * (x*x + y*y)) * c,
                    ];
                    view.angularVelocity.forEach((v, j) => assert.ok(Math.abs(v - world[j]) < 1e-12));
                }
                assert.equal(row.length, 34);
                assert.deepEqual(row.slice(0, 2), [test, step]);
                assert.deepEqual(loads[1], { force: [0, 0, 0], torque: [0, 0, 0] });
                const values = [...comState(bodies[0]), ...loads[0].force, ...loads[0].torque, ...comState(bodies[1])];
                assert.equal(values.length, 32);
                values.forEach((x, j) => {
                    const k = j >= 19 ? j - 19 : j;
                    const tol = block.includes("bushing_data:") ? mountLimits[k] : (k < 3 || (k >= 6 && k < 10) ? 1e-12 : 1e-9);
                    const y = row[j + 2], error = Math.abs(x - y);
                    assert.ok(error < tol, "inertia " + [test, step, j, x, y]);
                    tensorPeak = Math.max(tensorPeak, error);
                });
            }
            assert.deepEqual(system.reset(), initial);
        }
    }
    console.log("140 inertia records in both modes, peak error", tensorPeak);

    // The last two cases act on the wet sphere. The first eight act only on the dry payload.
    const loadCases = (await text("parser-fsi-body-loads.yaml")).split("---\n");
    const records = (await text("parser-fsi-body-loads.csv")).trim().split("\n").map(r => r.split(",").map(Number));
    assert.equal(loadCases.length, 10);
    assert.equal(records.length, 162);
    let loadIndex = 0, loadPeak = 0;
    for (const [test, spec] of loadCases.entries()) {
        const legacy = test === 6 || test === 7;
        const header = spec + "  bodies:\n    - name: payload\n      location: [0.3, 0, -0.2]\n      mass: 1\n" +
            "      inertia:\n        moments: [1, 1, 1]\n        products: [0, 0, 0]\n";
        const wrapper = await changed("fluid_only.yaml", [["mbs_model.yaml", "  bodies:\n", header]], legacy);
        const system = wrapper.createFsiSystem();
        const name = test % 2 ? "twist" : "push", command = test % 2 ? [-0.4, 0.25, 0.3] : [3, -4, 2];
        if (test < 4) assert.throws(() => system.setLoad(name, command));
        if (test === 4) system.setLoad("support", [0, 0, 1]);
        const control = system.step(0.002);
        system.reset();
        for (let step = 1; step <= (test < 8 ? 20 : 1); ++step) {
            const scale = ({ 1: 0.5, 4: 1, 9: -0.75, 14: 0 })[step];
            if (test >= 4 && scale !== undefined) {
                system.setLoad(name, command.map(x => scale * x));
                assert.throws(() => system.setLoad(name, [0, 0, NaN]));
                assert.throws(() => system.setLoad("missing", command));
                const prev = system.state();
                assert.throws(() => system.step(0));
                assert.deepEqual(system.state(), prev);
            }
            const { bodies, loads } = system.step(0.002);
            assert.deepEqual(loads[1], { force: [0, 0, 0], torque: [0, 0, 0] });
            if (step === 1) assert.deepEqual(loads, control.loads);
            const row = records[loadIndex++];
            assert.equal(row.length, 28);
            assert.deepEqual(row.slice(0, 2), [test, step]);
            for (const [id, b] of bodies.entries()) {
                // Compatibility mode also changes the radiation timestep and wave gravity.
                if (legacy && id === 0) continue;
                [...b.position, ...b.velocity, ...b.rotation, ...b.angularVelocity].forEach((x, j) => {
                    const y = row[2 + 13 * id + j], error = Math.abs(x - y);
                    const tol = (j >= 3 && j < 6) || j >= 10 ? 1e-9 : 1e-12;
                    assert.ok(error < tol, `load ${test} step ${step} body ${id} field ${j}: ${x} vs ${y}`);
                    loadPeak = Math.max(loadPeak, error);
                });
            }
        }
        if (test >= 4) {
            system.setLoad(name, command);
            system.reset();
            assert.deepEqual(system.step(0.002), control);
        }
    }
    assert.equal(loadIndex, records.length);
    console.log("162 body load records, peak error", loadPeak);

    const motorRows = (await text("parser-fsi-tdpf-motors.csv")).trim().split("\n").map(line => line.split(",").map(Number));
    assert.equal(motorRows.length, 246);
    let motorIndex = 0, motorPeak = 0;
    for (let test = 0; test < 18; ++test) {
        const kind = test % 6, controlled = test >= 6 && test < 12;
        const amp = [0.0001, 0.08, 30, 0.001, 1.5, 0.2][kind];
        const body = test < 12 ? "payload" : "ball";
        const point = test < 12 ? "[0.3, 0, -0.2]" : "[0.05, 0, 0.3]";
        const action = ["POSITION", "SPEED", "FORCE"][kind % 3];
        const fn = controlled ? "type: CONTROLLER" :
            `type: RAMP\n        intercept: ${kind % 3 === 0 ? 0 : amp}\n        slope: ${10 * amp}`;
        const header = `  motors:\n    - name: drive\n      type: ${kind < 3 ? "LINEAR" : "ROTATION"}\n` +
            `      body1: ${body}\n      body2: floor\n      location: ${point}\n      axis: [0, 0, 1]\n` +
            `      actuation_type: ${action}\n      actuation_function:\n        ${fn}\n` +
            "  bodies:\n    - name: payload\n      location: [0.3, 0, -0.2]\n      mass: 1\n" +
            "      inertia:\n        moments: [1, 1, 1]\n        products: [0, 0, 0]\n";
        const wrapper = await changed("fluid_only.yaml", [
            ["mbs_model.yaml", "  bodies:\n", header], ["fluid_only.yaml", "mbs_quiet.yaml", "mbs.yaml"],
            ["mbs.yaml", "fps: 25", "fps: 500"],
        ]);
        wrapper.setOutputDir("out");
        const system = wrapper.createFsiSystem();
        assert.throws(() => system.setActuation("drive", Infinity));
        assert.throws(() => system.setActuation("missing", amp));
        if (!controlled) assert.throws(() => system.setActuation("drive", amp));
        const first = system.step(0.002);
        system.reset();
        assert.deepEqual(wrapper.output(0), { mbs: 0, fluid: 0 });
        for (let step = 1; step <= (test < 12 ? 20 : 1); ++step) {
            if (controlled && [1, 5, 10, 15].includes(step)) {
                const factor = step === 5 ? 1 : step === 10 ? -0.5 : 0;
                system.setActuation("drive", factor * amp);
                assert.throws(() => system.step(-0.002));
            }
            const { bodies, loads } = system.step(0.002);
            assert.deepEqual(loads[1], { force: [0, 0, 0], torque: [0, 0, 0] });
            const row = motorRows[motorIndex++];
            assert.equal(row.length, 31);
            assert.equal(wrapper.output(step / 500).mbs, step);
            const output = new TextDecoder().decode(wrapper.outputFiles().mbs.bytes);
            const frames = output.split("motor 1 'drive'\n").slice(1);
            assert.equal(frames.length, step + 1);
            const values = frames[step].split("\n").slice(0, 2)
                .flatMap(line => line.split(":")[1].trim().split(/\s+/)).map(Number);
            assert.equal(values.length, 3);
            values.forEach((x, k) => {
                const y = row[28 + k];
                assert.ok(Math.abs(x - y) <= 1e-9 + 5e-6 * Math.abs(y),
                    `motor ${test} step ${step} output ${k}: ${x} vs ${y}`);
            });
            assert.deepEqual(row.slice(0, 2), [test, step]);
            for (const [id, b] of bodies.entries()) {
                [...b.position, ...b.velocity, ...b.rotation, ...b.angularVelocity].forEach((x, j) => {
                    const y = row[2 + 13 * id + j], error = Math.abs(x - y);
                    const tolerance = (j >= 3 && j < 6) || j >= 10 ? 1e-9 : 1e-12;
                    assert.ok(error < tolerance, `motor ${test} step ${step} body ${id} field ${j}: ${x} vs ${y}`);
                    motorPeak = Math.max(motorPeak, error);
                });
            }
        }
        system.reset();
        assert.deepEqual(system.step(0.002), first);
    }
    assert.equal(motorIndex, 246);
    console.log("246 TDPF motor records, peak error", motorPeak);

    for (const count of [63, 64]) {
        let block = "  bodies:\n";
        for (let i = 0; i < count; ++i) {
            block += `    - name: payload_${i}\n      location: [0, 0, 1]\n      mass: 1\n` +
                "      inertia:\n        moments: [1, 1, 1]\n        products: [0, 0, 0]\n";
        }
        const wrapper = await changed("fluid_only.yaml", [["mbs_model.yaml", "  bodies:\n", block]]);
        if (count === 63) assert.equal(wrapper.createFsiSystem().state().bodies.length, 64);
        else assert.throws(() => wrapper.createFsiSystem(), /too many bodies/);
    }

    // Compare ChOutputASCII reaction frames to the independent C++ solve
    // in parser-fsi-reactions.sh. The same loads drive both multibody systems.
    for (const [kinds, counts, extra] of [
        [["LOCK", "REVOLUTE", "PRISMATIC"], [6, 5, 5], false],
        [["SPHERICAL", "CYLINDRICAL", "POINT_LINE", "POINT_PLANE", "UNIVERSAL"], [3, 4, 2, 1, 4], true],
    ]) {
        const rows = (await text(extra ? "parser-fsi-joints.csv" : "parser-fsi-reactions.csv")).trim().split("\n");
        const loads = (await text(extra ? "parser-fsi-joint-loads.txt" : "parser-fsi-loads.txt"))
            .trim().split("\n").slice(extra ? 0 : 1);
        assert.equal(rows.length, kinds.length * 40);
        assert.equal(loads.length, rows.length);
        for (let test = 0; test < kinds.length * 2; ++test) {
            const kind = kinds[test % kinds.length];
            const [a, b] = test < kinds.length ? ["ball", "floor"] : ["floor", "ball"];
            const axes = kind === "UNIVERSAL" ? "axis1: [1, 0, 0]\n      axis2: [0, 1, 0]" : "axis: [0, 0, 1]";
            const block = `  joints:\n    - name: guide\n      type: ${kind}\n      body1: ${a}\n      body2: ${b}\n` +
                `      location: [0.1, 0, 0.3]\n      ${axes}\n  bodies:\n`;
            const wrapper = await changed("fluid_only.yaml", [
                ["mbs_model.yaml", "  bodies:\n", block], ["fluid_only.yaml", "mbs_quiet.yaml", "mbs.yaml"],
                ["mbs.yaml", "fps: 25", "fps: 500"],
            ]);
            wrapper.setOutputDir("run");
            const system = wrapper.createFsiSystem();
            assert.deepEqual(wrapper.output(0), { mbs: 0, fluid: 0 });
            for (let step = 1; step <= 20; ++step) {
                const { loads: fluid, bodies } = system.step(0.002);
                const { force, torque } = fluid[0];
                const row = rows[20 * test + step - 1].split(",").map(Number);
                assert.equal(row.length, extra ? 33 : 20);
                assert.deepEqual(row.slice(0, 2), [test, step]);
                if (extra) {
                    const [b] = bodies;
                    [...b.position, ...b.velocity, ...b.rotation, ...b.angularVelocity].forEach((x, j) => {
                        const y = row[20 + j], tolerance = (j >= 3 && j < 6) || j >= 10 ? 1e-9 : 1e-12;
                        assert.ok(Math.abs(x - y) < tolerance, `${kind} case ${test} step ${step} field ${j}: ${x} vs ${y}`);
                    });
                }
                const expected = loads[20 * test + step - 1].split(" ").map(Number);
                [...force, ...torque].forEach((value, i) => assert.ok(Math.abs(value - expected[i]) < 1e-9));
                if (step === 1) assert.throws(() => system.step(0));
                assert.equal(wrapper.output(step / 500).mbs, step);
            }
            system.reset();
            assert.equal(wrapper.output(21 / 500).mbs, 21);
            const file = new TextDecoder().decode(wrapper.outputFiles().mbs.bytes);
            if (extra) {
                // Replace the wrapper links after reset to exercise the direct Wasm link codes as well.
                const frame = { position: [0.1, 0, 0.3], rotation: [1, 0, 0, 0] };
                const direct = ["spherical", "cylindrical", "pointLine", "pointPlane", "universal"][test % kinds.length];
                system.links([{ kind: direct, body1: a === "ball" ? 0 : null, body2: b === "ball" ? 0 : null,
                    frame1: frame, frame2: frame }]);
                const [ball] = system.step(0.002).bodies;
                const row = rows[20 * test].split(",").map(Number);
                [...ball.position, ...ball.velocity, ...ball.rotation, ...ball.angularVelocity].forEach((x, j) =>
                    assert.ok(Math.abs(x - row[20 + j]) < 1e-9));
            }
            const frames = file.split("Joint 1 'guide'\n").slice(1);
            assert.equal(frames.length, 22);
            frames.forEach((frame, step) => {
                const actual = guideOutput(frame);
                assert.equal(actual.length, 12 + counts[test % kinds.length]);
                if (!step || step === 21) return assert.ok(actual.slice(0, 12).every(x => x === 0));
                const row = rows[20 * test + step - 1].split(",").map(Number);
                actual.forEach((x, k) => {
                    const y = row[k + 2], bound = (k < 12 ? 1e-9 : 1e-12) + 5e-6 * Math.abs(y);
                    assert.ok(Math.abs(x - y) <= bound, `case ${test} step ${step} col ${k}: ${x} vs ${y}`);
                });
            });
        }
    }

    // Off-axis ChLinkTSDA under compression or tension, including signed preload.
    const springRows = (await text("parser-fsi-springs.csv")).trim().split("\n");
    const springLoads = (await text("parser-fsi-spring-loads.txt")).trim().split("\n");
    assert.equal(springRows.length, 90);
    assert.equal(springLoads.length, 90);
    const spring = law => changed("fluid_only.yaml", [["mbs_model.yaml", "  bodies:\n",
        "  tsdas:\n    - name: s\n      type: TSDA\n      body1: ball\n      body2: floor\n" +
        "      point1: [0.05, 0.1, 0.3]\n      point2: [0.3, 0.1, -0.2]\n" + law + "  bodies:\n"]]);
    const limits = (min, max) => `      minimum_length: ${min}\n      maximum_length: ${max}\n`;
    const linear = (rest, preload, damping) =>
        `      free_length: ${rest}\n      spring_coefficient: 900\n      preload: ${preload}\n` +
        (damping ? "      damping_coefficient: 40\n" : "");
    const reversed = await spring(linear(0.4, 0, true) + limits(0.9, 0.1));
    assert.throws(() => reversed.createFsiSystem(), /invalid force law/);
    await assert.rejects(spring("      damping_curve_data: [[0, 1], [0, 2]]\n"), /point already exists/);
    const badMap = await spring("      deformation: [1, 0]\n      map_data: [[-1, -10, 20], [1, 10, 40]]\n");
    assert.throws(() => badMap.createFsiSystem(), /invalid force law/);
    const laws = [linear(0.4, 0, true), linear(0.65, 0, false), linear(0.4, 25, true), linear(0.65, -15, false)];
    const stopped = [limits(0.56, 0.9), limits(0.1, 0.558), limits(0.1, 0.9), limits(0.5585, 0.9)];
    const k = "      spring_curve_data: [[-0.2, -250], [-0.05, -35], [0, 0], [0.08, 60], [0.2, 280]]\n";
    const c = "      damping_curve_data: [[-0.4, -40], [-0.1, -6], [0, 0], [0.1, 4], [0.4, 27]]\n";
    const degressive = "      damping_coefficient: 80\n      degressivity_compression: 2\n      degressivity_expansion: 4\n";
    const other = "    - name: other\n      type: TSDA\n      body1: floor\n      body2: ball\n" +
        "      point1: [0.3, 0.1, 0.8]\n      point2: [0.05, 0.1, 0.3]\n";
    const combined = "      free_length: 0.43\n      preload: -8\n" + k + c + limits(0.5585, 0.9) + other + degressive;
    const map = "      free_length: 0.4\n      preload: 7\n      deformation: [0.4, 0.55, 0.7]\n" +
        "      map_data: [[-1, -70, -20, 10], [0, -30, 0, 40], [1, -10, 20, 80]]\n";
    const outside = "      preload: 7\n      deformation: [0.25, 0.5]\n      map_data: [[0, -30, 15], [0.5, -10, 70]]\n";
    const cases = [...laws, ...laws.map((law, i) => law + stopped[i]),
        "      free_length: 0.65\n      preload: 12\n" + k, c, degressive, combined, combined, map, outside,
        map + limits(0.56, 0.9), map + limits(0.1, 0.558)];
    let sample = 0;
    for (const [test, law] of cases.entries()) {
        const system = (await spring(law)).createFsiSystem();
        const h = test === 12 ? 0.0005 : test === 11 ? 0.001 : 0.002;
        let first;
        for (let step = 1; step <= (test === 12 ? 10 : 5); ++step) {
            const state = system.step(h);
            first ??= state;
            const { force, torque } = state.loads[0];
            const index = sample++;
            const expected = springLoads[index].split(" ").map(Number);
            [...force, ...torque].forEach((x, i) => assert.ok(Math.abs(x - expected[i]) < 1e-9));
            const row = springRows[index].split(",").map(Number);
            assert.equal(row.length, 15);
            assert.deepEqual(row.slice(0, 2), [test, step]);
            const b = state.bodies[0];
            [...b.position, ...b.velocity, ...b.rotation, ...b.angularVelocity].forEach((x, i) => {
                const tol = (i >= 3 && i <= 5) || i >= 10 ? 1e-9 : 1e-12;
                assert.ok(Math.abs(x - row[i + 2]) < tol, `case ${test} step ${step} col ${i}: ${x} vs ${row[i+2]}`);
            });
        }
        system.reset();
        assert.deepEqual(system.step(h), first);
    }

    // Six ChLinkMotor variants on the immersed sphere of parser-fsi-motors.sh.
    for (const controlled of [false, true]) {
        const file = controlled ? "parser-fsi-commands.csv" : "parser-fsi-motors.csv";
        const rows = (await text(file)).trim().split("\n").map(r => r.split(",").map(Number));
        const [kinds, steps] = controlled ? [8, 5] : [6, 3];
        assert.equal(rows.length, kinds * steps);
        const model = "motor_model.yaml";
        const motors = scenes[model].slice(scenes[model].indexOf("  motors:"));
        for (const [kind, amplitude] of [0.0001, 0.08, 30, 0.001, 1.5, 0.2, 30, 0.2].slice(0, kinds).entries()) {
            const params = kind === 6
                ? "FORCE\n      body: ball\n      local_load: false\n      point: [0, 0, 0]\n      local_point: true"
                : "TORQUE\n      body: ball\n      local_load: true";
            const p = await changed("motor.yaml", kind < 6 ? [
                [model, "LINEAR", kind < 3 ? "LINEAR" : "ROTATION"],
                [model, "POSITION", ["POSITION", "SPEED", "FORCE"][kind % 3]],
                controlled ? [model, "SINE", "CONTROLLER"] : [model, "0.0001", String(amplitude)],
            ] : [[model, motors, `  load_controllers:\n    - name: push\n      type: ${params}\n`]]);
            const s = p.createFsiSystem();
            s.setCompiledQuirks(controlled);
            assert.throws(() => s.setActuation("push", 1));
            assert.throws(() => s.setLoad("drive", [0, 0, 0]));
            assert.throws(() => s.setActuation("drive", Infinity));
            assert.throws(() => s.setLoad("push", [0, 0, NaN]));
            if (!controlled) assert.throws(() => s.setActuation("drive", 1));
            for (let step = 0; step < steps; ++step) {
                if (controlled && step !== 3) {
                    const value = [0, amplitude, -0.5 * amplitude, 0, 0][step];
                    if (kind < 6) s.setActuation("drive", value);
                    else s.setLoad("push", [0, 0, value]);
                }
                s.step();
                const { time, stepCfd, stepMbd, bodies: [ball] } = s.state();
                assert.deepEqual([stepCfd, stepMbd], [1e-4, 1e-4]);
                const actual = [time, ball.position[2], ball.velocity[2], ball.rotation[3], ball.angularVelocity[2], ball.force[2]];
                const row = rows[steps * kind + step];
                assert.equal(row.length, 8);
                assert.deepEqual(row.slice(0, 2), [kind, step + 1]);
                actual.forEach((x, j) => {
                    const bound = [1e-15, 1e-10, 1e-8, 1e-10, 1e-8, 1e-6][j];
                    assert.ok(Math.abs(x - row[j + 2]) < bound, `kind ${kind} step ${step} col ${j}: ${x} vs ${row[j + 2]}`);
                });
            }
            if (kind === 6) {
                // Immediate force in the default mode contributes an extra 100 µs of impulse.
                const fresh = p.createFsiSystem();
                fresh.step();
                fresh.setLoad("push", [0, 0, amplitude]);
                fresh.step();
                const vz = fresh.state().bodies[0].velocity[2];
                assert.ok(Math.abs(vz - rows[steps * kind + 1][4] - amplitude * 1e-4 / 3.5) < 1e-8);
            }
            if (kind === 0) {
                const before = s.state();
                assert.throws(() => s.step(10));
                assert.deepEqual(s.state(), before);
            }
        }
    }

    // The free ball in parser-fsi-motors.sh's gravity controls integrates only gravity.
    for (const [base, nested] of [[-9.81, -5], [-3, -7], [-3, -3]]) {
        for (const amplitude of [null, 0, 2]) {
            let simulation = `time_step: 1e-3
  gravity: [0, 0, ${base}]`;
            if (amplitude !== null) simulation += `
  frame_acceleration:
    direction: [1, 0, 0]
    function:
      type: SINE
      amplitude: ${amplitude}
      frequency: 0.5
      phase: 90`;
            const p = await changed("neither.yaml", [
                ["neither.yaml", "time_step: 1e-3", simulation],
                ["sph_quiet.yaml", "0, 0, -5", `0, 0, ${nested}`],
            ]);
            const s = p.createFsiSystem();
            const v = [0.1, 0, -0.2];
            near(p.multibodySystem().bodies[0].velocity, v);
            for (let step = 0; step < 2; step++) {
                s.step(1e-3);
                v[0] -= 1e-3 * (amplitude ?? 0) * Math.cos(Math.PI * step * 1e-3);
                v[2] += 1e-3 * base;
                near(p.multibodySystem().bodies[0].velocity, v);
            }
        }
    }

    // Scene 6 of fsi-coupling.csv supplies gravity before each C++ step.
    // With no coupled bodies the free ball only accelerates under gravity.
    const frame = `time_step: 1e-3
  gravity: [0.5, -0.3, -9]
  frame_acceleration:
    direction: [1, 1, 0]
    function:
      type: SINE
      amplitude: 2
      frequency: 3
      phase: 22.91831180523293
      shift: 0.5`;
    const parser = await changed("neither.yaml", [["neither.yaml", "time_step: 1e-3", frame]]);
    const system = parser.createFsiSystem();
    const velocity = [0.1, 0, -0.2];
    let seen = 0;
    for (const line of (await text("fsi-coupling.csv")).trim().split("\n")) {
        const row = line.split(",");
        if (row[0] !== "6" || row[1] === "0" || row[2] !== "0") continue;
        system.step(1e-3);
        for (let i = 0; i < 3; i++) velocity[i] += 1e-3 * Number(row[31 + i]);
        near(parser.multibodySystem().bodies[0].velocity, velocity);
        seen++;
    }
    assert.equal(seen, 20);

    const bodyEntry = "    - name: ball\n      shapes:\n        - type: SPHERE\n          location: [0, 0, 0]\n          radius: 0.12\n";
    // #742. Reject a compound with an unsupported shape in either order.
    const hull = "        - type: HULL\n          filename: cube.obj\n";
    const sphereShape = "        - type: SPHERE\n          location: [0, 0, 0.01]\n          radius: 0.1\n";
    for (const pair of [hull + sphereShape, sphereShape + hull]) {
        const p = await changed("both.yaml", [["both.yaml", sphereShape, pair]]);
        assert.throws(() => p.createFsiSystem(), /hull/);
    }
    const mass = "      mass: 3.5\n";
    const joint = kind => `  joints:\n    - name: guide\n      type: ${kind}\n      body1: ball\n      body2: floor\n` +
        "      location: [0.05, 0, 0.3]\n      axis: [0, 0, 1]\n  bodies:\n";
    for (const [name, edits, reason] of [
        ["meshes.yaml", [], /FSI FEA meshes need an SPH fluid/],
        ["shaken.yaml", [], /a frame acceleration needs an SPH fluid/],
        ["unset.yaml", [], /Unsupported/],
        ["fluid_only.yaml", [["fluid_only.yaml", bodyEntry, bodyEntry.repeat(2)]], /must be named once/],
        ["fluid_only.yaml", [["mbs_model.yaml", "      fixed: true\n      inertia:\n        moments: [1, 1, 1]\n        products: [0, 0, 0]",
            "      inertia:\n        moments: [1, 1, 1]\n        products: [2, 0, 0]"]], /invalid mass or inertia/],
        ["fluid_only.yaml", [["fluid_only.yaml", "time_step: 2e-3", "time_step: 0"]], /step must be positive/],
        ["fluid_only.yaml", [["mbs_model.yaml", "  bodies:\n", joint("SPHERICAL")
            .replace("axis: [0, 0, 1]", "bushing_data:\n        stiffness_linear: 100\n        damping_linear: 1\n        stiffness_rotational: 20\n        damping_rotational: 1")]], /bushing/],
    ]) {
        const p = await changed(name, edits);
        assert.throws(() => p.createFsiSystem(), reason, name);
        assert.throws(() => p.multibodySystem(), /not created/);
        assert.throws(() => p.output(0), /not created/);
    }
    const unset = await fluid("scenes/sph_unset.yaml");
    assert.throws(() => unset.create(), /Missing zero_height/);
    const p = await changed("fluid_only.yaml", [["mbs_model.yaml", "  bodies:\n", joint("PRISMATIC")],
        ["fluid_only.yaml", "mbs_quiet.yaml", "mbs.yaml"]]);
    p.setOutputDir("run");
    const s = p.createFsiSystem();
    assert.deepEqual(p.output(0), { mbs: 0, fluid: 0 });
    for (let i = 0; i < 20; i++) s.step(2e-3);
    assert.deepEqual(p.output(1), { mbs: 1, fluid: 1 });
    assert.deepEqual(p.info().frames, { mbs: 2, fluid: 2 });
    const [x, y] = p.multibodySystem().bodies[0].position;
    assert.ok(Math.abs(x - 0.05) < 1e-3 && Math.abs(y) < 1e-3);
    const state = s.state();
    for (const h of [0, -1, NaN, 1e300]) assert.throws(() => s.step(h), `${h}`);
    assert.deepEqual(s.state(), state);
    const missing = await wrapper("scenes/fluid_only.yaml", { data: {} });
    assert.throws(() => missing.createFsiSystem(), /file not found/);
    await assert.rejects(async () => wrapper("scenes/absent.yaml"));

    const sph = await fluid("scenes/sph.yaml"), tdpf = await fluid("scenes/tdpf.yaml");
    assert.throws(() => sph.create(1), /from a wrapper/);
    assert.equal(tdpf.create().bodies, 1);
    assert.throws(() => tdpf.create(0));
    assert.throws(() => tdpf.create(65));
    // 8 MiB of data are kept, and one byte more is refused.
    const big = await fluid("scenes/tdpf.yaml", { data: { ...data, "other.bin": new Uint8Array(8 * 1024 * 1024 - h5.length) } });
    big.create();
    assert.ok(big.memoryBytes() < 96 * 1024 * 1024, `${big.memoryBytes()}`);
    console.log(`largest data: ${(big.memoryBytes() / 2 ** 20).toFixed(1)} MiB of memory`);
    await assert.rejects(async () => fluid("scenes/tdpf.yaml", { data: { ...data, "other.bin": new Uint8Array(8 * 1024 * 1024 - h5.length + 1) } }),
        /8 MiB/);
    const both = await wrapper("scenes/both.yaml");
    assert.throws(() => both.setOutputDir("d".repeat(4096)));
    assert.equal(both.settings().outputDir, (await wrapper("scenes/both.yaml")).settings().outputDir);
    both.setOutputDir("d".repeat(4090));
    // A phase with visualization is drawn, and the images of the wrapper go to a folder of their own.
    const shown = await changed("both.yaml", [["mbs.yaml", "simulation:\n  end_time: 1\n",
        "simulation:\n  end_time: 1\nvisualization:\n  type: PRIMITIVES\n  render_fps: 50\n"]]);
    assert.equal(shown.info().visualizationEnabled, true);
    assert.deepEqual(shown.setOutputDir("run").create, ["run/images", "run/mbs", "run/fluid"]);
}
console.log(`${count} files, ${values} arguments, largest error ${worst}`);

// The same rotated OBJ through the parser and the direct SPH wrapper.
{
    const obj = scenes["cuboid.obj"], yaml = scenes["mesh.yaml"];
    const files = { ...scenes, "scenes/./cuboid.obj": obj };
    const parser = await createFsiYamlParser(source, yaml, files, "scenes");
    const direct = await createSphFsiFromYaml(source, yaml, files, { reference: "scenes" });
    const rows = (await text("parser-fsi-mesh.csv")).trim().split("\n").map(line => line.split(",").map(Number));
    const order = (a, b) => {
        for (let i = 0; i < 3; ++i) {
            const delta = Math.round(a[i] * 1e9) - Math.round(b[i] * 1e9);
            if (delta) return delta;
        }
        return 0;
    };
    for (const system of [parser.createFsiSystem(), direct]) {
        const state = system.state();
        for (const [group, code] of [[0, -1], [1, 1]]) {
            const wanted = rows.filter(r => r[0] === group).map(r => r.slice(1)).sort(order);
            const actual = state.markers.filter(m => m.code === code).map(m => m.position).sort(order);
            assert.equal(actual.length, wanted.length);
            actual.forEach((p, i) => near(p, wanted[i]));
        }
    }
    for (const bad of ["bad obj", obj.split("f 1 2")[0]]) {
        const parts = { ...files, "scenes/./cuboid.obj": bad };
        const broken = await createFsiYamlParser(source, yaml, parts, "scenes");
        assert.throws(() => broken.createFsiSystem(), /mesh/);
        await assert.rejects(createSphFsiFromYaml(source, yaml, parts, { reference: "scenes" }), /mesh/);
    }
}

// Compound closed OBJ + sphere, using the same absolute limits as compound_mesh_exchange.
{
    const rows = (await text("parser-fsi-compound.csv")).trim().split("\n").map(row => row.split(",").map(Number));
    assert.equal(rows.length, 40);
    for (const compiledQuirks of [false, true]) {
        for (const [group, rates] of ["moving", "both", "linear", "spin", "rest", "tensor", "rotated"].entries()) {
            let model = scenes["mbs_model.yaml"];
            if (rates === "tensor" || rates === "rotated") {
                model = model.replace("products: [0, 0, 0]", "products: [0.001, 0.002, -0.003]");
                if (rates === "rotated") model = model.replace("    - name: ball\n", "    - name: ball\n      com:\n        orientation: [45, 0, 0]\n");
            } else if (rates !== "moving") model = model.replace("    - name: ball\n", "    - name: ball\n      fixed: true\n");
            if (rates === "spin" || rates === "rest") model = model.replace(/ +initial_linear_velocity:.*\n/, "");
            if (rates === "linear" || rates === "rest") model = model.replace(/ +initial_angular_velocity:.*\n/, "");
            const files = { ...scenes, "scenes/./cuboid.obj": scenes["cuboid.obj"], "mbs_model.yaml": model };
            const wrapper = scenes[rates === "rotated" ? "centered.yaml" : "compound.yaml"];
            const parser = await createFsiYamlParser(source, wrapper, files, "scenes", { compiledQuirks });
            parser.setOutputDir("run");
            const system = parser.createFsiSystem();
            rows.slice(5 * group, 5 * (group + 1)).forEach((row, i) => {
                system.step();
                const { time, fluid, bodies: [b] } = system.state();
                assert.equal(row.length, 23);
                const mbs = parser.multibodySystem().bodies[b.id];
                assert.deepEqual(mbs.rotation, b.rotation);
                assert.deepEqual(mbs.angularVelocity, b.angularVelocity);
                if (i === 0) {
                    parser.output(time);
                    const text = new TextDecoder().decode(parser.outputFiles().mbs.bytes);
                    const com = text.split("'ball'\n")[1].split("\n")[0].split("|")[1].trim().split(/\s+/).map(Number);
                    assert.equal(com.length, 4);
                    // The ASCII writer uses six significant digits.
                    com.forEach((x, j) => assert.ok(Math.abs(x - row[4 + j]) <= 5e-7));
                }
                assert.deepEqual(row.slice(0, 3), [i + 1, system.numBce(b.id), fluid]);
                assert.ok(Math.abs(row[3] - time) < 1e-15);
                let index = 4;
                for (const [v, limit] of [[b.rotation, 1e-10], [b.position, 1e-10], [b.velocity, 1e-8],
                    [b.angularVelocity, 1e-8], [b.force, 1e-6], [b.torque, 1e-6]]) {
                    for (const x of v) {
                        const expected = row[index++];
                        assert.ok(Math.abs(x - expected) < limit, `row ${i}: ${x} vs ${expected}`);
                    }
                }
            });
        }
    }
}

// Conflicting child frame accelerations are inert with and without an outer frame.
{
    const rows = (await text("parser-fsi-compound.csv")).trim().split("\n").map(line => line.split(",").map(Number));
    const frame = (yaml, axis, value) => yaml.replace("simulation:\n",
        `simulation:\n  frame_acceleration:\n    direction: [${axis}]\n    function:\n      type: CONSTANT\n      value: ${value}\n`);
    const files = { ...scenes, "scenes/./cuboid.obj": scenes["cuboid.obj"],
        "mbs.yaml": frame(scenes["mbs.yaml"], "0, 1, 0", 4),
        "sph.yaml": frame(scenes["sph.yaml"].replace("0, 0, -5", "0, 0, -9"), "0, 0, 1", 3) };
    assert.equal((await parseMbsYaml(source, scenes["mbs.yaml"], files)).name, "Falling ball");
    await assert.rejects(parseMbsYaml(source, files["mbs.yaml"], files), /frame_acceleration/);
    const tdpf = async child => {
        const parser = await createFsiYamlParser(source, scenes["fluid_only.yaml"],
            { ...scenes, "mbs_quiet.yaml": child }, "scenes", { data });
        const s = parser.createFsiSystem();
        s.step(2e-3);
        return s.state();
    };
    const quiet = scenes["mbs_quiet.yaml"];
    assert.deepEqual(await tdpf(quiet), await tdpf(frame(quiet, "0, 1, 0", 4)));

    const wrapper = scenes["compound.yaml"];
    for (const [yaml, block] of [[wrapper, rows.slice(0, 5)], [frame(wrapper, "1, 0, 0", 2), rows.slice(35)]]) {
        const systems = [await createSphFsiFromYaml(source, yaml, files, { reference: "scenes" })];
        for (const compiledQuirks of [false, true]) {
            const parser = await createFsiYamlParser(source, yaml, files, "scenes", { compiledQuirks });
            systems.push(parser.createFsiSystem());
        }
        for (const system of systems) {
            for (const row of block) {
                system.step();
                const b = system.state().bodies[0];
                for (const [v, start, limit] of [[b.position, 8, 1e-10], [b.velocity, 11, 1e-8], [b.force, 17, 1e-6]]) {
                    v.forEach((x, i) => assert.ok(Math.abs(x - row[start + i]) < limit, `${x} vs ${row[start + i]}`));
                }
            }
        }
    }
}

// Host ChParserFsiYAML cable, same absolute SI limits as cable_exchange.
{
    let rows = (await text("parser-fsi-cable.csv")).trim().split("\n").map(line => line.split(",").map(Number));
    assert.equal(rows.length, 384);
    let start = 0;
    async function replay(yaml, checked, files, cables = 1, subset = false, options = {}) {
        const parser = await createFsiYamlParser(source, yaml, files, "scenes", options);
        if (subset) parser.setOutputDir("run");
        const system = parser.createFsiSystem();
        const group = subset ? 4 : cables > 1 ? cables : Number(checked);
        for (let step = 0; step <= 5; ++step) {
            if (step) system.step();
            const { markers, fluid } = system.state();
            const count = markers.filter(m => m.code > 0).length;
            const nodes = system.nodes();
            assert.equal(nodes.length, subset ? 4 : 2 * cables + 1);
            nodes.forEach(({ position, velocity, force }, j) => {
                const row = rows[start + (2 * cables + 1) * step + j];
                assert.deepEqual(row.slice(0, 5), [group, step, j, count, fluid]);
                [position, velocity, force].forEach((v, k) => v.forEach((got, i) => {
                    const expected = row[5 + 3 * k + i];
                    assert.ok(Math.abs(got - expected) < [1e-12, 1e-9, 1e-7][k], `step ${step} node ${j}: ${got} vs ${expected}`);
                }));
            });
            if (subset) {
                // The unregistered beam has no FSI nodes. Read its free end from ChOutputASCII.
                assert.equal(parser.output(step / 10000).mbs, step);
                const frames = new TextDecoder().decode(parser.outputFiles().mbs.bytes).split("FEA node 1 'cable'\n");
                assert.equal(frames.length, step + 2);
                const values = frames.at(-1).split("\n").slice(0, 2)
                    .flatMap(line => line.split(":")[1].trim().split(/\s+/)).filter(x => x !== "|").map(Number);
                assert.equal(values.length, 9);
                const row = rows[start + 5 * step + 4];
                assert.deepEqual(row.slice(0, 5), [5, step, 0, count, fluid]);
                values.forEach((x, k) => {
                    const y = row[k + 5];
                    // ChOutputASCII prints six significant digits.
                    const bound = (k >= 3 && k < 6 ? 1e-9 : 1e-12) + 5e-6 * Math.abs(y);
                    assert.ok(Math.abs(x - y) <= bound, `uncoupled step ${step}: ${x} vs ${y}`);
                });
            }
        }
        const before = system.nodes();
        assert.throws(() => system.step(1e9));
        assert.deepEqual(system.nodes(), before);
    }
    const base = scenes["cable.yaml"];
    // Both cold Krylov requests use the coupled ANCF solve. Replay the
    // first STAR case without advancing the offset in the C++ table.
    await replay(base, false, {
        ...scenes,
        "cable_mbs_solver.yaml": scenes["cable_mbs_solver.yaml"].replace("MINRES", "GMRES"),
    });
    await assert.rejects(createFsiYamlParser(source, base.replace("STAR", "UNKNOWN"), scenes, "scenes"));
    for (const pattern of ["STAR", "FULL"]) {
        const files = { ...scenes };
        if (pattern === "FULL") {
            files["cable_mbs_model.yaml"] = files["cable_mbs_model.yaml"].replace("diameter: 0.02", "diameter: 0.15");
        }
        for (const remove of [false, true]) {
            for (const checked of [false, true]) {
                if (pattern === "FULL" && !remove && checked) {
                    const defaults = base.split("\n").filter(line => !/bce_pattern_1D:|remove_center:|check_embedded:/.test(line));
                    await replay(defaults.join("\n"), checked, files);
                }
                const yaml = base.replace("STAR", pattern)
                    .replace("remove_center: false", `remove_center: ${remove}`)
                    .replace("check_embedded: false", `check_embedded: ${checked}`);
                await replay(yaml, checked, files);
                start += 18;
            }
        }
        if (pattern === "FULL") {
            for (const mode of ["NONE", "AVERAGE"]) {
                const yaml = scenes["cable_shaking.yaml"].replace("node_directions: NONE", `node_directions: ${mode}`);
                await replay(yaml, true, files);
                start += 18;
            }
        }
    }
    for (const [name, cables] of [["pair.yaml", 2], ["trio.yaml", 3], ["subset.yaml", 2]]) {
        for (const mode of ["NONE", "AVERAGE"]) {
            const yaml = scenes[name].replace("node_directions: NONE", `node_directions: ${mode}`);
            await replay(yaml, false, scenes, cables, name === "subset.yaml");
            if (name === "subset.yaml") {
                for (const before of ["    - name: port", "    - name: short", "simulation:"]) {
                    const mixed = yaml.replace(before, "    - name: missing\n" + before);
                    const desc = await describeMbsYaml(source, "fsi", name, mixed, scenes, "scenes", compiled);
                    assert.ok(desc.notes.some(note => note.includes("No FEA mesh with name 'missing'")));
                    await replay(mixed, false, scenes, cables, true, compiled);
                }
            }
            start += 6 * (2 * cables + 1);
        }
    }
    for (const [name, from, to] of [
        ["pair.yaml", "name: short", "name: cable"],
        ["pair.yaml", "fsi_meshes:", "fsi_meshes:\n    - name: cable"],
        ["pair_model.yaml", "[0.12, 0, 0.06]", "[0, 0, 0.06]"],
        ["trio.yaml", "name: cable", "name: short"],
        ["trio.yaml", "name: cable", "name: missing"],
        ["trio_model.yaml", "[-0.12, 0, 0.06]", "[0.12, -0.0, 0.06]"],
    ]) {
        const files = { ...scenes, [name]: scenes[name].replace(from, to) };
        const wrapper = name.startsWith("pair") ? "pair.yaml" : "trio.yaml";
        const invalid = await createFsiYamlParser(source, files[wrapper], files, "scenes");
        assert.throws(() => invalid.createFsiSystem(), /FSI meshes/);
        assert.throws(() => invalid.multibodySystem(), /not created/);
    }
    assert.equal(start, rows.length);
    for (const setting of ["max_iterations: 0", "max_iterations: -1", "max_iterations: 100001",
        "max_iterations: 2000\n  warm_start: true", "tolerance: -1"]) {
        const key = setting.startsWith("tolerance") ? "tolerance: 1e-12" : "max_iterations: 2000";
        const solver = scenes["cable_mbs_solver.yaml"].replace(key, setting);
        const invalid = await createFsiYamlParser(source, base, { ...scenes, "cable_mbs_solver.yaml": solver }, "scenes");
        assert.throws(() => invalid.createFsiSystem(), /SPH cables require/);
        assert.throws(() => invalid.multibodySystem(), /not created/);
    }
    rows = (await text("parser-fsi-cable-krylov.csv")).trim().split("\n").map(line => line.split(",").map(Number));
    assert.equal(rows.length, 288);
    start = 0;
    for (const step of ["1e-4", "5e-5"]) {
        for (const method of ["MINRES", "GMRES"]) {
            for (const iterations of [2000, 1]) {
                for (const diagonal of [true, false]) {
                    const solver = scenes["cable_mbs_solver.yaml"].replace("MINRES", method)
                        .replace("max_iterations: 2000", `max_iterations: ${iterations}`)
                        .replace("enable_diagonal_preconditioner: true", `enable_diagonal_preconditioner: ${diagonal}`);
                    await replay(base.replace("1e-4", step), false, { ...scenes, "cable_mbs_solver.yaml": solver });
                    start += 18;
                }
            }
        }
    }
    assert.equal(start, rows.length);
    const absent = base.replace("name: cable", "name: absent");
    const directOptions = { ...compiled, reference: "scenes" };
    await assert.rejects(createSphFsiFromYaml(source, absent, scenes, { reference: "scenes" }), /FSI meshes/);
    const rigidYaml = scenes["compound.yaml"].replace("simulation:", "  fsi_meshes:\n    - name: missing\nsimulation:");
    const rigid = await createSphFsiFromYaml(source, rigidYaml, { ...scenes, "scenes/./cuboid.obj": scenes["cuboid.obj"] }, directOptions);
    assert.deepEqual(rigid.nodes(), []);
    for (const line of (await text("parser-fsi-compound.csv")).split("\n").slice(0, 5)) {
        rigid.step();
        const row = line.split(",").map(Number);
        rigid.state().bodies[0].force.forEach((x, i) => assert.ok(Math.abs(x - row[17 + i]) < 1e-6));
    }
    const direct = await createSphFsiFromYaml(source, absent, scenes, directOptions);
    assert.deepEqual(direct.nodes(), []);
    const dup = scenes["subset.yaml"].replace("simulation:", "    - name: missing\n    - name: port\nsimulation:");
    for (const yaml of [dup, absent.replace("node_directions: NONE", "node_directions: EXACT"), scenes["meshes.yaml"]]) {
        const parser = await createFsiYamlParser(source, yaml, scenes, "scenes", { ...compiled, data });
        assert.throws(() => parser.createFsiSystem(), /FSI/);
        assert.throws(() => parser.multibodySystem(), /not created/);
    }
    for (const [from, to] of [
        ["node_directions: NONE", "node_directions: EXACT"],
        ["name: cable", "name: missing"],
    ]) {
        const yaml = base.replace(from, to);
        const broken = await createFsiYamlParser(source, yaml, scenes, "scenes");
        assert.throws(() => broken.createFsiSystem(), /FSI meshes/);
    }
}

// Independent per-surface check for #773, outside the C++ comparison rows.
{
    const expected = new Set();
    for (let x = -4; x <= 4; ++x) for (let y = -4; y <= 4; ++y) for (let z = 0; z <= 8; ++z) {
        if (z < 1 || z > 5 || Math.abs(x - 2) + Math.abs(y) > 1) expected.add([x, y, z].join());
    }
    for (const [omitShort, omitLong, pattern, count] of [
        [true, false, "STAR", 55], [true, true, "STAR", 48], [false, false, "STAR", 60],
        [false, true, "STAR", 53], [true, true, "FULL", 76], [false, true, "FULL", 81],
    ]) {
        const short = `    - name: short
      bce_pattern_1D: STAR
      remove_center: ${omitShort}
      check_embedded: true`;
        const long = `    - name: cable
      bce_pattern_1D: ${pattern}
      remove_center: ${omitLong}
      check_embedded: false`;
        for (const mode of ["NONE", "AVERAGE"]) {
            const scene = scenes["pair.yaml"].replace("node_directions: NONE", `node_directions: ${mode}`);
            for (const order of [[short, long], [long, short]]) {
                const yaml = scene.replace(/  fsi_meshes:[^]*?simulation:/, `  fsi_meshes:\n${order.join("\n")}\nsimulation:`);
                const parser = await createFsiYamlParser(source, yaml, scenes, "scenes");
                const { fluid, markers } = parser.createFsiSystem().state();
                assert.equal(fluid, 704);
                assert.equal(markers.filter(m => m.code > 0).length, count);
                const cells = markers.filter(m => m.code === -1).map(m => m.position.map(x => Math.round(x / 0.05)).join());
                assert.deepEqual(new Set(cells), expected);
            }
        }
    }
}

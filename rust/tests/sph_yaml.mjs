// Run from the repository root after building the Wasm module. Checks the YAML exports of the explicit SPH step
// (createSphRunFromYaml, createSphFsiFromYaml) on the files of data/yaml/fsi/sphere_drop, coarsened to a spacing of
// 0.05 m (the 0.025 m of the files gives 91991 markers, above the 2^15 of a standalone Wasm run):
// - the fluid file builds the same system as createSphRun with the settings that the file names (Tait, cubic spline,
//   h = d0, four layers, delta-SPH 0.1, artificial viscosity 0.03, XSPH 0.5, RK2): the markers agree exactly and so
//   does the state after one step;
// - the FSI wrapper builds the coupled system (ChParserFsiYAML::CreateFsiSystem): the sphere, lifted as below, starts
//   0.18 m above the free surface and falls freely in the first coupled steps (velocity g t to 1e-12 m/s, no fluid load), each coupling
//   step of 1e-3 s taking ten fluid steps of 1e-4 s;
// - rejected input (an unknown shifting method, a setting the step lacks, an oversized grid, more than
//   4 MiB, a missing file) leaves the previous system as it was, and the small runs stay below 96 MiB.
// - the full-resolution FSI examples at the end use the separate large-wrapper budget.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSphRun, createSphRunFromYaml, createSphFsiFromYaml } from "../web/chrono.mjs";

const source = await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm");
let memory, exports;
const instantiate = WebAssembly.instantiate;
WebAssembly.instantiate = async (...args) => {
    const result = await instantiate(...args);
    exports = result.exports ?? result.instance.exports;
    memory = exports.memory;
    return result;
};
// The raw exports of the last instance: INPUT text and the published values.
const writeInput = (ex, text) => {
    const bytes = new TextEncoder().encode(text);
    const at = ex.input_buffer(bytes.length) >>> 0;
    new Uint8Array(ex.memory.buffer, at, bytes.length).set(bytes);
};
const values = (ex, n) => (assert.ok(n > 0), Array.from(new Float64Array(ex.memory.buffer, ex.output_buffer() >>> 0, n)));
const folder = new URL("../../data/yaml/fsi/sphere_drop/", import.meta.url);
const read = async name => readFile(new URL(name, folder), "utf8");
const files = {};
for (const name of ["mbs.yaml", "mbs_model.yaml", "mbs_solver.yaml", "sph.yaml", "sph_model.yaml", "sph_solver.yaml"]) {
    files[name] = await read(name);
}
async function wrapperFiles(name) {
    const file = filename => readFile(new URL(`../${name}/${filename}`, folder), "utf8");
    const catalog = {};
    for (const key of Object.keys(files)) catalog[key] = await file(key);
    const text = await file(`fsi_${name}.yaml`);
    return { text, catalog };
}

// Run with node --wasm-max-mem-pages=4096 sph_yaml.mjs <wasm> --low-memory
// to check allocation failure in the same Wasm instance as a live run.
if (process.argv.includes("--low-memory")) {
    const compiled = await WebAssembly.compile(source);
    const shared = await instantiate(compiled);
    WebAssembly.instantiate = async () => shared;
    try {
        const run = await createSphRun(compiled, {
            problem: "cfd", spacing: 1, soundSpeed: 10, layers: 1, box: { size: [2, 2, 2], sides: 0 },
        });
        run.step(1e-4);
        const initial = run.state();
        for (const name of ["baffle_flow", "cylinder_drop"]) {
            const { text, catalog } = await wrapperFiles(name);
            await assert.rejects(createSphFsiFromYaml(compiled, text, catalog), /TooLarge/);
            assert.deepEqual(run.state(), initial);
        }
        run.step(1e-4);
        assert.equal(run.state().time, 2e-4);
        console.log("sph_yaml: allocation failures preserved the live run");
    } finally {
        WebAssembly.instantiate = instantiate;
    }
    process.exit(0);
}

// At 0.05 m the kernel support (2 h = 0.1 m) exceeds the 0.06 m between the sphere and the free surface, so the
// coarse files also lift the sphere centre from 1.38 m to 1.5 m (a gap of 0.18 m).
const coarse = {
    ...files,
    "sph_solver.yaml": files["sph_solver.yaml"].replace("initial_spacing: 0.025", "initial_spacing: 0.05"),
    "mbs_model.yaml": files["mbs_model.yaml"].replace("location: [0, 0, 1.38]", "location: [0, 0, 1.5]"),
};
assert.notEqual(coarse["sph_solver.yaml"], files["sph_solver.yaml"]);
assert.notEqual(coarse["mbs_model.yaml"], files["mbs_model.yaml"]);
const fluidFiles = { "sph_model.yaml": coarse["sph_model.yaml"], "sph_solver.yaml": coarse["sph_solver.yaml"] };

// The fluid file against the explicit settings of the same file.
const yaml = await createSphRunFromYaml(source, "sph.yaml", coarse["sph.yaml"], fluidFiles);
const explicit = await createSphRun(source, {
    problem: "cfd", kernel: "cubic", spacing: 0.05, h: 0.05, density: 1000, viscosity: 1, soundSpeed: 10 * 4.538,
    eos: "tait", viscosityMethod: "artificialUnilateral", artificialViscosity: 0.03, densityDelta: 0.1,
    epsMinDistance: 0.01, gravity: [0, 0, -9.8], freeSurfaceThreshold: 2.4, shifting: { method: "xsph", xsph: 0.5 },
    integrator: "rk2", layers: 4, zeroHeight: 1.2, box: { size: [0.8, 0.8, 1.2], sides: 0x3F & ~(1 << 4) },
});
const a = yaml.state(), b = explicit.state();
console.log(`sphere_drop fluid at 0.05 m: ${yaml.markers} markers (${a.fluid} particles, ${a.wall} wall markers)`);
assert.equal(yaml.markers, explicit.markers);
assert.deepEqual(a, b);
yaml.step(1e-4);
explicit.step(1e-4);
assert.deepEqual(yaml.state(), explicit.state());
assert.ok(memory.buffer.byteLength < 96 * 2 ** 20);

// The coupled system of the wrapper.
const wrapper = await read("fsi_sphere_drop.yaml");
const fsi = await createSphFsiFromYaml(source, wrapper, coarse);
let s = fsi.state();
console.log(`sphere_drop FSI at 0.05 m: ${fsi.markers} markers, steps ${s.step} s (coupling), ${s.stepCfd} s (fluid)`);
assert.equal(s.bodies.length, 1);
assert.equal(s.step, 1e-3);
assert.equal(s.stepCfd, 1e-4);
assert.equal(s.stepMbd, 1e-4);
const z0 = s.bodies[0].position[2];
for (let k = 1; k <= 2; k++) {
    fsi.step();
    s = fsi.state();
    const t = k * 1e-3;
    assert.ok(Math.abs(s.time - t) < 1e-15);
    assert.ok(Math.abs(s.bodies[0].velocity[2] + 9.8 * t) < 1e-12, `${s.bodies[0].velocity}`);
    assert.deepEqual(s.bodies[0].force, [0, 0, 0]);
}
assert.ok(s.bodies[0].position[2] < z0);
fsi.setCouplingScheme("sequential");
fsi.step(1e-3);
assert.throws(() => fsi.setCouplingScheme("other"));
// SetGravitationalAcceleration and SetFrameAcceleration reach the multibody phase of the next step (the sphere is
// still clear of the fluid): dv = g dt, then (g - a) dt along z. Refused values leave the system unchanged.
{
    const before = JSON.stringify(fsi.state());
    for (const g of [[0, 0, NaN], [0, 0]]) assert.throws(() => fsi.setGravity(g));
    for (const f of [{ direction: [0, 0, 0], shift: 1 }, { direction: [0, 0, 1], phase: Infinity }]) assert.throws(() => fsi.setFrameAcceleration(f));
    assert.equal(JSON.stringify(fsi.state()), before);
    const vz = () => fsi.state().bodies[0].velocity[2];
    fsi.setGravity([0, 0, -2]);
    let v = vz();
    fsi.step(1e-3);
    assert.ok(Math.abs(vz() - v + 2e-3) < 1e-12, `${vz() - v}`);
    fsi.setFrameAcceleration({ direction: [0, 0, 2], shift: 3 });
    v = vz();
    fsi.step(1e-3);
    assert.ok(Math.abs(vz() - v + 5e-3) < 1e-12, `${vz() - v}`);
    fsi.setFrameAcceleration(null);
    fsi.setGravity([0, 0, -9.8]);
}
assert.ok(memory.buffer.byteLength < 96 * 2 ** 20);

// At its own height (1.38 m) the sphere is within the kernel support of the coarse fluid, so the first fluid load is
// not zero. CONCURRENT hands the load of one coupling step to the multibody step of the next one, held over its ten
// sub-steps: v(2) = 2 g dt + F1 dt / m and w(2) = T1 dt / I for the sphere (m = 3.62 kg, I = 0.021 kg m^2).
{
    const near = await createSphFsiFromYaml(source, wrapper, { ...coarse, "mbs_model.yaml": files["mbs_model.yaml"] });
    near.step();
    const s1 = near.state(), [f1, t1] = [s1.bodies[0].force, s1.bodies[0].torque];
    assert.ok(Math.abs(f1[2]) > 0.1, `${f1}`);
    assert.ok(Math.abs(s1.bodies[0].velocity[2] + 9.8e-3) < 1e-12);
    near.step();
    const b = near.state().bodies[0];
    const v = [0, 1, 2].map(i => (i === 2 ? -9.8 * 2e-3 : 0) + f1[i] * 1e-3 / 3.62);
    const w = [0, 1, 2].map(i => t1[i] * 1e-3 / 0.021);
    for (let i = 0; i < 3; i++) {
        assert.ok(Math.abs(b.velocity[i] - v[i]) < 1e-12, `velocity ${b.velocity} against ${v}`);
        assert.ok(Math.abs(b.angularVelocity[i] - w[i]) < 1e-12 * Math.max(1, Math.abs(w[i])), `spin ${b.angularVelocity} against ${w}`);
    }
    assert.ok(Math.abs(b.position[2] - 1.38) > 1e-6 && Math.abs(b.rotation[0] - 1) < 1e-9);
    console.log(`sphere_drop at 1.38 m: first load ${f1.map(x => x.toPrecision(6))} N, torque ${t1.map(x => x.toPrecision(3))} N m`);
}

// A step on the clock of the caller gives the state of a plain step, and the forces of GetFsiBodyForce stay in state().
{
    const [plain, timed] = [await createSphFsiFromYaml(source, wrapper, coarse), await createSphFsiFromYaml(source, wrapper, coarse)];
    timed.setClock(() => performance.now());
    plain.step();
    timed.step();
    assert.deepEqual(timed.state(), plain.state());
    const t = timed.timers();
    assert.ok(t.step > 0 && t.cfd > 0 && t.step >= t.cfd && t.rtf === t.step / 1e-3, JSON.stringify(t));
    assert.equal(plain.timers().rtf, -1);
    assert.deepEqual(timed.settings(), { scheme: "concurrent", stepCfd: 1e-4, stepMbd: 1e-4, verbose: true });
}

// PrintStats and PrintTimeSteps of the coupled system: the fixed step logs nothing; with the variable time step every fluid
// sub-step after the first logs its computed size, 0.3 times the smaller limit.
{
    const solver = coarse["sph_solver.yaml"], variable = solver.replace("use_variable_time_step: false", "use_variable_time_step: true");
    assert.notEqual(variable, solver);
    const [fixed, free] = [await createSphFsiFromYaml(source, wrapper, coarse), await createSphFsiFromYaml(source, wrapper, { ...coarse, "sph_solver.yaml": variable })];
    fixed.step();
    free.step();
    assert.equal(fixed.printStats(), "\n=== Quantity Statistics ===\n");
    assert.throws(() => fixed.printTimeSteps(), /'time_step' not found/);
    const rows = free.printTimeSteps().trimEnd().split("\n").slice(1).map(l => l.split(",").map(Number));
    assert.ok(rows.length > 0 && free.printStats().includes(`Quantity: time_step\n  Calls: ${rows.length}\n`));
    for (const [, step, courant, acceleration] of rows) assert.ok(Math.abs(step / (0.3 * Math.min(courant, acceleration)) - 1) < 1e-5);
}

// Rejections on the instance of the coupled system: a refused wrapper, a refused fluid file and a refused step leave
// both systems of the instance as they were.
const fsiExports = exports;
const fsiBefore = values(fsiExports, fsiExports.sph_fsi_state());
writeInput(fsiExports, [".", "fsi.yaml", wrapper, ...Object.entries({ ...coarse, "sph.yaml": "type: SPH" }).flat()].join("\0"));
assert.equal(fsiExports.sph_run_create_yaml(1, false), -1);
writeInput(fsiExports, [".", "fsi.yaml", wrapper, ...Object.entries({
    ...files, "sph_solver.yaml": files["sph_solver.yaml"].replace("initial_spacing: 0.025", "initial_spacing: 0.01"),
}).flat()].join("\0"));
assert.equal(fsiExports.sph_run_create_yaml(1, false), -1);
assert.equal(fsiExports.sph_fsi_step(-1), -1);
assert.equal(fsiExports.sph_fsi_step(NaN), -1);
// A coupling step of more than 2^16 fluid steps, and one whose loop would never end (t + h rounds to t).
assert.equal(fsiExports.sph_fsi_step(1e13), -1);
assert.equal(fsiExports.sph_fsi_step(fsiBefore[2] * 65537), -1);
assert.equal(fsiExports.sph_fsi_scheme(2), -1);
assert.deepEqual(values(fsiExports, fsiExports.sph_fsi_state()), fsiBefore);
// Without a system the exports refuse.
writeInput(fsiExports, "bad");
assert.equal(fsiExports.sph_run_create_yaml(0, false), -1);
assert.equal(fsiExports.sph_run_create_yaml(2, false), -1);
assert.ok(fsiExports.sph_run_reason() > 0);
assert.equal(fsiExports.sph_run_state(), -1);

// Rejections through the JavaScript functions, with the reason.
const before = JSON.stringify(yaml.state());
const rejects = async (files, pattern) => {
    let message = "";
    try {
        await createSphRunFromYaml(source, "sph.yaml", coarse["sph.yaml"], files);
    } catch (e) {
        message = e.message;
    }
    assert.match(message, pattern);
};
const solver = fluidFiles["sph_solver.yaml"];
await rejects({ ...fluidFiles, "sph_solver.yaml": solver.replace("shifting_method: XSPH", "shifting_method: DIFUSSION") },
    /unknown value 'DIFUSSION'; valid values: NONE, PPST, XSPH, PPST_XSPH, DIFFUSION, DIFFUSION_XSPH/);
const scheme = solver.match(/integration_scheme: \w+/)[0];
await rejects({ ...fluidFiles, "sph_solver.yaml": solver.replace(scheme, "integration_scheme: VERLET") }, /Unsupported/);
// boundary_method passes through: the wall markers of a HOLMES file differ from those of the ADAMI file after a step.
{
    const walls = async text => {
        const run = await createSphRunFromYaml(source, "sph.yaml", coarse["sph.yaml"], { ...fluidFiles, "sph_solver.yaml": text });
        for (let k = 0; k < 2; k++) run.step(1e-4);
        return run.state().markers.filter(m => m.code === 0).map(m => m.velocity);
    };
    const holmes = solver.replace("boundary_method: ADAMI", "boundary_method: HOLMES");
    assert.notEqual(holmes, solver);
    assert.notDeepEqual(await walls(holmes), await walls(solver));
}
await rejects({ "sph_model.yaml": files["sph_model.yaml"], "sph_solver.yaml": files["sph_solver.yaml"] }, /InvalidInput|TooLarge/);
await rejects({ "sph_model.yaml": fluidFiles["sph_model.yaml"] }, /not found/);
// Compatibility mode replays the legacy XSPH fallback for DIFUSSION.
const quirks = await createSphRunFromYaml(source, "sph.yaml", coarse["sph.yaml"],
    { ...fluidFiles, "sph_solver.yaml": solver.replace("shifting_method: XSPH", "shifting_method: DIFUSSION") },
    { compiledQuirks: true });
assert.equal(quirks.markers, yaml.markers);
// The largest input that the reader takes, and one byte more, refused before Wasm reads it.
const pad = n => ({ ...fluidFiles, "pad.yaml": "#".repeat(n) });
const used = ["sph.yaml", coarse["sph.yaml"], ".", ...Object.entries(fluidFiles).flat()].reduce((s, x) => s + x.length + 1, 0);
const room = 4 * 1024 * 1024 - used - "pad.yaml".length - 2 + 1;
await createSphRunFromYaml(source, "sph.yaml", coarse["sph.yaml"], pad(room));
await assert.rejects(createSphRunFromYaml(source, "sph.yaml", coarse["sph.yaml"], pad(room + 1)));
assert.equal(JSON.stringify(yaml.state()), before);
assert.ok(memory.buffer.byteLength < 96 * 2 ** 20);

// RUN and FSI in one instance: the system of sph_run_create (the widest Cam-Clay block of sph_run.mjs, 2^15 markers at
// h = 1.55 spacings, after a recorded step) and then a small coupled sphere_drop (0.04 m, 31164 markers, after a
// coupling step). The instance holds one SPH system: a successful create of either kind replaces the other, so the
// two never hold their neighbor lists at once and the memory stays below 96 MiB (102 MiB with both held). A refused
// create keeps the system of either kind.
{
    let shared;
    const realInstantiate = WebAssembly.instantiate;
    WebAssembly.instantiate = async (...args) => {
        shared ??= await realInstantiate(...args);
        exports = shared.exports ?? shared.instance.exports;
        memory = exports.memory;
        return shared;
    };
    const module = await WebAssembly.compile(source);
    const big = { problem: "cfd", spacing: 1, soundSpeed: 10, layers: 1, box: { size: [31, 31, 31], sides: 0 } };
    const run = await createSphRun(module, { ...big, problem: "crm", granular: { rheology: "mcc" }, h: 1.55, zeroHeight: 40 });
    run.step(1e-4, { record: true });
    const largest = { ...files, "sph_solver.yaml": files["sph_solver.yaml"].replace("initial_spacing: 0.025", "initial_spacing: 0.04"),
        "mbs_model.yaml": coarse["mbs_model.yaml"] };
    // A refused wrapper keeps the RUN system.
    const held = JSON.stringify(run.state());
    await assert.rejects(createSphFsiFromYaml(module, wrapper, { ...largest, "sph.yaml": "type: SPH" }));
    assert.equal(JSON.stringify(run.state()), held);
    // The kept RUN system still steps.
    run.step(1e-4);
    const coupled = await createSphFsiFromYaml(module, wrapper, largest);
    assert.equal(coupled.markers, 31164);
    coupled.step();
    assert.ok(memory.buffer.byteLength < 96 * 2 ** 20, `memory ${memory.buffer.byteLength}`);
    // The coupled system replaced the RUN system.
    assert.throws(() => run.state());
    assert.equal(exports.sph_run_step(1e-4, false), -1);
    // Every export of the cleared RUN system returns -1 and does not trap (zero arguments).
    const cleared = (prefix) => {
        const names = Object.keys(exports).filter(n => n.startsWith(prefix) && !/create|reason/.test(n));
        assert.ok(names.length >= 4, prefix);
        for (const n of names) assert.equal(exports[n](...new Array(exports[n].length).fill(0)), -1, n);
    };
    cleared("sph_run_");
    // A refused RUN create keeps the coupled system; a new RUN system replaces it.
    const fsiHeld = JSON.stringify(coupled.state());
    await assert.rejects(createSphRun(module, { ...big, spacing: -1 }));
    assert.equal(JSON.stringify(coupled.state()), fsiHeld);
    // The kept coupled system still steps.
    const t0 = coupled.state().time;
    coupled.step();
    assert.ok(coupled.state().time > t0);
    const again = await createSphRun(module, big);
    again.step(1e-3, { record: true });
    assert.throws(() => coupled.state());
    // Every export of the cleared coupled system returns -1 and does not trap.
    cleared("sph_fsi_");
    assert.ok(memory.buffer.byteLength < 96 * 2 ** 20, `memory ${memory.buffer.byteLength}`);
    WebAssembly.instantiate = realInstantiate;
}
console.log(`sph_yaml: ok, memory ${memory.buffer.byteLength} bytes`);

// Use the shipped resolution for the rigid wrappers. A shared instance
// makes the rollback assertion cover the same Wasm slot as the failed load.
{
    const compiled = await WebAssembly.compile(source);
    let shared;
    WebAssembly.instantiate = async (...args) => {
        shared ??= await instantiate(...args);
        memory = shared.exports.memory;
        return shared;
    };
    const close = (a, b, tol = 1e-12) => {
        assert.equal(a.length, b.length);
        a.forEach((v, i) => assert.ok(Math.abs(v - b[i]) < tol, `${i}: ${v} vs ${b[i]}`));
    };
    try {
        for (const [name, fluid, wall, total, first, solid, pressure, speed, dt] of [
            ["dam_break", 16731, 9735, 26480, [-5.9, -0.5, 0], [1, 0, 0.2], 18620, -4.9e-4, 5e-5],
            ["baffle_flow", 25515, 68103, 102528, [-0.26, -0.4, 0], [-0.05, 0.25, 0], 1234.8, 0, 1e-4],
            ["cylinder_drop", 53361, 38100, 92220, [-0.4, -0.4, 0], [-0.1, 0, 1.335], 5880, -9.8e-4, 1e-4],
        ]) {
            const { text, catalog } = await wrapperFiles(name);
            const model = await createSphFsiFromYaml(compiled, text, catalog);
            assert.equal(model.markers, total);
            const checkInitial = () => {
                const state = model.state();
                assert.deepEqual([state.time, state.step, state.fluid, state.wall, state.markers.length],
                    [0, dt, fluid, wall, total]);
                close(state.markers[0].position, first);
                close(state.markers[fluid + wall].position, solid);
                close([state.markers[Math.floor(fluid / 2)].pressure], [pressure], 1e-10);
                for (const b of state.bodies) {
                    assert.deepEqual(b.force, [0, 0, 0]);
                    assert.deepEqual(b.torque, [0, 0, 0]);
                }
            };
            checkInitial();
            const dense = catalog["sph_solver.yaml"].replace(/initial_spacing: [0-9.]+/, "initial_spacing: 0.001");
            assert.notEqual(dense, catalog["sph_solver.yaml"]);
            await assert.rejects(createSphFsiFromYaml(compiled, text, { ...catalog, "sph_solver.yaml": dense }), /TooLarge/);
            await assert.rejects(createSphFsiFromYaml(compiled, text, { ...catalog, "sph.yaml": "type: SPH" }));
            assert.throws(() => model.step(1e6));
            checkInitial();
            model.step();
            const state = model.state();
            assert.equal(state.time, dt);
            assert.equal(state.markers.length, total);
            for (const m of state.markers) {
                assert.ok(m.position.every(Number.isFinite) && m.velocity.every(Number.isFinite));
                assert.ok(Number.isFinite(m.pressure) && Number.isFinite(m.rho));
            }
            // The baffles are fixed. The cylinder starts clear of the
            // fluid and falls freely for this step, so vz = -9.8 dt.
            for (const b of state.bodies) {
                assert.ok(b.force.every(Number.isFinite) && b.torque.every(Number.isFinite));
                close(b.velocity, [0, 0, speed]);
                if (name !== "baffle_flow") {
                    close(b.force, [0, 0, 0]);
                    close(b.torque, [0, 0, 0]);
                }
            }
            console.log(`${name}: ${total} markers, peak Wasm memory ${memory.buffer.byteLength} bytes`);
        }
    } finally {
        WebAssembly.instantiate = instantiate;
    }
}

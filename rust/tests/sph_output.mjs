// Run from the repository root after building the Wasm module. Replays sph-output.csv (the real ChFsiDataTypesSPH.h,
// ChFsiPrintUtilsSPH.h, ChFsiDefinitionsSPH.h, SphUtilsPrint.cu and marker getters of SphDataManager.cu) through createSphOutput:
// texts, enumerators and numbers are equal. Then the output of a running system (createSphRun) against its own state.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSphOutput, createSphRun } from "../web/chrono.mjs";

const source = await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm");
const s = await createSphOutput(source);
const rows = (await readFile(new URL("sph-output.csv", import.meta.url), "utf8")).trim().split("\n")
    .map(l => { const [tag, ...v] = l.split(",").map(Number); return { tag, v }; });
const text = v => new TextDecoder().decode(Uint8Array.from(v));
const { definitions: d } = s;
const groups = [d.Rheology, d.SolverType, d.PeriodicSide, d.OutputLevel, d.MarkerGroup, d.BCType];
assert.deepEqual(groups.map(g => Object.keys(g).join(" ")), ["INERTIA_RHEOLOGY NONLOCAL_FLUIDITY", "JACOBI BICGSTAB GMRES CR CG SAP",
    "NONE X Y Z ALL", "STATE STATE_PRESSURE CFD_FULL CRM_FULL", "FLUID SOLID ALL", "NONE PERIODIC INLET_OUTLET"]);
const markers = rows.filter(r => r.tag === 6).map(({ v }) => ({
    position: v.slice(0, 3), h: v[3], velocity: v.slice(4, 7), acceleration: v.slice(7, 10), rhoPresMu: v.slice(11, 15),
    tauDiag: v.slice(15, 18), tauOff: v.slice(18, 21), pcEvSv: v.slice(21, 24), strain: v.slice(24, 28) }));
const h = markers[0].h;
const levels = Object.keys(d.OutputLevel);
const labels = [[], []];  // of PhysicsProblem and of IntegrationScheme
let fields, kind, checks = 0, files = 0, solid, getter;
for (let i = 0; i < rows.length; i++) {
    const { tag, v } = rows[i];
    if (tag === 1 && v[0] < 6) assert.deepEqual(Object.values(groups[v[0]]), v.slice(1));
    else if (tag === 1) assert.deepEqual([d.Real.bytes, d.Real.Real_max, d.uint.max], v.slice(1));
    else if (tag === 2) assert.deepEqual(s.boundaryConditions(v[0]).map(n => d.BCType[n]), v.slice(1));
    else if (tag === 3) { kind = v[0]; fields = v.slice(1); continue; }
    else if (tag === 4) assert.equal(s.streamVector(fields), text(v));
    else if (tag === 5) assert.equal(s.printStruct(fields, { integer: kind === 1 }), text(v));
    else if (tag === 7) {
        const [problem, level, implicit, frame, , walls, bodies, meshes] = v;
        const options = { problem: ["cfd", "crm"][problem], h, walls, bodies, meshes, frame, implicit: implicit === 1 };
        const run = (l, compiledQuirks) => s.markerFiles(markers, { ...options, level: levels[l], compiledQuirks });
        const reference = [];
        while (rows[i + 1].tag === 8) { reference.push({ name: text(rows[i + 1].v), text: text(rows[i + 2].v) }); i += 2; }
        assert.deepEqual(run(level, true), reference);
        files += reference.length;
        // The C++ writes the markers of the meshes also to the file of the rigid bodies.
        const alone = list => list.map(f => f.name.startsWith("rigidBCE") && meshes > 0 && f.text
            ? { ...f, text: f.text.trimEnd().split("\n").slice(0, -meshes).join("\n") + "\n" } : f);
        const documented = run(level, false);
        if (problem === 0 && level >= 2) {
            for (const f of documented) {
                const lines = f.text.trimEnd().split("\n");
                assert.ok(lines.every(l => l.split(",").length === (implicit ? 17 : 12)));
            }
        } else assert.deepEqual(documented, alone(problem === 1 && level === 2 ? run(1, true) : reference));
    } else if (tag === 10) assert.equal(s.particleFile(markers.slice(0, 5)), text(v));
    else if (tag === 11) { getter = v; continue; }
    else if (tag === 12) {
        if (v[0] !== 2 && v[0] !== 3) continue;
        const [group, fluid, walls, markerMass, implicit] = getter;
        const get = v[0] === 2 ? s.accelerations : s.forces;
        assert.deepEqual(get(markers.map(m => m.acceleration),
            { group: Object.keys(d.MarkerGroup)[group], fluid, walls, markerMass, implicit: implicit === 1 }).flat(), v.slice(1));
    } else if (tag === 13) { solid = v; continue; }
    else if (tag === 14) assert.equal(solid[0] === 0 ? s.bodyHeader() : s.nodeHeader(), text(v));
    else if (tag === 15) {
        const [k, time, ...x] = solid;
        const row = k === 0
            ? s.bodyRow({ time, position: x.slice(0, 3), orientation: x.slice(3, 7), velocity: x.slice(7, 10), force: x.slice(10, 13), torque: x.slice(13) })
            : s.nodeRow({ time, position: x.slice(0, 3), velocity: x.slice(3, 6), force: x.slice(6) });
        assert.equal(row, text(v));
    } else if (tag === 16) {
        const [group, ...b] = v;
        const found = s.findInBox(markers.map(m => m.position), { pos: b.slice(0, 3), rot: b.slice(3, 7), size: b.slice(7),
            group: Object.keys(d.MarkerGroup)[group], fluid: 5, walls: 3 });
        assert.deepEqual([rows[i + 1].tag, ...found], [17, ...rows[i + 1].v]);
    } else if (tag === 18) { labels[v[0]][v[1]] = text(v.slice(2)); continue; }
    else continue;
    checks++;
}
assert.equal(files, 96);
assert.equal(checks, 7 + 5 + 6 + 9 + 36 + 1 + 12 + 9 + 9 + 72);
assert.deepEqual(labels.map(l => l.length), [2, 5]);

// Rejections.
for (const bad of [8, 0xfffe, -1, 1.5]) assert.throws(() => s.boundaryConditions(bad));
assert.throws(() => s.streamVector([1]));
assert.throws(() => s.printStruct([1, 2.5], { integer: true }));
assert.throws(() => s.printStruct([1, 2 ** 31], { integer: true }));
assert.throws(() => s.markerFiles(markers, { h, level: "FULL" }));
assert.throws(() => s.markerFiles(markers, { h, walls: 15 }));
assert.throws(() => s.forces([[0, 0, 0]], { fluid: 2, markerMass: 1 }));
assert.throws(() => s.accelerations([[0, 0, 0]], { fluid: 1, markerMass: 0 }));
assert.throws(() => s.particleFile([]));
for (const bad of [{ size: [-1, 1, 1] }, { size: [1, 1, NaN] }, { fluid: 2 }, { walls: 1 }, { pos: [0, 0, Infinity] }, { group: "WALLS" }])
    assert.throws(() => s.findInBox([[0, 0, 0]], { size: [1, 1, 1], fluid: 1, ...bad }));

// The largest accepted set of markers, one above it, and the memory of the largest file.
const wasm = (await WebAssembly.instantiate(source, {})).instance.exports;
const fill = (n, width) => {
    const offset = wasm.mesh_values(n * width) >>> 0;  // may grow the memory, which detaches the old buffer
    new Float64Array(wasm.memory.buffer, offset, n * width).fill(-0.123456789e-100);
};
fill(2 ** 15, 26);
assert.ok(wasm.sph_marker_files(1, 3, false, 0, 2 ** 15, 0, 0, 0, 0.01, false) > 0);
assert.ok(wasm.memory.buffer.byteLength < 96 * 2 ** 20, `${wasm.memory.buffer.byteLength}`);
fill(2 ** 15 + 1, 26);
assert.equal(wasm.sph_marker_files(1, 3, false, 0, 2 ** 15 + 1, 0, 0, 0, 0.01, false), -1);
fill(2 ** 15 + 1, 10);
assert.equal(wasm.sph_particle_file(), -1);
fill(2 ** 15 + 1, 3);
assert.equal(wasm.sph_group_derivatives(true, 2, 2 ** 15 + 1, 0, 1, false), -1);
assert.equal(wasm.sph_find_in_box(2, 1, 0), -1);
assert.equal(wasm.sph_run_output(1, 0), -1);
assert.equal(wasm.sph_run_group(2, true), -1);

// A running system: the getters and files show the state and the last force evaluation.
for (const integrator of ["rk2", "implicit"]) {
    const run = await createSphRun(source, { spacing: 0.05, h: 0.06, integrator, implicit: { maxIter: 20 },
        box: { size: [0.2, 0.2, 0.2], sides: 63 },
        bodies: [{ pos: [0, 0, 0.6], shapes: [{ kind: "box", dims: [0.1, 0.1, 0.1] }] }] });
    assert.ok(run.group("ALL").accelerations.flat().every(x => x === 0));
    run.step(1e-4, { record: true });
    const state = run.state(), rates = run.record("rates", integrator === "rk2" ? 1 : 0), mass = state.markerMass;
    const raw = rates.map(r => r.derivVelRho.slice(0, 3)), solids = state.fluid + state.wall;
    const { first, accelerations, forces } = run.group("ALL");
    assert.equal(first, 0);
    assert.ok(raw.slice(0, state.fluid).some(a => a.some(x => x !== 0)));
    const [scaleA, scaleF] = integrator === "rk2" ? [1, mass] : [1 / mass, 1];
    assert.deepEqual(accelerations, raw.map(a => a.map(x => 0)).map((z, i) => i < state.fluid ? raw[i].map(x => x * scaleA) : z));
    assert.deepEqual(forces, raw.map((a, i) => i >= state.fluid && i < solids ? [0, 0, 0] : a.map(x => x * scaleF)));
    const solid = run.group("SOLID");
    assert.deepEqual([solid.first, solid.forces], [solids, forces.slice(solids)]);
    assert.equal(run.group("FLUID").accelerations.length, state.fluid);
    const implicit = integrator === "implicit", strain = implicit ? run.strainState() : [];
    if (!implicit) assert.throws(() => run.strainState(), RangeError);
    const pack = state.markers.map((m, i) => ({ strain: strain[i], position: m.position, velocity: m.velocity, acceleration: raw[i],
        rhoPresMu: [m.rho, m.pressure, m.viscosity, m.code], tauDiag: m.tauDiag, tauOff: m.tauOff, pcEvSv: m.mcc }));
    for (const [level, frame] of [["STATE", 0], ["CFD_FULL", 3]]) {
        const got = run.outputFiles(level, frame);
        assert.deepEqual(got, s.markerFiles(pack, { implicit, level, frame, h: 0.06, walls: state.wall, bodies: pack.length - solids }));
        assert.deepEqual(got.map(f => f.name), frame === 0 ? ["fluid0.csv", "boundary0.csv", "rigidBCE0.csv"] : ["fluid3.csv", "rigidBCE3.csv"]);
    }
    assert.equal(run.particleFile(), s.particleFile(pack.slice(0, state.fluid)));
    assert.throws(() => run.outputFiles("ALL"));
    assert.throws(() => run.group("fluid"));
    assert.deepEqual(run.labels(), { problem: labels[0][0], integrator: labels[1][integrator === "rk2" ? 1 : 4] });
    // FindParticlesInBox: every marker, the lowest layer of particles with a turned box, and refusals.
    const all = state.markers.map((_, i) => i), at = i => state.markers[i].position;
    assert.deepEqual(run.findParticlesInBox({ size: [9, 9, 9] }), all);
    assert.deepEqual(run.findParticlesInBox({ size: [9, 9, 9] }, "SOLID"), all.slice(solids));
    assert.deepEqual(run.findParticlesInBox({ pos: [50, 0, 0], size: [1, 1, 1] }), []);
    const low = Math.min(...all.slice(0, state.fluid).map(i => at(i)[2])), half = Math.SQRT1_2;
    assert.deepEqual(run.findParticlesInBox({ pos: [0, 0, low], rot: [half, 0, half, 0], size: [0.04, 9, 9] }, "FLUID"),
        all.slice(0, state.fluid).filter(i => at(i)[2] < low + 0.02));
    for (const size of [[-1, 1, 1], [1, NaN, 1], [1, 1]]) assert.throws(() => run.findParticlesInBox({ size }));
    assert.throws(() => run.findParticlesInBox({ size: [1, 1, 1] }, "WALLS"));
    // GetFreeSurfaceFlags: this tank has a lid, so no particle is near a free surface.
    assert.deepEqual(run.freeSurfaceFlags(), all.map(() => false));
    assert.throws(() => run.freeSurfaceFlags("WALLS"));
}
// The open tank: CfdCalcRHS_D flags a particle whose position divergence, the sum of -volume0 r . grad W over its neighbors,
// is below the threshold 2.4 (SphForceWCSPH.cu:1529 and :1574). The sum is formed here from the positions with the gradient
// of the cubic spline. The side walls rise above the fluid, so that the four corner columns stay above the threshold.
// The implicit scheme does not compute the flags.
for (const integrator of ["euler", "rk2", "implicit"]) {
    const d0 = 0.05, h = 0.06, support = 2 * h;
    const run = await createSphRun(source, { spacing: d0, h, integrator, implicit: { maxIter: 20 }, box: { size: [0.2, 0.2, 0.2], sides: 47 } });
    assert.ok(run.freeSurfaceFlags().every(f => !f));
    const before = run.state(), at = before.markers.map(m => m.position);
    const slope = q => (q < 1 ? -3 * q + 2.25 * q * q : q < 2 ? -0.75 * (2 - q) ** 2 : 0) / (Math.PI * h ** 4);  // dW/dr
    const divergence = p => at.reduce((sum, x) => {
        const r = Math.hypot(...p.map((v, k) => v - x[k]));
        return r > 0 && r < support ? sum - d0 ** 3 * r * slope(r / h) : sum;
    }, 0);
    const near = at.map((p, i) => integrator !== "implicit" && i < before.fluid && divergence(p) < 2.4);
    run.step(1e-4);
    assert.deepEqual(run.freeSurfaceFlags(), near);
    assert.deepEqual(run.freeSurfaceFlags("FLUID"), near.slice(0, before.fluid));
    if (integrator !== "implicit") {
        const top = Math.max(...at.slice(0, before.fluid).map(p => p[2]));
        const flagged = at.filter((_, i) => near[i]);
        assert.equal(flagged.length, 21);
        assert.ok(flagged.every(p => p[2] > top - d0 / 2));
        const margin = Math.min(...at.slice(0, before.fluid).map(p => Math.abs(divergence(p) - 2.4)));
        assert.ok(margin > 1e-3, `margin ${margin}`);
    }
}
console.log(`sph_output: ${checks} rows and ${files} files equal`);

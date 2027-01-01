// Run from the repository root after building the Wasm module. Replays sph-wavetank.csv (the wave tank, body meshes, FEA
// surfaces, point files, marker files and verbose text of the real ChFsiProblemSPH) through buildSphProblem with the
// tolerance of the native replay: counts, grid points and texts exact, positions within 1e-12 max(1, |reference|). The wave
// maker then runs in the coupled system of the fluid files of data/yaml/fsi/wave_tank.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { buildSphProblem, createBeachProfile, createSphFsiFromYaml, createSphRun } from "../web/chrono.mjs";
import { replay, rows as parse } from "./common/sph_replay.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
let memory;
const instantiate = WebAssembly.instantiate;
WebAssembly.instantiate = async (...args) => {
    const result = await instantiate(...args);
    memory = (result.exports ?? result.instance.exports).memory;
    return result;
};
const { close, all, largest } = replay(1e-12);
const cases = new Map();
for (const r of parse(await readFile(new URL("sph-wavetank.csv", import.meta.url), "utf8"))) {
    if (!cases.has(r[1])) cases.set(r[1], []);
    cases.get(r[1]).push([r[0], r.slice(2)]);
}
const of = (c, tag) => c.filter(r => r[0] === tag).map(r => r[1]);
const text = codes => String.fromCharCode(...codes);
const profile = points => x => {
    let i = 0;
    while (points[2 * i + 2] <= x) i++;
    const [x0, y0, x1, y1] = points.slice(2 * i);
    return x1 === undefined ? y0 : y0 + (x - x0) * (y1 - y0) / (x1 - x0);
};

function solids(c) {
    const list = [];
    for (let i = 0; i < c.length;) {
        const [tag, r] = c[i++];
        if (tag === 6) {
            list.push({ op: "solid", pos: r.slice(0, 3), rot: r.slice(3, 7), checkEmbedded: r[7] !== 0,
                com: { pos: r.slice(9, 12), rot: r.slice(12, 16) }, shapes: [], meshes: [] });
        } else if (tag === 7) {
            list.at(-1).shapes.push({ kind: ["sphere", "box"][r[0]], center: r.slice(1, 4), rot: r.slice(4, 8), radius: r[8], dims: r.slice(8, 11) });
        } else if (tag === 8) {
            const at = (k, n) => c.slice(k, k + n).map(x => x[1].slice(0, 3));
            list.at(-1).meshes.push({ vertices: at(i, r[0]), faces: at(i + r[0], r[1]), interior: r.slice(2, 5) });
            i += r[0] + r[1];
        }
    }
    return list;
}

function feaMesh(c) {
    const [r] = of(c, 11), on = v => v.map(x => x !== 0);
    if (!r) return [];
    const elements = r[0] === 1
        ? { segments: of(c, 13).map(s => ({ nodes: s.slice(0, 2), owns: on(s.slice(2, 4)) })), pattern: ["FULL", "STAR"][r[1]], average: r[3] !== 0 }
        : { triangles: of(c, 14).map(t => ({ nodes: t.slice(0, 3), ownsNode: on(t.slice(3, 6)), ownsEdge: on(t.slice(6, 9)) })),
            pattern: ["CENTERED", "OUTWARD", "INWARD"][r[1]] };
    return [{ op: "feaMesh", nodes: of(c, 12).map(v => v.slice(0, 3)), ...elements, checkEmbedded: r[4] !== 0 }];
}

function spec(c) {
    const [h] = of(c, 1);
    const ops = of(c, 2).map(([op, ...a]) => {
        switch (op) {
            case 0: return { op: "box", size: a.slice(0, 3), pos: a.slice(3, 6), sides: a[6] };
            case 3: return { op: "cylinder", innerRadius: a[0], outerRadius: a[1], height: a[2], pos: a.slice(3, 6), sides: a[6] };
            case 7: return { op: "waveTank", type: ["PISTON", "FLAP"][a[0]], pos: a.slice(1, 4), size: a.slice(4, 7), depth: a[7],
                periodic: a[8] !== 0, endWall: a[9] !== 0, profile: a.length > 10 ? profile(a.slice(10)) : null };
            default: {
                const [sph, bce] = of(c, 15).map(f => text(f.slice(1)));
                return { op: "points", sph: { name: "a.csv", text: sph }, bce: { name: "b.csv", text: bce }, pos: a.slice(0, 3), gridCoordinates: a[3] !== 0 };
            }
        }
    });
    return { grid: h[0] === 0 ? "cartesian" : "cylindrical", spacing: h[1], layers: h[2], compiledQuirks: true, verbose: true,
        ops: [...ops, ...solids(c), ...feaMesh(c)] };
}
// The C++ takes the body markers to absolute coordinates and back: a zero can print as round-off (native replay).
const clean = t => t.split("\n").map(l => l.split("  ").map(x => x !== "" && Math.abs(Number(x)) < 1e-12 ? "0" : x).join("  "));

const BC = ["none", "periodic", "inletOutlet"];
let thrown = 0;
for (const [id, c] of cases) {
    if (of(c, 16)[0]?.[0] === 1) {
        await assert.rejects(buildSphProblem(module, spec(c)), `case ${id}`);
        thrown++;
        continue;
    }
    const r = await buildSphProblem(module, spec(c));
    const [s] = of(c, 19);
    assert.deepEqual([r.sph.length, r.bce.length], s.slice(0, 2), `case ${id} counts`);
    all([...r.offsets.sph, ...r.offsets.bce, ...[r.sphAabb, r.aabb, r.domain].flatMap(b => [...b.min, ...b.max])], s.slice(2, 26), `case ${id} summary`);
    assert.deepEqual(r.bc, s.slice(26, 29).map(i => BC[i]));
    for (const [what, got, want] of [["sph", r.sph, of(c, 20)], ["bce", r.bce, of(c, 21)]]) {
        assert.equal(got.length, want.length);
        got.forEach((p, i) => {
            assert.deepEqual(p.grid, want[i].slice(0, 3), `case ${id} ${what} ${i}`);
            all(p.position, want[i].slice(3, 6), `case ${id} ${what} ${i}`);
        });
    }
    for (const [body, count] of of(c, 17)) assert.equal(r.bodies[body].numBce, count, `case ${id} body ${body}`);
    let log = r.log;
    // The generator puts its surface into the fluid itself, so its text lacks the line of AddFeaSurface,
    // which fsi_interface.mjs replays (rows 12).
    const [surface] = of(c, 11);
    if (surface) {
        const line = `Add FEA surface with ${surface[6]} ${surface[0] === 1 ? "segments" : "faces"}\n`;
        assert.equal(log.split(line).length, 2, `case ${id} surface line`);
        log = log.replace(line, "");
    }
    assert.equal(log, text(of(c, 22)[0]), `case ${id} log`);
    const files = Object.values(r.files);
    for (const [which, ...codes] of of(c, 23)) assert.deepEqual(clean(files[which]), clean(text(codes)), `case ${id} file ${which}`);
    const [w] = of(c, 4);
    assert.equal(r.wavemaker === null, w === undefined);
    if (w) all([...r.wavemaker.size, ...r.wavemaker.pos, ...r.wavemaker.motor.pos, ...r.wavemaker.motor.rot], w, `case ${id} wave maker`);
}
assert.equal(thrown, 4);
// The predefined profiles, and a tank over one of them. A parabolic beach of a negative coefficient lies below the bottom.
for (const [kind, type] of ["ramp", "parabolic"].entries()) {
    const samples = of(cases.get(kind), 24);
    assert.equal(samples.length, 54);
    for (const [start, alpha, x, height] of samples) {
        close((await createBeachProfile(module, { type, start, alpha }))(x), height, `${type} ${start} ${alpha} ${x}`);
    }
    const beach = await createBeachProfile(module, { type, start: 0.4, alpha: 0.5 });
    const build = profile => buildSphProblem(module, { spacing: 0.1, ops: [
        { op: "waveTank", type: "PISTON", size: [1.2, 0.3, 0.6], pos: [0, 0, 0], depth: 0.4, periodic: false, endWall: false, profile }] });
    const law = [x => 0.5 * (x - 0.4), x => 0.5 * Math.sqrt(x - 0.4)][kind];
    assert.deepEqual(await build(beach), await build(x => x <= 0.4 ? 0 : law(x)));
    for (const x of [NaN, Infinity]) assert.throws(() => beach(x));
}
for (const bad of [{ type: "flat" }, { start: NaN }, { alpha: Infinity }])
    await assert.rejects(createBeachProfile(module, { type: "ramp", start: 0, alpha: 1, ...bad }));
assert.equal(cases.size, 20);

// Rejections.
const tank = { op: "waveTank", type: "PISTON", size: [1, 0.3, 0.5], depth: 0.3 };
const cube = { vertices: [0, 1, 2, 3, 4, 5, 6, 7].map(i => [1, 2, 4].map(b => i & b ? 0.2 : -0.2)), faces: [[0, 2, 1], [1, 2, 3], [4, 5, 6],
    [5, 7, 6], [0, 1, 4], [1, 5, 4], [2, 6, 3], [3, 6, 7], [0, 4, 2], [2, 4, 6], [1, 3, 5], [3, 7, 5]] };
const box = { op: "box", size: [1, 1, 1], pos: [0, 0, 0] };
const solid = { op: "solid", pos: [0, 0, 0.5], shapes: [] };
// Same two-layer solids as the host regression in sph-grid-bce.hpp.
{
    const sphere = { kind: "sphere", radius: 0.75 };
    const cylinder = { kind: "cylinder", radius: 0.75, length: 1.5, rot: [Math.cos(0.185), 0, Math.sin(0.185), 0] };
    const solids = [sphere, sphere, cylinder, cylinder].map((shape, i) => ({
        op: "solid", pos: [4 * i, 0, 3], shapes: [shape], checkEmbedded: i % 2 === 0,
        ...(i === 0 ? {} : { useGridBce: i !== 3 }),
    }));
    const spec = { spacing: 0.25, layers: 2, ops: [box, ...solids] };
    const expected = [122, 150, 200, 234];
    const result = await buildSphProblem(module, spec);
    assert.deepEqual(result.bodies.map(b => b.numBce), expected);
    const options = { problem: "cfd", spacing: 0.25, h: 0.25, density: 1000, viscosity: 1e-3, soundSpeed: 10,
        layers: 2, box: { size: [1, 1, 1], sides: 0 }, bodies: solids };
    for (const patch of [null, { buffer: 0.5, shift: 0.25 }]) {
        const fluid = await createSphRun(module, { ...options, patch });
        assert.deepEqual(solids.map((_, i) => fluid.numBce(i)), expected);
    }
    for (const useGridBce of [null, 1, "false"]) {
        const invalid = { ...solids[0], useGridBce };
        await assert.rejects(buildSphProblem(module, { ...spec, ops: [box, invalid] }));
        await assert.rejects(createSphRun(module, { ...options, bodies: [invalid] }));
    }
}

const cable = { op: "feaMesh", nodes: [[0, 0, 0.3], [0.2, 0, 0.3]], segments: [{ nodes: [0, 1], owns: [true, true] }], pattern: "STAR" };
const build = (...ops) => buildSphProblem(module, { spacing: 0.1, layers: 2, ops });
assert.ok((await build(tank)).wavemaker);
assert.ok((await build(box, { ...solid, meshes: [cube] })).bodies[0].removed > 0);
assert.ok((await build(box, cable)).sph.length > 0);
for (const ops of [
    [{ ...tank, type: "SLIDER" }], [{ ...tank, depth: -1 }], [{ ...tank, size: [1, NaN, 1] }], [{ ...tank, size: [1e5, 1e5, 1e5] }],
    [{ ...tank, profile: () => NaN }], [{ ...tank, profile: () => -0.1 }], [{ ...tank, profile: 3 }],
    [{ op: "points", sph: { text: "1e300 0 0" }, gridCoordinates: false }], [{ op: "points", sph: { text: "0 0 0\0" } }], [{ op: "points" }],
    [box, { ...solid, meshes: [{ ...cube, interior: [3, 0, 0] }] }], [box, { ...solid, meshes: [{ ...cube, faces: cube.faces.slice(0, 6) }] }],
    [box, { ...solid, meshes: [{ ...cube, vertices: cube.vertices.slice(0, 7) }] }], [box, { ...solid, meshes: [{ ...cube, scale: NaN }] }],
    [box, { ...cable, pattern: "CENTERED" }], [box, { ...cable, segments: [{ nodes: [0, 2], owns: [true, true] }] }],
    [box, { ...cable, segments: [{ nodes: [0, 1], owns: [true] }] }],
]) await assert.rejects(build(...ops), JSON.stringify(ops.at(-1)).slice(0, 120));

// The data section takes 2^20 values and the point files 2^22 characters. One call stays below 96 MiB.
const many = n => ({ ...cube, vertices: [...cube.vertices, ...Array(n - 8).fill([0, 0, 0])] });
await build(box, { ...solid, meshes: Array(5).fill(many(65536)) });
const peakMesh = memory.buffer.byteLength;
await assert.rejects(build(box, { ...solid, meshes: Array(6).fill(many(65536)) }));
const line = "0 0 0\n", fill = n => "# ".padEnd(n - line.length - 1, "x") + "\n" + line;
const peaks = [peakMesh];
await build({ op: "points", sph: { text: fill(2 ** 22) } }).catch(() => null);
peaks.push(memory.buffer.byteLength);
await assert.rejects(build({ op: "points", sph: { text: fill(2 ** 22 + 1) } }));
assert.ok(Math.max(...peaks) < 96 * 2 ** 20, `memory ${peaks}`);

// The wave tank of data/yaml/fsi/wave_tank at a spacing of 0.1 m with the piston of the file, but in motion from the start.
const folder = new URL("../../data/yaml/fsi/wave_tank/", import.meta.url), files = {};
for (const name of ["mbs", "mbs_model", "mbs_solver", "sph", "sph_model", "sph_solver"]) files[`${name}.yaml`] = await readFile(new URL(`${name}.yaml`, folder), "utf8");
const swap = (name, from, to) => { assert.equal(files[name].split(from).length, 2, from); files[name] = files[name].replace(from, to); };
swap("sph_solver.yaml", "initial_spacing: 0.025", "initial_spacing: 0.1");
assert.match(files["sph_solver.yaml"], /shifting_method: DIFFUSION\b/);
swap("sph_model.yaml", "delay: 0.25", "delay: 0");
// The ball stays clear of the water of 0.4 m in the first steps.
swap("mbs_model.yaml", "location: [0, 0, 0.6]", "location: [2.5, 0, 0.9]");
const fsi = await createSphFsiFromYaml(module, await readFile(new URL("fsi_wave_tank.yaml", folder), "utf8"), files);
const start = fsi.state();
assert.equal(start.bodies.length, 2);
const [ball, piston] = start.bodies.map(b => b.id);
assert.ok(fsi.isFsiSolid(ball) && fsi.isFsiSolid(piston) && !fsi.isFsiSolid(97));
assert.ok(fsi.numBce(ball) > 0 && fsi.numBce(piston) > 0);
assert.equal(start.fluid + start.wall + fsi.numBce(ball) + fsi.numBce(piston), fsi.markers);
assert.throws(() => fsi.numBce(97));
for (let i = 0; i < 5; i++) {
    fsi.step();
    const { time, bodies: [b, w] } = fsi.state();
    // The law is amplitude sin(2 pi f t + phase) + shift = 0.1 (1 - cos(2 pi t)), along X. The motor takes the value and rate
    // that the function has at the start of the step (ChLinkMotorLinearPosition).
    const h = 1e-4, t0 = 2 * Math.PI * (time - h), x = 0.1 * (1 - Math.cos(t0)) + h * 0.2 * Math.PI * Math.sin(t0);
    assert.ok(Math.abs(w.position[0] - start.bodies[1].position[0] - x) < 1e-10, `${time}: ${w.position} ${x}`);
    assert.ok(Math.abs(b.velocity[2] + 9.8 * time) < 1e-10);
}

// BCEShift, SPHMoveAABB2AABB and WriteReconstructedSurface on a tank after one step.
const run = await createSphRun(module, { problem: "cfd", spacing: 0.1, h: 0.1, density: 1000, viscosity: 1e-3, soundSpeed: 10,
    layers: 2, zeroHeight: 0.4, box: { size: [0.4, 0.4, 0.4], sides: 0x3F & ~(1 << 4) }, bodies: [{ pos: [0, 0, 0.9], shapes: [{ kind: "sphere", radius: 0.15 }] }] });
run.step(1e-4);
const first = run.state();
assert.equal(first.fluid + first.wall + run.numBce(0), run.markers);
assert.throws(() => run.numBce(1));
assert.throws(() => run.shiftBoundary([NaN, 0, 0]));
assert.throws(() => run.moveParticles({ min: [-1, -1, -0.05], max: [1, 1, 0.05] }, { min: [0.5, 0, 0], max: [1, 1, 1] }, 0.1));
assert.throws(() => run.moveParticles({ min: [-1, -1, -0.05], max: [1, 1, 0.05] }, { min: [0, 0, 0], max: [1, 1, 1] }, NaN));
assert.deepEqual(run.state(), first);
const state = m => [m.rho, m.pressure, m.viscosity, m.code];
run.shiftBoundary([0.1, 0, -0.2]);
const shifted = run.state();
shifted.markers.slice(first.fluid, first.fluid + first.wall).forEach((m, i) => {
    all(m.position, first.markers[first.fluid + i].position.map((x, k) => x + [0.1, 0, -0.2][k]), "shift");
    assert.deepEqual(state(m), [1000, 0, 1e-3, 0]);
});
assert.deepEqual(shifted.markers.slice(0, first.fluid), first.markers.slice(0, first.fluid));
// SPHShift takes the particles and leaves the walls; the way back puts them on their old places.
assert.throws(() => run.shiftParticles([0, Infinity, 0]));
assert.deepEqual(run.state(), shifted);
run.shiftParticles([0.5, 0, 0.25]);
const lifted = run.state();
lifted.markers.slice(0, first.fluid).forEach((m, i) => {
    all(m.position, first.markers[i].position.map((x, k) => x + [0.5, 0, 0.25][k]), "shift");
    assert.deepEqual([state(m), m.velocity], [[1000, 0, 1e-3, -1], [0, 0, 0]]);
});
assert.deepEqual(lifted.markers.slice(first.fluid), shifted.markers.slice(first.fluid));
run.shiftParticles([-0.5, 0, -0.25]);
const low = first.markers.slice(0, first.fluid).filter(m => m.position[2] < 0.05).length;
assert.equal(run.moveParticles({ min: [-1, -1, -0.05], max: [1, 1, 0.05] }, { min: [6, 0, 7], max: [10, 4, 7] }, 0.1), low);
run.state().markers.slice(0, low).forEach((m, k) => {
    all(m.position, [(6 + k % 5) * 0.1, Math.floor(k / 5) * 0.1, 0.7], "grid point");
    assert.deepEqual([state(m), m.velocity], [[1000, 0, 1e-3, -1], [0, 0, 0]]);
});
// The lowest walls move alone, before the other walls.
{
    const before = run.state(), box = { min: [-9, -9, -9], max: [9, 9, Math.min(...before.markers.map(m => m.position[2])) + 0.01] };
    const walls = m => m.slice(before.fluid, before.fluid + before.wall), low = walls(before.markers).filter(m => m.position[2] < box.max[2]).length;
    assert.throws(() => run.moveParticles(box, { min: [0, 0, 9], max: [9, 9, 9] }, 0.1, { walls: 1 }));
    assert.equal(run.moveParticles(box, { min: [0, 0, 9], max: [9, 9, 9] }, 0.1, { walls: true }), low);
    const after = run.state();
    assert.ok(low > 0 && low < before.wall);
    walls(after.markers).slice(0, low).forEach((m, k) => {
        all(m.position, [k % 10 * 0.1, Math.floor(k / 10) % 10 * 0.1, 0.9 + Math.floor(k / 100) * 0.1], "grid point");
        assert.deepEqual(state(m), [1000, 0, 1e-3, 0]);
    });
    assert.deepEqual(walls(after.markers).slice(low), walls(before.markers).filter(m => m.position[2] >= box.max[2]));
    assert.deepEqual(after.markers.slice(0, before.fluid), before.markers.slice(0, before.fluid));
}
const surface = run.reconstructedSurface("out", "surf", { smoothingLength: 2, cubeSize: 0.75, surfaceThreshold: 0.5, quiet: true });
assert.equal(surface.file.name, "out/surf.json");
assert.equal(JSON.parse(surface.file.text).length, first.fluid);
assert.equal(surface.command, "splashsurf reconstruct out/surf.json  -r 0.050000 -l 2.000000 -c 0.750000 -t 0.500000 -q  --subdomain-grid=on    -o out/surf.obj &");
assert.throws(() => run.reconstructedSurface("out", "surf", { cubeSize: NaN }));

// #776, utest_FSI-SPH_flex2D_pruning.cpp. Check the exact three layers under test.
for (const [pattern, omit, otherOmit, bottom, solidCount] of [
    ["CENTERED", true, false, 3, 30], ["INWARD", false, true, 2, 30], ["OUTWARD", false, true, 4, 30],
    ["CENTERED", true, true, 3, 24], ["CENTERED", false, false, 3, 36],
]) {
    const expected = new Set();
    for (let x = -4; x <= 4; ++x) for (let y = -4; y <= 4; ++y) for (let z = 0; z <= 8; ++z) {
        if (z < bottom || z >= bottom + 3 || x < 0 || y < 0 || x + y > 2) expected.add([x, y, z].join());
    }
    const shell = (z, pattern, removeCenter, checkEmbedded) => ({
        nodes: [[0, 0, z], [0.09, 0, z], [0, 0.09, z]], pattern, removeCenter, checkEmbedded,
        triangles: [{ nodes: [0, 1, 2], ownsNode: [true, true, true], ownsEdge: [true, true, true] }],
    });
    const a = shell(0.2, pattern, omit, true), b = shell(0.35, "CENTERED", otherOmit, false);
    for (const meshes of [[a, b], [b, a]]) {
        const system = await createSphRun(module, { spacing: 0.05, layers: 3, viscosity: 1,
            box: { size: [0.4, 0.4, 0.4], sides: 0 }, meshes });
        const { fluid, markers } = system.state();
        assert.equal(fluid, 711);
        assert.equal(markers.filter(m => m.code === 3).length, solidCount);
        const cells = markers.filter(m => m.code === -1).map(m => m.position.map(x => Math.round(x / 0.05)).join());
        assert.deepEqual(new Set(cells), expected);
    }
}

close(0, 0, "end");
console.log(`sph_wavetank: ${cases.size} cases, largest relative error ${largest()}, memory ${Math.max(...peaks) / 2 ** 20} MiB`);

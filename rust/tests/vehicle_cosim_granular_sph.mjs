// The granular SPH terrain node of the vehicle co-simulation through Wasm (createCosimTerrain, "GRANULAR_SPH") against
// the table of vehicle_cosim_granular_sph.rs (src/tests/rust/vehicle-cosim-granular-sph.sh); then the largest accepted
// patch with its memory and the rejections.
// Usage: node rust/tests/vehicle_cosim_granular_sph.mjs WASM
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import { createCosimTerrain } from "../web/chrono.mjs";

const wasm = readFileSync(process.argv[2]);
const table = readFileSync(new URL("vehicle-cosim-granular-sph.csv", import.meta.url), "utf8").trim().split("\n");
const DT = 1e-3, STEP = 2.5e-4, MIB = 1 << 20;
// Declared in vehicle_cosim_granular_sph.rs: force, moment, pose and speed of the obstacle, forces that depend on the cohesion.
const TOL = [5e-15, 2e-14, 1e-14, 2e-13, 1e-4];

const fields = (kind, scene) => table.filter(l => l.startsWith(`${kind},${scene},`)).map(l => l.split(",").slice(2));
const rows = (kind, scene) => fields(kind, scene).map(r => r.filter(x => x !== "").map(Number));
const decode = hex => Buffer.from(hex, "hex").toString("utf8");
const norm = v => Math.sqrt(v.reduce((s, x) => s + x * x, 0));
const diff = (a, b) => norm(a.map((x, i) => x - b[i]));
const chunks = (v, n) => Array.from({ length: v.length / n }, (_, k) => v.slice(n * k, n * k + n));
const state = v => ({ position: v.slice(0, 3), rotation: v.slice(3, 7), velocity: v.slice(7, 10), angularVelocity: v.slice(10, 13) });
const sorted = t => {
    const [first, ...rest] = t.split("\n").slice(0, -1);
    return first === undefined ? "" : [first, ...rest.sort()].map(l => `${l}\n`).join("");
};
const turn = (axis, a) => [Math.cos(a / 2), ...axis.map(x => x * Math.sin(a / 2))];

const spec = (density, cohesion, patch) => JSON.stringify({ Type: "GRANULAR_SPH", ...patch, "Granular material": { Radius: 0.02, Density: density, Cohesion: cohesion } });
const box = { "Patch dimensions": { Length: 0.48, Width: 0.32, Depth: 0.12 } };
const PATCH = spec(1700, 0, box);
const FILES = spec(1500, 0, { "Patch data files": { "SPH particles file": "sph.txt", "BCE markers file": "bce.txt", "Path file": "path.txt" } });
const PATH = "3 3\n0 0 0\n0.2 0.01 0.02\n0.4 0.05 0.04\n";
const SOFT = [0.7, 0.2, 1e6, 0.3, 4e4, 60, 3e4, 25], HARD = [0.4, 0.1, 5e6, 0.25, 9e4, 80, 5e4, 40];

const wheel = { materials: [SOFT], cylinders: [{ position: [0, 0, 0], rotation: turn([1, 0, 0], Math.PI / 2), radius: 0.09, length: 0.1 }] };
const block = {
    materials: [HARD], boxes: [{ position: [0.01, 0, 0], rotation: turn([0, 0, 1], 0.3), lengths: [0.1, 0.08, 0.06] }],
    spheres: [{ position: [0, 0, 0.04], radius: 0.05 }],
};
const ball = { materials: [HARD], spheres: [{ position: [0, 0, 0], radius: 0.06 }] };
// The bent sheet of the generator; `ordered` numbers the vertices in the order of the faces.
function sheet(s, ordered) {
    let vertices = [], faces = [0, 1, 2, 4, 5, 6].flatMap(a => [[a, a + 1, a + 5], [a, a + 5, a + 4]]);
    for (let j = 0; j < 3; j++) for (let i = 0; i < 4; i++) {
        const x = (i - 1.5) * s, y = (j - 1) * s;
        vertices.push([x, y, 0.4 * (x * x + 0.7 * y * y)]);
    }
    if (ordered) {
        const order = [...new Set(faces.flat())];
        vertices = order.map(v => vertices[v]);
        faces = faces.map(f => f.map(v => order.indexOf(v)));
    }
    return { materials: [SOFT], meshes: [{ vertices, faces }] };
}
// block.obj of the generator, in single precision as Chrono reads it.
const corner = b => Math.fround(b ? 0.075 : -0.075);
const cube = Array.from({ length: 8 }, (_, i) => `v ${corner(i & 1)} ${corner(i & 2)} ${corner(i & 4)}\n`).join("")
    + [[0, 2, 1], [1, 2, 3], [4, 5, 6], [5, 7, 6], [0, 1, 4], [1, 5, 4], [2, 6, 3], [3, 6, 7], [0, 4, 2], [2, 4, 6], [1, 3, 5], [3, 7, 5]]
        .map(f => `f ${f.map(i => i + 1).join(" ")}\n`).join("");
const obstacle = {
    mesh: cube, name: "block", density: 900, position: [0.34, 0, 0.13], rotation: turn([0, 0, 1], Math.PI / 2),
    box: { center: [0, 0, 0], dimensions: [0.15, 0.15, 0.15] }, material: HARD,
};
function pointFiles() {
    let particles = "", markers = "";
    for (let i = -2; i < 13; i++) for (let j = -6; j < 7; j++) for (let k = -2; k < 4; k++) {
        const floor = i > 5 ? 1 : 0, column = 1 <= i && i <= 9 && Math.abs(j) <= 3, line = `${i} ${j} ${k}\n`;
        if (column && floor <= k && k <= 2 + floor) particles += line;
        else if (!column || k < floor) markers += line;
    }
    return { particles, markers, path: PATH };
}
const place = (geometry, locations) => geometry.map((g, i) => ({ loadMass: 20 + 5 * i, geometry: g, location: locations[i] }));

async function scene(k) {
    const cases = {
        0: [PATCH, "BODY", place([wheel, block], [[0.14, 0.04, 0.19], [0.36, -0.04, 0.15]])],
        1: [PATCH, "BODY", place([ball, wheel], [[0.34, 0.01, 0.273], [0.12, 0.04, 0.19]])],
        3: [PATCH, "MESH", place([sheet(0.07, true), sheet(0.05, true)], [[0.14, 0, 0.12], [0.36, 0.02, 0.13]])],
        4: [PATCH, "MESH", place([sheet(0.07, false), sheet(0.05, false)], [[0.14, 0, 0.12], [0.36, 0.02, 0.13]])],
        5: [FILES, "BODY", place([ball], [[0.2, 0, 0.13]])],
    };
    cases[2] = cases[1];
    cases[6] = [spec(1700, 300, box), ...cases[0].slice(1)];
    const [text, kind, objects] = cases[k];
    const node = await createCosimTerrain(wasm, text, { kind: "GRANULAR_SPH", stepSize: STEP, compiledQuirks: k === 2 || k === 4 });
    if (k === 1 || k === 2) node.addObstacle(obstacle);
    if (k === 5) node.setPatchFiles(pointFiles());
    return { node, kind, objects };
}

const worst = [0, 0, 0, 0, 0];
const measure = (scene, i, e) => {
    assert.ok(e <= TOL[i], `scene ${scene} entry ${i}: ${e}`);
    worst[i] = Math.max(worst[i], e);
};
for (let k = 0; k < 7; k++) {
    const { node, kind, objects } = await scene(k);
    node.initialize(kind, objects);
    const p = rows("P", k)[0], summary = node.summary();
    assert.deepEqual([summary.supportsMesh, ...summary.dimensions, summary.initHeight], [p[0] === 1, ...p.slice(1, 4)]);
    assert.equal(summary.type, "GRANULAR_SPH");
    assert.equal(node.settingsInfo(), decode(fields("J", k)[0][0]));
    const files = new Map([...node.outputFiles(k), ["vis_00000.csv", node.visualizationParticles()]]);
    assert.equal(files.size, fields("Q", k).length);
    for (const [name, hex] of fields("Q", k)) assert.equal(sorted(files.get(name)), decode(hex), `scene ${k} ${name}`);

    const mesh = kind === "MESH", n = objects.length;
    const states = rows(mesh ? "V" : "X", k), forces = rows(mesh ? (k === 4 ? "N" : "A") : "F", k), obstacles = rows("O", k);
    const largest = (size, at) => Math.max(1e-3, ...forces.flatMap(f => chunks(f.slice(2), size).map(v => norm(v.slice(at, at + 3)))));
    const scale = mesh ? [largest(4, 1)] : [largest(9, 3), largest(9, 6)];
    let particles;
    for (let step = 0; step < states.length / n; step++) {
        for (let i = 0; i < n; i++) {
            const s = states[step * n + i].slice(2), f = forces[step * n + i].slice(2);
            if (mesh) {
                node.moveMesh(i, s.slice(0, s.length / 2), s.slice(s.length / 2));
                const loads = node.meshForces(i), want = chunks(f, 4);
                assert.deepEqual(loads.map(l => l.vertex), want.map(w => w[0]));
                loads.forEach((l, j) => measure(k, 0, diff(l.force, want[j].slice(1)) / scale[0]));
            } else {
                node.moveBody(i, state(s));
                const load = node.bodyForce(i);
                assert.deepEqual(load.point, f.slice(0, 3));
                const cohesive = k === 6 && step === 2;
                measure(k, cohesive ? 4 : 0, diff(load.force, f.slice(3, 6)) / scale[0]);
                measure(k, cohesive ? 4 : 1, diff(load.moment, f.slice(6)) / scale[1]);
            }
        }
        if (k === 6 && step === 1) particles = node.visualizationParticles();
        if (k === 6 && step === 2) break;
        node.advance(k === 6 ? STEP : DT);
        if (obstacles[step]) {
            const a = node.obstacle(0), b = state(obstacles[step].slice(2));
            measure(k, 2, Math.max(diff(a.position, b.position), 2 * diff(a.rotation, b.rotation)));
            measure(k, 3, Math.max(diff(a.velocity, b.velocity), diff(a.angularVelocity, b.angularVelocity)));
        }
    }
    // The particles after the last exchange (scene 6: after the second) as six digits of the reference: position, velocity, |U|, density, pressure.
    const lines = (particles ?? node.visualizationParticles()).split("\n").slice(1, -1).map(l => l.split(",").map(Number));
    const want = rows("D", k).map(r => r.slice(3)).sort((a, b) => a[0] - b[0]);
    assert.equal(lines.length, want.length);
    for (const l of lines) {
        const near = want.find(w => diff(l.slice(0, 3), w) < 2e-6);
        assert.ok(near && diff(l.slice(3, 6), near.slice(3, 6)) <= 1e-5 * norm(near.slice(3, 6)) + 1e-9 && Math.abs(l[8] - near[7]) <= 1e-5 * Math.abs(near[7]) + 1e-9, `scene ${k}: ${l}`);
    }
    if (obstacles.length > 0) {
        const file = decode(fields("K", k)[0][0]), id = Number(file.split("\n")[2].split(",")[0]);
        const [got, w] = [node.visualizationFile(id), file].map(t => t.split(/[\n,]/));
        assert.equal(got.length, w.length);
        got.forEach((x, i) => assert.ok(x === w[i] || Math.abs(x - w[i]) <= 1e-5 * Math.max(Math.abs(w[i]), 1e-6), `${x} ${w[i]}`));
    }
}

// Rejections leave the node as it was.
const open = (text = PATCH, options = {}) => createCosimTerrain(wasm, text, { kind: "GRANULAR_SPH", stepSize: STEP, ...options });
for (const [from, to] of [["GRANULAR_SPH", "SCM"], ['"Depth":0.12', '"Depth":0'], ['"Radius":0.02', '"Radius":1e999'], ['"Cohesion":0', '"Cohesion":-1']]) {
    assert.ok(PATCH.includes(from));
    await assert.rejects(open(PATCH.replace(from, to)), RangeError);
}
await assert.rejects(open(PATCH, { contactMethod: "NSC" }), RangeError);
await assert.rejects(open(PATCH, { stepSize: 0 }), RangeError);
{
    const { node, kind, objects } = await scene(1);
    const refused = calls => calls.forEach((f, i) => assert.throws(f, RangeError, `call ${i}`));
    refused([
        () => node.advance(DT), () => node.obstacle(0), () => node.visualizationParticles(), () => node.outputFiles(0), () => node.bed(), () => node.settle(),
        () => node.setCheckpoint("0\n"), () => node.setNumThreads(2), () => node.setWallThickness(0.1), () => node.setPatchFiles(pointFiles()),
        () => node.addObstacle({ ...obstacle, density: 0 }), () => node.addObstacle({ ...obstacle, mesh: "v 0 0 0\n" }),
        () => node.initialize(kind, [{ ...objects[0], location: [0, 0] }]), () => node.initialize(kind, [{ ...objects[0], location: [NaN, 0, 0] }]),
        () => node.initialize(kind, [{ ...objects[0], geometry: { ...ball, hulls: 1 } }]),
    ]);
    node.initialize(kind, objects);
    node.advance(DT);
    const picture = () => JSON.stringify([node.summary(), node.obstacle(0), node.outputFiles(0), node.bodyForce(0), node.bodyForce(1)]);
    const before = picture(), good = state(rows("X", 1)[0].slice(2));
    refused([
        () => node.initialize(kind, objects), () => node.addObstacle(obstacle), () => node.advance(-1), () => node.advance(NaN), () => node.advance(1e6), () => node.advance(4097 * STEP),
        () => node.moveBody(0, { ...good, position: [Infinity, 0, 0] }), () => node.moveBody(2, good), () => node.moveMesh(0, [0, 0, 0], [0, 0, 0]),
        () => node.setObstacle(1, good), () => node.setObstacle(0, { ...good, rotation: [0, 0, 0, 0] }), () => node.outputFiles(-1), () => node.meshForces(0),
    ]);
    assert.equal(picture(), before);
}
{
    const node = await open(FILES), files = pointFiles();
    const [kind, objects] = ["BODY", place([ball], [[0.2, 0, 0.13]])];
    for (const bad of [{ particles: "" }, { particles: "0 0\n" }, { path: "1 3\n0 0 0\n" }, { markers: "a\0b" }, { particles: " ".repeat(4 << 20) }]) {
        assert.throws(() => node.setPatchFiles({ ...files, ...bad }), RangeError);
        assert.throws(() => node.initialize(kind, objects), RangeError);
    }
    node.setPatchFiles(files);
    node.initialize(kind, objects);
}

// The widest box patch of 1.2 m x 0.2 m, and one grid step more, which the marker limit of the solver refuses.
const sized = width => open(spec(1700, 0, { "Patch dimensions": { Length: 1.2, Width: width, Depth: 0.2 } }));
{
    const node = await sized(84 * 0.04), balls = place([ball], [[0.6, 0, 0.27]]);
    node.initialize("BODY", balls);
    node.advance(STEP);
    assert.equal(node.visualizationParticles().split("\n").length - 2, 15810);
    assert.ok(node.memoryBytes() < 96 * MIB, `${node.memoryBytes()} bytes`);
    worst.push(node.memoryBytes() / MIB);
    const above = await sized(85 * 0.04);
    assert.throws(() => above.initialize("BODY", balls), RangeError);
}
// The most mesh objects over a wide patch, strips of 17 vertices; one object or, with 32 vertices each, one vertex more is refused.
{
    const strip = n => ({ materials: [SOFT], meshes: [{
        vertices: Array.from({ length: n }, (_, i) => [0.03 * (i >> 1), 0.015 * (i & 1), 0]),
        faces: Array.from({ length: n - 2 }, (_, i) => i & 1 ? [i, i + 2, i + 1] : [i, i + 1, i + 2]),
    }] });
    const objects = (count, n, last = n) => Array.from({ length: count }, (_, i) => ({
        loadMass: 1, geometry: strip(i === count - 1 ? last : n), location: [0.01 + 0.47 * (i % 4), 0.02 * (i >> 2) - 0.64, 0.1],
    }));
    const node = await open(spec(1700, 0, { "Patch dimensions": { Length: 1.9, Width: 1.3, Depth: 0.08 } }));
    assert.throws(() => node.initialize("MESH", objects(256, 32, 33)), RangeError);
    assert.throws(() => node.initialize("MESH", objects(257, 17)), RangeError);
    node.initialize("MESH", objects(256, 17));
    node.advance(STEP);
    assert.ok(node.memoryBytes() < 96 * MIB, `${node.memoryBytes()} bytes`);
    worst.push(node.memoryBytes() / MIB);
}
const [force, moment, pose, speed, cohesive, patch, meshes] = worst;
console.log(`vehicle_cosim_granular_sph.mjs: seven scenes, force ${force.toExponential(1)}, moment ${moment.toExponential(1)}, obstacle ` +
    `${pose.toExponential(1)} m ${speed.toExponential(1)} m/s, cohesive soil ${cohesive.toExponential(1)}; ${patch.toFixed(0)} MiB with 15810 particles, ${meshes.toFixed(0)} MiB with 256 meshes`);

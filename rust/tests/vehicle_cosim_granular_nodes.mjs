// The granular terrain nodes of the vehicle co-simulation through Wasm (createCosimTerrain): the OMP node against the
// table of vehicle_cosim_granular_nodes.rs (src/tests/rust/vehicle-cosim-granular-nodes.sh), the DEM node as in
// vehicle_cosim_granular_dem.rs; then the limits with their memory and the rejections.
// Usage: node rust/tests/vehicle_cosim_granular_nodes.mjs WASM
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import { createCosimTerrain, createSynLanes } from "../web/chrono.mjs";

const wasm = readFileSync(process.argv[2]);

const DT = 1e-3, MIB = 1 << 20;
// Declared in vehicle_cosim_granular_nodes.rs.
const LOAD_TOL = 1e-12, STATE_TOL = 1e-12;

function fixture(name) {
    const table = readFileSync(new URL(name, import.meta.url), "utf8").trim().split("\n");
    const fields = (kind, scene) => table.filter(l => l.startsWith(`${kind},${scene},`)).map(l => l.split(",").slice(2));
    const rows = (kind, scene) => fields(kind, scene).map(r => r.map(Number));
    const text = (kind, scene, k = 0) => Buffer.from(fields(kind, scene)[k][0], "hex").toString("utf8");
    return { rows, text };
}
const current = fixture("vehicle-cosim-granular-nodes.csv");
const legacy = fixture("vehicle-cosim-granular-nodes-legacy.txt");
const { rows, text } = current;
const norm = v => Math.sqrt(v.reduce((s, x) => s + x * x, 0));
const diff = (a, b) => norm(a.map((x, i) => x - b[i]));
const chunks = (v, n) => Array.from({ length: v.length / n }, (_, k) => v.slice(n * k, n * k + n));
const state = v => ({ position: v.slice(0, 3), rotation: v.slice(3, 7), velocity: v.slice(7, 10), angularVelocity: v.slice(10, 13) });

const SOFT = [0.7, 0.2, 1e6, 0.3, 4e4, 60, 3e4, 25], HARD = [0.4, 0.1, 5e6, 0.25, 9e4, 80, 5e4, 40];
const dry = m => [m[0], 0, ...m.slice(2)];

// The bent sheet of the generator, its faces turned down.
function sheet(material) {
    const vertices = [];
    for (let j = 0; j < 3; j++) for (let i = 0; i < 4; i++) {
        const x = (i - 1.5) * 0.045, y = (j - 1) * 0.045;
        vertices.push([x, y, 0.4 * (x * x + 0.7 * y * y)]);
    }
    return { materials: [material], meshes: [{ vertices, faces: [0, 1, 2, 4, 5, 6].flatMap(a => [[a, a + 5, a + 1], [a, a + 4, a + 5]]) }] };
}
const bodies = f => ["BODY", [
    { loadMass: 8, geometry: { materials: [f(HARD)], spheres: [{ position: [0, 0, 0], radius: 0.05 }] } },
    { loadMass: 5, geometry: sheet(f(SOFT)) },
]];
const plate = ["MESH", [{ loadMass: 6, geometry: sheet(SOFT) }]];

// The reader of the C++ rounds the vertices to single precision.
const single = obj => obj.replace(/^v .*$/gm, l => `v ${l.split(" ").slice(1).map(x => Math.fround(x)).join(" ")}`);
const obstacle = (scene, material) => ({
    mesh: single(text("K", scene)), density: 900, position: [scene === 0 ? 0.29 : 0.315, 0.02, 0.1355], rotation: [Math.cos(0.2), 0, 0, Math.sin(0.2)],
    box: { center: [0, 0, 0], dimensions: [0.1, 0.1, 0.1] }, material,
});

// Words equal, numbers within one unit of the last of their six digits.
function sameText(got, want) {
    const [g, w] = [got, want].map(t => t.trim().split(/\s+/));
    assert.equal(g.length, w.length);
    g.forEach((x, i) => {
        if (x !== w[i]) assert.ok(Math.abs(x - w[i]) <= 1.01e-5 * Math.max(Math.abs(w[i]), 1e-9), `${x} ${w[i]}`);
    });
}

const worst = { load: 0, obstacle: 0, bed: 0 };
function replay(scene, node, [kind, objects], obstacles, settling, quirks = true) {
    const { rows, text } = quirks ? legacy : current;
    const measure = (key, e, bound) => {
        assert.ok(e < bound, `scene ${scene}: ${key} ${e}`);
        worst[key] = Math.max(worst[key], e);
    };
    assert.ok(node.settle(settling) > 0);
    assert.equal(node.settingsInfo(), text("K", scene, obstacles));
    const info = text("K", scene, obstacles + 1);
    if (quirks) sameText(node.settlingInfo(Number(info.trim().split(/\s+/).pop())), info);
    const p = rows("P", scene)[0], s = node.summary();
    assert.deepEqual([Number(s.supportsMesh), ...s.dimensions, node.bed().particles, s.contacts], p);
    const q = rows("Q", scene), o = rows("O", scene);
    const check = k => {
        const b = node.bed();
        const got = [node.summary().initHeight, b.kineticEnergy, b.height, b.packingDensity, b.depth];
        if (quirks) got.forEach((x, i) => measure("bed", Math.abs(x - q[k][i + 1]), STATE_TOL));
        if (obstacles) {
            const a = node.obstacle(0), w = state(o[k].slice(2));
            for (const key of Object.keys(w)) measure("obstacle", diff(a[key], w[key]), STATE_TOL);
        }
    };
    check(0);
    node.initialize(kind, objects);
    const mesh = kind === "MESH", n = objects.length;
    const states = rows(mesh ? "V" : "X", scene), loads = rows(mesh ? "N" : "F", scene), counts = rows("C", scene);
    const scale = objects.map((_, i) => Math.max(...loads.filter(r => r[1] === i)
        .flatMap(r => mesh ? chunks(r.slice(2), 4).map(c => norm(c.slice(1))) : [norm(r.slice(5, 8)), norm(r.slice(8, 11))])));
    let report = "";
    counts.forEach(([, contacts], k) => {
        for (let i = 0; i < n; i++) {
            const v = states[k * n + i].slice(2), want = k > 0 && loads[(k - 1) * n + i].slice(2);
            if (mesh) {
                const half = v.length / 2;
                node.moveMesh(i, v.slice(0, half), v.slice(half));
                report += node.meshReport(i, v.slice(0, half), v.slice(half));
                if (!want) continue;
                const got = node.meshForces(i), list = chunks(want, 4);
                assert.deepEqual(got.map(f => f.vertex), list.map(w => w[0]));
                got.forEach((f, j) => measure("load", diff(f.force, list[j].slice(1)) / scale[i], LOAD_TOL));
                continue;
            }
            node.moveBody(i, state(v));
            if (!want) continue;
            const f = node.bodyForce(i);
            assert.deepEqual(f.point, want.slice(0, 3));
            measure("load", Math.max(diff(f.force, want.slice(3, 6)), diff(f.moment, want.slice(6, 9))) / scale[i], LOAD_TOL);
        }
        node.advance(DT);
        assert.equal(node.summary().contacts, contacts, `scene ${scene}: contacts of exchange ${k}`);
        check(k + 1);
    });
    if (mesh) assert.equal(report, text("K", scene, obstacles + 2));
    sameText(node.checkpoint(), text("L", scene));
}

const omp = (spec, options) => createCosimTerrain(wasm, spec, { kind: "GRANULAR_OMP", stepSize: 1e-4, ...options });
for (const compiledQuirks of [true, false]) {
    const node = await omp(text("J", 0), { compiledQuirks });
    node.setWallThickness(0.05);
    node.addObstacle(obstacle(0, HARD));
    replay(0, node, bodies(m => m), 1, { time: 5e-4, outputFps: 4000 }, compiledQuirks);
    assert.equal(node.settlingFiles().length, 2);
    // By default the obstacle is not counted in the height of the bed.
    assert.equal(node.summary().initHeight > 0.13, compiledQuirks);
}
{
    const node = await omp(JSON.stringify({
        Type: "GRANULAR_OMP", "Patch dimensions": { Length: 0.36, Width: 0.2 }, "Granular material": { Radius: 0.02, Density: 2000 },
        "Material properties": {
            "Coefficient of friction": 0.8, "Coefficient of restitution": 0.1, "Young modulus": 2e5, "Poisson ratio": 0.3, "Cohesion pressure": 0,
            Kn: 1e5, Gn: 1e2, Kt: 1e5, Gt: 1e2,
        },
        "Particle generation": { "Sampling method": "REGULAR_GRID", "Separation factor": 1.001, "Initial height": 0.12, "Initialize in layers": false },
        "Simulation settings": {
            "Normal contact model": "Hooke", "Tangential displacement model": "OneStep", "Use material properties": false,
            "Proxy contact radius": 0.003, "Fix proxies": true,
        },
    }), { stepSize: 5e-4, compiledQuirks: true });
    node.setWallThickness(0.1);
    node.setNumThreads(3);
    replay(1, node, bodies(m => m), 0, { energy: 1.5e-3 });
    assert.equal(node.summary().threads, 3);
}
{
    const node = await omp(text("J", 2), { stepSize: 5e-4, contactMethod: "NSC", compiledQuirks: true });
    node.addObstacle(obstacle(2, dry(HARD)));
    replay(2, node, bodies(dry), 1, { time: 1e-3 });
}
{
    const node = await omp(text("J", 3), { compiledQuirks: true });
    node.addObstacle(obstacle(3, HARD));
    replay(3, node, plate, 1, { time: 5e-4 });
}

// CalcBarycentricCoords.
const lanes = await createSynLanes(wasm);
for (const r of rows("B", 0)) {
    const [a, b, c, p, want] = chunks([0, ...r].slice(1), 3);
    assert.ok(diff([...lanes.barycentric(p, a, b, c)], want) < 1e-14);
}

const refused = f => assert.throws(f, RangeError);
const spec = text("J", 0), kept = node => JSON.stringify([node.summary(), node.settingsInfo()]);
{
    const node = await omp(spec), good = obstacle(0, HARD);
    refused(() => node.bed());
    refused(() => node.settlingInfo());
    for (const bad of [-1, NaN, Infinity, "0.1"]) refused(() => node.setWallThickness(bad));
    for (const bad of [{ density: 0 }, { rotation: [2, 0, 0, 0] }, { position: [NaN, 0, 0] }]) refused(() => node.addObstacle({ ...good, ...bad }));
    node.addObstacle(good);
    for (const bad of [{ time: -1 }, { time: NaN }, { time: 1e9 }, { energy: -1 }, { outputFps: -1 }, { outputFps: Infinity }]) refused(() => node.settle(bad));
    refused(() => node.bed());
    node.settle({ time: 1e-4 });
    const before = kept(node);
    refused(() => node.setWallThickness(0.2));
    refused(() => node.addObstacle(good));
    refused(() => node.visualizationParticles());
    refused(() => node.initialize("MESH", bodies(m => m)[1]));
    refused(() => node.settle({ time: 1e9 }));
    assert.equal(kept(node), before);
    node.initialize(...plate);
    refused(() => node.settle({ time: 1e-4 }));
    refused(() => node.meshReport(1, [0, 0, 0], [0, 0, 0]));
    refused(() => node.meshReport(0, [0, 0, 0], [0, 0, 0]));
    refused(() => node.meshReport(0, Array(36).fill(NaN), Array(36).fill(0)));
    const o = node.obstacle(0);
    refused(() => node.setObstacle(0, { ...o, velocity: [0, Infinity, 0] }));
    refused(() => node.setObstacle(1, o));
    assert.deepEqual(node.obstacle(0), o);
}
for (const kind of ["GRANULAR_DEM", "SCM", "RIGID"]) await assert.rejects(createCosimTerrain(wasm, spec, { kind }), RangeError);
await assert.rejects(createCosimTerrain(wasm, spec, { kind: "GRANULAR_SPH" }), RangeError);
await assert.rejects(omp(spec, { stepSize: 0 }), RangeError);

// The DEM node: an obstacle, a body with a material of its own and the files.
const demSpec = JSON.stringify({
    Type: "GRANULAR_DEM", "Patch dimensions": { Length: 0.4, Width: 0.2 }, "Granular material": { Radius: 0.02, Density: 2000 },
    "Material properties": {
        "Coefficient of friction": 0.9, "Coefficient of restitution": 0, "Young modulus": 8e5, "Poisson ratio": 0.3, "Cohesion pressure": 0,
        Kn: 2e5, Gn: 40, Kt: 2e5, Gt: 20,
    },
    "Particle generation": { "Sampling method": "REGULAR_GRID", "Separation factor": 1.001, "Initial height": 0.1, "Initialize in layers": false },
    "Simulation settings": { "Tangential displacement model": "SINGLE_STEP", "Fix proxies": true },
});
const dem = (text, options) => createCosimTerrain(wasm, text, { kind: "GRANULAR_DEM", stepSize: 1e-4, ...options });
const flat = kn => ["BODY", [{ loadMass: 50, geometry: {
    materials: [[0.5, 0.1, 2e7, 0.3, kn, 40, 2e5, 20]],
    meshes: [{ vertices: [[-0.08, -0.08, 0], [0.08, -0.08, 0], [0.08, 0.08, 0], [-0.08, 0.08, 0]], faces: [[0, 2, 1], [0, 3, 2]] }],
} }]];
const rest = { rotation: [1, 0, 0, 0], velocity: [0, 0, 0], angularVelocity: [0, 0, 0] };
{
    const lift = [];
    for (const kn of [1e5, 6e5]) {
        const node = await dem(demSpec, { stepSize: 1e-9 });
        node.initialize(...flat(kn));
        node.moveBody(0, { ...rest, position: [0.03, 0.01, node.summary().initHeight - 2e-4] });
        node.advance(1e-9);
        lift.push(node.bodyForce(0).force[2]);
    }
    // The stiffness is the mean of the two materials: 1.5e5 and 4e5 N/m.
    assert.ok(lift[0] > 1 && Math.abs(lift[1] / lift[0] - 4 / 1.5) < 1e-6, `${lift}`);
}
{
    // SetIntegratorType: one step from rest leaves the grains with forward Euler and moves them by g h^2 with the others.
    const drop = [];
    for (const name of ["centeredDifference", "forwardEuler"]) {
        const node = await dem(demSpec);
        const top = node.summary().initHeight;
        node.setIntegrator(name);
        refused(() => node.setIntegrator("verlet"));
        node.settle({ time: 5e-5 });
        refused(() => node.setIntegrator(name));
        drop.push(node.bed().height);
        assert.ok(top > node.bed().height);
    }
    assert.ok(Math.abs(drop[1] - drop[0] - 9.81e-8) < 1e-12, `${drop}`);
}
for (const compiledQuirks of [true, false]) {
    const node = await dem(demSpec, { compiledQuirks });
    const rock = { ...obstacle(0, HARD), name: "rock", position: [-0.1, 0.02, 0.3] };
    node.addObstacle(rock);
    assert.equal(node.settle({ time: 9.5e-4, outputFps: 3000 }), 10);
    const files = node.settlingFiles(), n = node.bed().particles;
    assert.equal(files.length, 3);
    const head = "x,y,z,vx,vy,vz,wx,wy,wz,fx,fy,fz";
    for (const f of [...files, node.particleFile(), node.visualizationParticles()]) {
        assert.equal(f.split("\n")[0], head);
        assert.equal(f.split("\n").length, n + 2);
    }
    assert.ok(node.settlingInfo(1.5).endsWith("Settling duration:          0.001\nSettling simulation time:   1.5\n"));
    assert.ok(node.settingsInfo().includes(`   number particles = ${n}\n`));
    assert.ok(node.summary().supportsMesh === false && node.summary().type === "GRANULAR_DEM");
    refused(() => node.initialize(...plate));
    node.initialize(...flat(1e5));
    const rows6 = node.visualizationFile(7).split("\n");
    assert.deepEqual([rows6[0], rows6.length], ["1,1,0,0,", 5]);
    assert.ok(rows6[2].startsWith("7,1,-0.1,0.02,0.3,0.980067,0,0,0.198669,") && rows6[3].endsWith(',1,1,1,5,"rock",'));
    refused(() => node.visualizationFile(-1));
    // The compiled node leaves the obstacle at the origin and moves it in place of the body.
    assert.deepEqual(node.obstacle(0).position, compiledQuirks ? [0, 0, 0] : rock.position);
    node.moveBody(0, { ...rest, position: [0, 0, 0.5] });
    assert.deepEqual(node.obstacle(0).position, compiledQuirks ? [0, 0, 0.5] : rock.position);
    refused(() => node.meshReport(0, [0, 0, 0], [0, 0, 0]));
    refused(() => node.setWallThickness(0.1));
    refused(() => node.setNumThreads(2));
}

// The largest beds with their files, below 96 MiB in the instance that holds the data. The grains of the NSC bed touch
// within the envelope: 3840 fit, but their contacts are above the 10,000 of a step, so the bed is one of 3200. The
// faces of an obstacle count as grains: 8000 or 3840 grains and an obstacle are refused.
const sized = (text, l, w, r, h) => {
    const s = JSON.parse(text);
    s["Patch dimensions"] = { Length: l, Width: w };
    s["Granular material"].Radius = r;
    s["Particle generation"] = { "Sampling method": "REGULAR_GRID", "Separation factor": 1.001, "Initial height": h, "Initialize in layers": true };
    return JSON.stringify(s);
};
const memory = {};
for (const [name, options, l, w, r, h, step] of [
    ["SMC", { kind: "GRANULAR_OMP", compiledQuirks: false }, 4, 1.6, 0.02, 0.1, 5e-4],
    ["NSC", { kind: "GRANULAR_OMP", contactMethod: "NSC" }, 1.6, 1.6, 0.02, 0.1, 5e-4],
    ["DEM", { kind: "GRANULAR_DEM" }, 4, 1.6, 0.01, 0.03, 1e-4],
]) {
    const open = length => {
        const base = name === "DEM" ? demSpec : name === "NSC" ? text("J", 2) : spec;
        return createCosimTerrain(wasm, sized(base, length, w, r, h), { ...options, stepSize: step });
    };
    const node = await open(l);
    // Three files, one for each step.
    node.settle({ time: 2.5 * step, outputFps: 1 / step });
    const n = node.bed().particles;
    assert.equal(node.settlingFiles().length, 3);
    node.initialize(...(name === "DEM" ? flat(1e5) : bodies(dry)));
    node.advance(2 * step);
    const last = node.checkpoint();
    assert.ok(last.length > 40 * n);
    if (name === "DEM") refused(() => node.visualizationFile());
    else assert.equal(node.visualizationFile().split("\n").length, 2 * n + 3);
    memory[name] = node.memoryBytes() / MIB;
    assert.ok(memory[name] < 96, `${name}: ${memory[name]} MiB`);
    memory[`${name} particles`] = n;
    if (name === "DEM") continue;
    const full = name === "NSC" ? 1.92 : 4, crowded = await open(full);
    crowded.addObstacle(obstacle(0, HARD));
    refused(() => crowded.settle({ time: step }));
    refused(() => crowded.bed());
    if (name === "NSC") continue;
    // Without the obstacle the same bed is built.
    const alone = await open(full);
    alone.settle({ time: step });
    assert.equal(alone.bed().particles, 8000);
}
console.log(`vehicle_cosim_granular_nodes.mjs: ${JSON.stringify(worst)}, ${JSON.stringify(memory)}`);

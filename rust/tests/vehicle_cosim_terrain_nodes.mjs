// The rigid and the SCM terrain nodes of the vehicle co-simulation through Wasm (createCosimTerrain) against the table
// of vehicle_cosim_terrain_nodes.rs (src/tests/rust/vehicle-cosim-terrain-nodes.sh), with the same bounds; then the
// documented reading of a mesh state, the limits with their memory and the rejections.
// Usage: node rust/tests/vehicle_cosim_terrain_nodes.mjs WASM
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import { createCosimTerrain } from "../web/chrono.mjs";

const wasm = readFileSync(process.argv[2]);
const read = name => readFileSync(new URL(name, import.meta.url), "utf8");
const table = read("vehicle-cosim-terrain-nodes.csv").trim().split("\n");
const CUBE = read("../../data/models/cube.obj");
const DT = 2e-3, MIB = 1 << 20;
// Declared in vehicle_cosim_terrain_nodes.rs with their causes.
const TOL = 3e-14, RIGID_TOL = 1e-12, RIGID_OBSTACLE_TOL = [1e-14, 1e-14, 1e-14, 1e-14];

const fields = (kind, scene) => table.filter(l => l.startsWith(`${kind},${scene},`)).map(l => l.split(",").slice(2));
const rows = (kind, scene) => fields(kind, scene).map(r => r.map(Number));
const text = (kind, scene) => Buffer.from(fields(kind, scene)[0][0], "hex").toString("utf8");
const norm = v => Math.sqrt(v.reduce((s, x) => s + x * x, 0));
const diff = (a, b) => norm(a.map((x, i) => x - b[i]));
const chunks = (v, n) => Array.from({ length: v.length / n }, (_, k) => v.slice(n * k, n * k + n));
const state = v => ({ position: v.slice(0, 3), rotation: v.slice(3, 7), velocity: v.slice(7, 10), angularVelocity: v.slice(10, 13) });
const turn = (axis, angle) => [Math.cos(angle / 2), ...axis.map(x => x * Math.sin(angle / 2))];

const SOFT = [0.7, 0.2, 1e6, 0.3, 4e4, 60, 3e4, 25], HARD = [0.4, 0.1, 5e6, 0.25, 9e4, 80, 5e4, 40];
const dry = m => [m[0], 0, ...m.slice(2)];

// The bent sheet of the generator; `ordered` numbers the vertices in the order of the faces, `bend` is its sign.
function sheet(s, material, ordered, bend = 1) {
    let vertices = [];
    for (let j = 0; j < 3; j++) for (let i = 0; i < 4; i++) {
        const x = (i - 1.5) * s, y = (j - 1) * s;
        vertices.push([x, y, bend * (0.4 * (x * x + 0.7 * y * y))]);
    }
    let faces = [0, 1, 2, 4, 5, 6].flatMap(a => [[a, a + 1, a + 5], [a, a + 5, a + 4]]);
    if (ordered) {
        const order = [...new Set(faces.flat())];
        vertices = order.map(v => vertices[v]);
        faces = faces.map(f => f.map(v => order.indexOf(v)));
    }
    return { materials: [material], meshes: [{ vertices, faces }] };
}
const sheets = (sizes, materials, ordered, bend) => ["MESH", [12, 7].map((loadMass, i) => ({ loadMass, geometry: sheet(sizes[i], materials[i], ordered, bend) }))];
const small = sheets([0.08, 0.05], [SOFT, HARD], false);
const large = (ordered, bend) => sheets([0.16, 0.11], [SOFT, HARD], ordered, bend);
const ball = material => ({ loadMass: 90, geometry: { materials: [material], spheres: [{ position: [0, 0, 0], radius: 0.2 }] } });
const wheels = ["BODY", [{
    loadMass: 150,
    geometry: { materials: [SOFT], cylinders: [{ position: [0, 0, 0], rotation: turn([1, 0, 0], Math.PI / 2), radius: 0.3, length: 0.2 }] },
}, ball(HARD)]];
const plate = f => ["BODY", [{ loadMass: 150, geometry: sheet(0.16, f(SOFT), false) }, ball(f(HARD))]];

const product = ([a, b, c, d], [e, f, g, h]) => [a * e - b * f - c * g - d * h, a * f + b * e + c * h - d * g, a * g - b * h + c * e + d * f, a * h + b * g - c * f + d * e];
const obstacle = (x, z) => ({
    mesh: CUBE, name: "cube", density: 300, position: [x, 0.2, z], rotation: product(turn([0, 0, 1], 0.3), turn([1, 0, 0], 0.05)),
    box: { center: [0, 0, 0], dimensions: [2.1, 2.1, 2.1] }, material: HARD,
});

function rigidSpec({ model = "Hertz", radius = 0.01, properties = true, fixed = false, restitution = 0.3 } = {}) {
    return JSON.stringify({
        Type: "RIGID", "Patch dimensions": { Length: 4, Width: 2 },
        "Material properties": {
            "Coefficient of friction": 0.8, "Coefficient of restitution": restitution, "Young modulus": 3e6, "Poisson ratio": 0.2,
            Kn: 6e4, Gn: 50, Kt: 4e4, Gt: 30,
        },
        "Simulation settings": {
            "Normal contact model": model, "Tangential displacement model": "OneStep", "Use material properties": properties,
            "Proxy contact radius": radius, "Fix proxies": fixed,
        },
    });
}
const scmSpec = (radius = 0.005, spacing = 0.05) => JSON.stringify({
    Type: "SCM", "Patch dimensions": { Length: 4, Width: 2 }, "Grid spacing": spacing,
    "Soil parameters": {
        "Bekker Kphi": 2e6, "Bekker Kc": 0, "Bekker n exponent": 1.1, "Mohr cohesive limit": 0, "Mohr friction limit": 30,
        "Janosi shear coefficient": 0.01, "Elastic stiffness": 2e8, Damping: 3e4,
    },
    "Simulation settings": { "Proxy contact radius": radius, "Fix proxies": false },
});
const rigid = (spec, options) => createCosimTerrain(wasm, rigidSpec(spec), { kind: "RIGID", stepSize: 1e-3, ...options });
const scm = (radius, options) => createCosimTerrain(wasm, scmSpec(radius), { kind: "SCM", stepSize: 1e-3, ...options });

function replay(scene, node, [kind, objects], solver) {
    node.initialize(kind, objects);
    if (solver) node.useApgd(solver);
    const mesh = kind === "MESH";
    const s = node.summary();
    assert.ok(s.supportsMesh && s.objects === 2);
    assert.equal(s.type, scene < 9 ? "RIGID" : "SCM");
    assert.deepEqual([s.dimensions, s.initHeight], [[4, 2], rows("P", scene)[0][3]]);
    assert.equal(node.settingsInfo(), text("J", scene), `scene ${scene}: settings`);
    const states = rows(mesh ? "V" : "X", scene), forces = rows(mesh ? "N" : "F", scene);
    const counts = rows("C", scene), obstacles = rows("O", scene);
    assert.equal(states.length, 2 * counts.length);
    assert.equal(forces.length, states.length - 2);
    const scale = [0, 1].map(object => Math.max(1, ...forces.filter(r => r[1] === object)
        .flatMap(r => mesh ? chunks(r.slice(2), 4).map(c => norm(c.slice(1))) : [norm(r.slice(5, 8)), norm(r.slice(8, 11))])));
    const e = { load: 0, obstacle: [0, 0, 0, 0] };
    const time = s.time;
    for (let k = 0; k < counts.length; k++) {
        for (const i of [0, 1]) {
            const v = states[2 * k + i].slice(2);
            if (mesh) node.moveMesh(i, v.slice(0, v.length / 2), v.slice(v.length / 2));
            else node.moveBody(i, state(v));
            if (k === 0) continue;
            const f = forces[2 * (k - 1) + i];
            assert.deepEqual(f.slice(0, 2), [k, i]);
            if (mesh) {
                const got = node.meshForces(i), want = chunks(f.slice(2), 4);
                assert.deepEqual(got.map(g => g.vertex), want.map(w => w[0]), `scene ${scene} exchange ${k} object ${i}`);
                got.forEach((g, n) => { e.load = Math.max(e.load, diff(g.force, want[n].slice(1)) / scale[i]); });
            } else {
                const got = node.bodyForce(i);
                assert.ok(diff(got.point, f.slice(2, 5)) < 1e-14);
                e.load = Math.max(e.load, diff(got.force, f.slice(5, 8)) / scale[i], diff(got.moment, f.slice(8, 11)) / scale[i]);
            }
        }
        if (k > 0 && obstacles.length) node.setObstacle(0, state(obstacles[k - 1].slice(2)));
        node.advance(DT);
        assert.equal(node.summary().contacts, counts[k][1], `scene ${scene} exchange ${k}: contacts`);
        if (obstacles.length) {
            const a = node.obstacle(0), b = state(obstacles[k].slice(2));
            const d = [diff(a.position, b.position), Math.min(diff(a.rotation, b.rotation), diff(a.rotation, b.rotation.map(x => -x))),
                diff(a.velocity, b.velocity), diff(a.angularVelocity, b.angularVelocity)];
            e.obstacle = e.obstacle.map((x, n) => Math.max(x, d[n]));
        }
    }
    assert.ok(Math.abs(node.summary().time - time - counts.length * DT) < 1e-12);
    if (scene < 9) {
        const want = text("K", scene).split(/[,\n]/), id = Number(want[6]);
        const got = node.visualizationFile(id).split(/[,\n]/);
        assert.equal(got.length, want.length);
        got.forEach((x, i) => assert.ok(x === want[i] || Math.abs(x - want[i]) <= 1.01e-5 * Math.max(Math.abs(want[i]), 1e-9), `${x} ${want[i]}`));
    }
    return e;
}

const worst = { rigid: 0, scm: 0, obstacle: [0, 0, 0, 0] };
function run(scene, node, objects, solver) {
    const e = replay(scene, node, objects, solver), family = scene < 9 ? "rigid" : "scm";
    assert.ok(e.load < (family === "rigid" ? RIGID_TOL : TOL), `scene ${scene}: ${JSON.stringify(e)}`);
    const bounds = family === "rigid" ? RIGID_OBSTACLE_TOL : [TOL, TOL, TOL, TOL];
    assert.ok(e.obstacle.every((x, i) => x < bounds[i]), `scene ${scene}: ${JSON.stringify(e)}`);
    worst[family] = Math.max(worst[family], e.load);
    if (family === "rigid") worst.obstacle = worst.obstacle.map((x, i) => Math.max(x, e.obstacle[i]));
}

for (const [scene, model] of ["Hertz", "Hooke", "Flores", "PlainCoulomb", "Hertz"].entries()) {
    run(scene, await rigid({ model, radius: scene === 1 ? 0.012 : 0.01, properties: scene !== 4, fixed: scene === 4 }), small);
}
// Scenes 5 and 7 archive the contact IDs from the original APGD search.
const converged = { maxIterations: 2000, tolerance: 0 };
run(5, await rigid({ restitution: 0 }, { contactMethod: "NSC", compiledQuirks: true }), sheets([0.08, 0.05], [dry(SOFT), dry(SOFT)], false), converged);
run(6, await rigid(), plate(m => m));
run(7, await rigid({ restitution: 0 }, { contactMethod: "NSC", compiledQuirks: true }), plate(dry), converged);
const blocked = await rigid();
blocked.addObstacle(obstacle(3, 1.056));
run(8, blocked, small);

run(9, await scm(0, { compiledQuirks: true }), large(false));
const sorted = t => { const [a, b, ...rest] = t.split("\n"); return [a, b, ...rest.sort()]; };
const first = await scm(0.008);
run(10, first, wheels);
assert.deepEqual(sorted(first.checkpoint()), sorted(text("L", 10)));
const second = await scm();
second.setCheckpoint(text("L", 10));
second.setNumThreads(4);
run(11, second, wheels);
assert.deepEqual(sorted(second.checkpoint()), sorted(text("L", 11)));
assert.deepEqual([first, second].map(n => n.summary().threads), [1, 4]);
assert.throws(() => second.setNumThreads(2), RangeError);
const third = await scm();
third.addObstacle(obstacle(3.1, 1.045));
run(12, third, wheels);
for (const compiledQuirks of [true, false]) run(13, await scm(0, { compiledQuirks }), large(true));
const fourth = await scm(0.008, { compiledQuirks: true });
fourth.addObstacle(obstacle(3.1, 1.045));
run(14, fourth, large(true));
run(15, await scm(0.008), large(true, -1));

// A mesh state is in the order of the vertices; the compiled node reads it in the order of the faces.
async function pressed(ordered, compiledQuirks) {
    const node = await scm(0.005, { compiledQuirks }), [kind, objects] = large(ordered);
    node.initialize(kind, objects);
    const { vertices } = objects[0].geometry.meshes[0];
    node.moveMesh(0, vertices.flatMap(([x, y, z]) => [x + 1, y, z - 0.02]), vertices.flatMap(() => [0, 0, -0.1]));
    node.advance(DT);
    return node.meshForces(0).reduce((s, f) => s + f.force[2], 0);
}
const documented = await pressed(false, false), numbered = await pressed(true, false), torn = await pressed(false, true);
assert.ok(documented > 100 && Math.abs(documented - numbered) < 1e-9 * documented);
assert.ok(Math.abs(documented - torn) > 1e-2 * documented);

// Rejections: a RangeError, and the node as it was.
const refused = f => assert.throws(f, RangeError);
const refusedOpen = (...args) => assert.rejects(createCosimTerrain(wasm, ...args), RangeError);
await refusedOpen("{}");
await refusedOpen(rigidSpec(), { kind: "SCM" });
await refusedOpen(scmSpec(), { kind: "SCM", contactMethod: "NSC" });
await refusedOpen(rigidSpec(), { stepSize: 0 });
await refusedOpen(rigidSpec(), { stepSize: NaN });
await refusedOpen(rigidSpec({ fixed: true }), { contactMethod: "NSC" });
await refusedOpen(rigidSpec({ radius: -1 }));
await refusedOpen(rigidSpec() + " ".repeat(1 << 16));
const t = await rigid();
refused(() => t.checkpoint());
refused(() => t.setCheckpoint(text("L", 10)));
refused(() => t.setNumThreads(2));
refused(() => t.advance(DT));
refused(() => t.obstacle(0));
const good = obstacle(3, 1.056);
for (const bad of [{ density: 0 }, { rotation: [2, 0, 0, 0] }, { position: [NaN, 0, 0] }, { box: { center: [0, 0, 0], dimensions: [1, -1, 1] } },
    { mesh: "v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n" }, { mesh: "" }, { name: "a\"b" }, { name: "a".repeat(257) }, { name: "a\0b" }, { mesh: `${CUBE}#${" ".repeat(256 << 10)}` }, { material: [-1, ...HARD.slice(1)] }]) {
    refused(() => t.addObstacle({ ...good, ...bad }));
}
t.addObstacle(good);
refused(() => t.initialize("MESH", wheels[1]));
refused(() => t.initialize("BODY", [{ loadMass: 0, geometry: wheels[1][0].geometry }]));
assert.equal(t.summary().objects, 0);
t.initialize(...small);
refused(() => t.initialize(...small));
refused(() => t.addObstacle(good));
refused(() => t.useApgd());
refused(() => t.advance(NaN));
refused(() => t.advance(-1));
refused(() => t.moveBody(0, state(rows("X", 6)[0].slice(2))));
refused(() => t.moveMesh(0, [0, 0, 0], [0, 0, 0]));
refused(() => t.moveMesh(0, new Array(36).fill(NaN), new Array(36).fill(0)));
refused(() => t.moveMesh(2, new Array(36).fill(0), new Array(36).fill(0)));
refused(() => t.meshForces(2));
const kept = t.obstacle(0);
for (const bad of [{ position: [Infinity, 0, 0] }, { rotation: [0.5, 0, 0, 0] }, { angularVelocity: [0, NaN, 0] }]) {
    refused(() => t.setObstacle(0, { ...kept, ...bad }));
}
refused(() => t.setObstacle(1, kept));
assert.deepEqual(t.obstacle(0), kept);
assert.equal(t.summary().time, 0);
t.advance(DT);

// Limits, each at its largest accepted value and one above, below 96 MiB in the instance that holds the data.
// The mesh is a plate of 128 vertices in a row, 25 mm by 25 mm apart.
const flatMesh = n => {
    const faces = [];
    for (let i = 0; i + 129 < n; i++) if (i % 128 < 127) faces.push([i, i + 1, i + 129], [i, i + 129, i + 128]);
    return { materials: [SOFT], meshes: [{ vertices: Array.from({ length: n }, (_, i) => [i % 128 * 0.025, (Math.floor(i / 128) - 32) * 0.025, 0]), faces }] };
};
const memory = {};
for (const [name, open] of [["rigid", () => rigid()], ["scm", () => scm()]]) {
    const node = await open();
    refused(() => node.initialize("MESH", [{ loadMass: 10, geometry: flatMesh(8193) }]));
    node.initialize("MESH", [{ loadMass: 10, geometry: flatMesh(8192) }]);
    const points = flatMesh(8192).meshes[0].vertices.flatMap(([x, y]) => [x + 0.3, y, name === "rigid" ? 0.005 : -0.01]);
    for (let k = 0; k < 3; k++) {
        node.moveMesh(0, points, points.map(() => 0));
        // One terrain step: the light vertex proxies leave the ground in it.
        node.advance(1e-3);
    }
    // About 2,000 grid nodes below the plate, each on the three corners of a face.
    const loaded = node.meshForces(0).length;
    assert.ok(name === "rigid" ? loaded === 8192 : loaded > 6000, `${name}: ${loaded}`);
    memory[name] = node.memoryBytes() / MIB;
}
// 4 m x 2 m: 2 ceil(2 / d) + 1 by 2 ceil(1 / d) + 1 nodes, 131,841 for 1/128 m and 129,795 for 1/127 m.
await refusedOpen(scmSpec(0.005, 1 / 128), { kind: "SCM" });
const fine = await createCosimTerrain(wasm, scmSpec(0.005, 1 / 127), { kind: "SCM", stepSize: 1e-3 });
fine.initialize(...wheels);
for (let k = 0; k < 3; k++) {
    fine.moveBody(0, { position: [1.5, 0, 0.1], rotation: [1, 0, 0, 0], velocity: [0, 0, 0], angularVelocity: [0, 0, 0] });
    fine.advance(DT);
}
assert.ok(fine.bodyForce(0).force[2] > 0);
memory.grid = fine.memoryBytes() / MIB;
const crowd = n => Array.from({ length: n }, () => ball(HARD));
for (const open of [rigid, scm]) {
    const full = await open();
    refused(() => full.initialize("BODY", crowd(257)));
    full.initialize("BODY", crowd(256));
    for (let k = 0; k < 256; k++) full.moveBody(k, { position: [1 + 0.5 * (k % 16), 0.5 * (k >> 4), 1], rotation: [1, 0, 0, 0], velocity: [0, 0, 0], angularVelocity: [0, 0, 0] });
    full.advance(DT);
    memory[`${open.name} objects`] = full.memoryBytes() / MIB;
}
const many = await rigid();
for (let k = 0; k < 256; k++) many.addObstacle({ ...good, position: [3 * k, 100, 5] });
refused(() => many.addObstacle(good));
many.initialize(...small);
many.advance(DT);
memory.obstacles = many.memoryBytes() / MIB;
for (const [name, m] of Object.entries(memory)) assert.ok(m < 96, `${name}: ${m} MiB`);

console.log(`rigid and SCM terrain nodes: largest load error ${worst.rigid.toExponential(1)} (rigid), ${worst.scm.toExponential(1)} (SCM), ` +
    `obstacle ${worst.obstacle.map(x => x.toExponential(1)).join(" ")}; memory ${JSON.stringify(memory)} MiB`);

// A change of OBJ origin must not move the physical center of a spinning cube.
// Compare equivalent encodings with and without a quarter turn about world Z.
async function spinningCube(make, shift, yaw) {
    const node = await make();
    const mesh = CUBE.replace(/^v (\S+)/gm, (_, x) => "v " + (Number(x) + shift));
    const position = [2 - shift * Math.cos(yaw), -shift * Math.sin(yaw), 4];
    node.addObstacle({ ...obstacle(2, 4), mesh, position, rotation: turn([0,0,1], yaw),
        box: { center: [shift,0,0], dimensions: [2.1,2.1,2.1] } });
    node.initialize("BODY", [ball(HARD)]);
    const initial = node.obstacle(0);
    assert.ok(diff(initial.position, position) < 1e-12);
    node.setObstacle(0, { ...initial, velocity: [0.25,0,0], angularVelocity: [0,0,2] });
    node.advance(DT);
    const s = node.obstacle(0);
    const [w,x,y,z] = s.rotation;
    const axis = [1 - 2*(y*y+z*z), 2*(x*y+w*z), 2*(x*z-w*y)];
    return { ...s, position: s.position.map((p,i) => p + shift * axis[i]) };
}
for (const make of [rigid, scm]) {
    for (const yaw of [0, Math.PI / 2]) {
        const centered = await spinningCube(make, 0, yaw);
        const offset = await spinningCube(make, 1, yaw);
        assert.ok(centered.position[0] > 2 && centered.position[2] < 4);
        for (const key of Object.keys(centered))
            assert.ok(diff(centered[key], offset[key]) < 1e-12, make.name + " offset cube " + key);
    }
}

// Replays fsi-interface.csv (the solids of an FSI coupling: ChFsiInterface compiled from the REAL ChFsiInterface.cpp,
// ChFsiSystem.cpp and ChFsiFluidSystem.cpp and the exchanges of ChFsiInterfaceSPH.cpp, src/tests/rust/fsi-interface.sh)
// through createFsiSpringCoupling().fsiInterface, with the scene and the tolerance of fsi_interface.rs: |value - reference|
// at most 1e-11 max(1, |reference|); counts, indices, texts and refusals are exact.
// Usage: node fsi_interface.mjs chrono_rs.wasm
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { buildSphProblem, createFsiSpringCoupling } from "../web/chrono.mjs";

const TOLERANCE = 1e-11;
const module = await WebAssembly.compile(await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
let memory;
const instantiate = WebAssembly.instantiate;
WebAssembly.instantiate = async (...args) => {
    const result = await instantiate(...args);
    memory = (result.exports ?? result.instance.exports).memory;
    return result;
};
const lines = (await readFile(new URL("fsi-interface.csv", import.meta.url), "utf8")).trim().split("\n");
const rows = tag => lines.filter(l => l.startsWith(`${tag},`)).map(l => l.split(",").slice(1).map(Number));
let largest = 0;
const close = (got, expected, what) => {
    assert.equal(got.length, expected.length, what);
    got.forEach((g, k) => {
        const error = Math.abs(g - expected[k]);
        assert.ok(error <= TOLERANCE * Math.max(1, Math.abs(expected[k])), `${what}[${k}]: ${g} against ${expected[k]}`);
        largest = Math.max(largest, error);
    });
};

const G = [0, 0, -9.81], KINDS = ["generic", "sph"], DIRECTIONS = ["none", "average", "exact"];
const rotation = (a, v) => { const l = Math.hypot(...v), s = Math.sin(a / 2) / l; return [Math.cos(a / 2), ...v.map(x => x * s)]; };
const bodies = [
    { mass: 2, inertia: [0.02, 0.03, 0.04], pos: [0.1, -0.2, 0.3], rot: rotation(0.4, [1, 2, 3]), velocity: [0.3, -0.1, 0.2],
        angularVelocity: [1.5, -0.5, 2], acceleration: [0.4, 0.3, 0], angularAcceleration: [-0.6, 0, 0.9], anchor: [0.1, -0.2, 0.25] },
    { mass: 3.5, inertia: [0.05, 0.04, 0.06], pos: [-0.25, 0.15, 0.45], rot: rotation(-0.7, [-1, 0.5, 2]), velocity: [-0.2, 0.25, -0.1],
        angularVelocity: [-0.8, 1.2, 0.3], acceleration: [-0.6, 0.3, -0.2], angularAcceleration: [-0.6, 0.7, 0.9], anchor: [-0.3, 0.1, 0.5] }];
const makeNodes = () => Array.from({ length: 9 }, (_, i) => ({ pos: [0.3 * i, 0.05 * i * i - 0.1, 0.2 * ((i * 5) % 7)],
    vel: [0.1 * i, -0.2, 0.05 * i], acc: [0.5, 0.1 * i, -0.3] }));
const S1 = { segments: [[4, 1], [1, 0], [0, 6]] }, S2 = { segments: [[6, 2]] }, T1 = { triangles: [[3, 5, 1], [5, 3, 7], [8, 5, 7]] };
const create = (scheme = "concurrent") => createFsiSpringCoupling(module, { scheme, stepCfd: 1e-3, k: 50, c: 3, ma: 0.2, kr: 0.07,
    mr: 0.002, axis: [0.3, -0.2, 0.1], gravity: G, bodies });
async function coupling(kind, directions, quirks, scheme) {
    const fsi = await create(scheme), i = fsi.fsiInterface, nodes = makeNodes();
    fsi.setCompiledQuirks(quirks);
    i.setKind(KINDS[kind]);
    i.useNodeDirections(DIRECTIONS[directions]);
    assert.equal(i.addFeaMesh1D({ nodes, surfaces: [S1] }), 0);
    assert.equal(i.addFeaMesh1D({ nodes, surfaces: [S2] }), 1);
    assert.equal(i.addFeaMesh2D({ nodes, surfaces: [T1] }), 0);
    return fsi;
}

// Counts, numbering and text.
for (const [kind, dirs, ...counts] of rows(1)) {
    const s = (await coupling(kind, dirs, false)).fsiInterface.solids();
    assert.deepEqual([s.numBodies, s.numMeshes1D, s.numElements1D, s.numNodes1D, s.numMeshes2D, s.numElements2D, s.numNodes2D], counts);
}
{
    const fsi = await coupling(0, 0, false), i = fsi.fsiInterface, s = i.solids();
    assert.deepEqual(s.bodies, [{ body: 0, accumulator: 0 }, { body: 1, accumulator: 0 }]);
    const meshes = [[1, s.meshes1D], [2, s.meshes2D]].flatMap(([dim, list]) => list.map((m, k) => [dim, k, m]));
    assert.deepEqual(meshes.flatMap(([dim, k, m]) => m.elements.map((e, j) => [dim, k, j, ...e])), rows(2));
    assert.deepEqual(meshes.flatMap(([dim, k, m]) => m.nodes.map((n, j) => [dim, k, j, n])), rows(3));
    assert.equal(i.summary(), String.fromCharCode(...rows(9)[0]));
    fsi.setVerbose(false);
    assert.equal(i.summary(), null);
}

// StoreSolidStates. The rows of the SPH interface hold the angular vectors in body axes, checked by the Rust replay only.
for (const [kind, dirs] of rows(1)) {
    const s = (await coupling(kind, dirs, true)).fsiInterface.storeSolidStates();
    for (const r of rows(4).filter(r => r[0] === kind && r[1] === dirs)) {
        const what = `states ${r.slice(0, 5)}`;
        if (r[2] === 0) {
            const b = s.bodies[r[3]];
            if (kind === 0) close([...b.pos, ...b.rot, ...b.linVel, ...b.angVel, ...b.linAcc, ...b.angAcc], r.slice(4), what);
            else close([...b.pos, ...b.rot, ...b.linVel, ...b.linAcc], [...r.slice(4, 14), ...r.slice(17, 20)], what);
            continue;
        }
        const m = (r[2] === 1 ? s.meshes1D : s.meshes2D)[r[3]], j = r[4];
        assert.equal(m.hasNodeDirections, dirs === 1);
        close([...m.pos[j], ...m.vel[j], ...m.acc[j], ...(kind === 0 ? m.dir[j] ?? [] : [])], r.slice(5), what);
    }
}
// The documented directions are unit vectors.
for (const m of (d => [...d.meshes1D, ...d.meshes2D])((await coupling(0, 1, false)).fsiInterface.storeSolidStates()))
    for (const d of m.dir) assert.ok(Math.abs(Math.sqrt(d[0] ** 2 + d[1] ** 2 + d[2] ** 2) - 1) < 1e-15);

// Vectors of other sizes.
assert.equal(rows(5).length, 14);
for (const [k, states, forces, , load] of rows(5)) {
    const fsi = await coupling(0, 1, true), i = fsi.fsiInterface;
    const s = i.storeSolidStates(), f = i.allocateForceVectors();
    const pop = [() => {}, () => [s.bodies.pop(), f.bodies.pop()], () => [s.meshes1D.pop(), f.meshes1D.pop()], () => [s.meshes2D.pop(), f.meshes2D.pop()],
        () => [s.meshes1D[1].pos.pop(), f.meshes1D[1].pop()], () => s.meshes1D[1].vel.pop(), () => s.meshes1D[1].acc.pop(),
        () => [s.meshes2D[0].pos.pop(), f.meshes2D[0].pop()], () => s.meshes2D[0].vel.pop(), () => s.meshes2D[0].acc.pop(),
        () => [s.bodies.push(s.bodies[0]), f.bodies.push(f.bodies[0])], () => [s.meshes1D.push({ pos: [], vel: [], acc: [] }), f.meshes1D.push([])],
        () => s.meshes1D[0].dir.pop(), () => [s.meshes1D.reverse(), f.meshes1D.reverse()]];
    pop[k]();
    assert.equal(i.checkStateVectors(s), states === 1, `states of variant ${k}`);
    assert.equal(i.checkForceVectors(f), forces === 1, `forces of variant ${k}`);
    f.bodies.forEach(b => { b.force = [1, 2, 3]; });
    f.meshes2D.flat().forEach((v, j) => { v[1] = j + 1; });
    if (load === 1) {
        assert.throws(() => i.loadSolidForces(f));
        assert.deepEqual([fsi.state().bodies[0].force, i.nodeForces().flat().some(x => x !== 0)], [[0, 0, 0], false]);
    } else {
        i.loadSolidForces(f);
        assert.deepEqual(fsi.state().bodies.map(b => b.force), [[1, 2, 3], [1, 2, 3]]);
        // Nodes 3, 5, 1, 7, 8 of the triangle mesh.
        assert.deepEqual(i.nodeForces().map(v => v[1]), [0, 3, 0, 1, 0, 2, 0, 4, 5]);
    }
}

// Coupled steps; the test advances the nodes as the C++ timestepper does.
const h = 1e-3, reference = rows(6);
assert.equal(reference.length, 4 * 11 * 11);
for (let start = 0; start < reference.length; start += 121) {
    const run = reference.slice(start, start + 121), [kind, scheme] = run[0];
    const fsi = await coupling(kind, 1 - kind, true, ["concurrent", "sequential"][scheme]), i = fsi.fsiInterface;
    const nodes = makeNodes();
    const advance = () => {
        i.nodeForces().forEach((f, j) => {
            const n = nodes[j], m = 0.1 + 0.02 * j;
            n.acc = f.map((x, k) => x / m + G[k]);
            n.vel = n.vel.map((x, k) => x + h * n.acc[k]);
            n.pos = n.pos.map((x, k) => x + h * n.vel[k]);
        });
        i.setNodes(nodes);
    };
    for (const r of run) {
        const [, , k, solid, j] = r;
        if (k > 0 && solid === 0 && j === 0) {
            if (scheme === 0) advance();
            fsi.step(h);
            if (scheme === 1) advance();
        }
        const what = `coupled ${r.slice(0, 5)}`;
        if (solid === 0) {
            const b = fsi.state().bodies[j], f = i.bodyForces()[j];
            close([...b.pos, ...b.rot, ...b.velocity, ...b.angularVelocity, ...b.acceleration, ...b.angularAcceleration, ...b.force,
                ...f.force, ...f.torque], r.slice(5), what);
        } else close([...nodes[j].pos, ...nodes[j].vel, ...nodes[j].acc, ...i.nodeForces()[j]], r.slice(5), what);
    }
    // By default the generic interface reports the applied load too.
    fsi.setCompiledQuirks(false);
    fsi.state().bodies.forEach((b, j) => assert.deepEqual(i.bodyForces()[j].force, b.force));
}

// AddFeaMesh1D and AddFeaMesh2D of a mesh: points only, contact surfaces in another order, elements without surfaces.
const at = [[0, 0, 0], [0.1, 0, 0], [0.2, 0, 0], [0, 0, 1], [1, 0, 1], [0, 1, 1], [0, 0, 2]].map(pos => ({ pos }));
const meshes = [{ nodes: makeNodes() }, { nodes: makeNodes(), surfaces: [T1, { segments: [] }, S2, S1] },
    { nodes: at, beams: [[2, 1], [1, 0]], boundary: [[2, 1, 3], [3, 0, 2], [3, 1, 0], [0, 1, 2]].map(f => f.map(n => n + 3)) }];
for (const r of rows(8)) {
    const i = (await create()).fsiInterface, mesh = meshes[r[0] >> 1];
    const id = r[0] % 2 === 0 ? i.addFeaMesh1D(mesh) : i.addFeaMesh2D(mesh);
    assert.equal(id, r[1] > 0 ? 0 : null);
    const s = i.solids(), [m] = r[0] % 2 === 0 ? s.meshes1D : s.meshes2D;
    assert.deepEqual(m ? [m.elements.length, m.nodes.length, ...m.elements.flat().map(n => m.nodes[n])] : [-1, -1], r.slice(1));
}
// ChFsiProblemSPH::AddFeaMesh through buildSphProblem: what it prints.
const problem = op => buildSphProblem(module, { spacing: 0.1, verbose: true, ops: [{ op: "box", size: [1, 1, 1], pos: [0, 0, 0] },
    { op: "feaMesh", ...op }] });
for (const r of rows(10)) {
    const { log } = await problem({ name: `mesh ${r[0]}`, mesh: meshes[r[0]] });
    assert.ok(log.includes(String.fromCharCode(...r.slice(1))), log);
}
// AddFeaSurface and IsFsiSolid: rows 11 ask for the mesh, s1, s2, t1 and an empty set after each step.
{
    const nodes = makeNodes().map(n => n.pos), all = n => Array(n).fill(true);
    const s1 = { op: "feaMesh", nodes, segments: S1.segments.map(nodes => ({ nodes, owns: all(2) })), pattern: "FULL" };
    const t1 = { op: "feaMesh", nodes, triangles: T1.triangles.map(nodes => ({ nodes, ownsNode: all(3), ownsEdge: all(3) })), pattern: "CENTERED", checkEmbedded: false };
    const s2 = { ...s1, segments: [] }, empty = { ...s1, segments: [] }, noFaces = { ...t1, triangles: [] };
    for (const [r, k, ...expected] of rows(11)) {
        const mesh = meshes[r], steps = [[], [{ op: "feaMesh", mesh }], [s1], [t1], [empty, noFaces]].slice(0, k + 1).flat();
        const p = await buildSphProblem(module, { spacing: 0.1, verbose: true, ops: [{ op: "box", size: [1, 1, 1], pos: [0, 0, 0] }, ...steps] });
        assert.equal(p.isFsiSolid.length, steps.length);
        const solid = x => steps.some((o, i) => (o.mesh ?? o) === x && p.isFsiSolid[i]);
        assert.deepEqual([mesh, s1, s2, t1, empty].map(x => Number(solid(x))), expected, `mesh ${r} step ${k}`);
        if (k === 4) assert.ok(p.log.includes(String.fromCharCode(...rows(12)[r].slice(1))), p.log);
    }
}
await assert.rejects(problem({ name: "a".repeat(257), mesh: meshes[2] }));
await assert.rejects(problem({ mesh: { nodes: at, beams: [[1, 9]], boundary: [[0, 1, 7]] } }));
{
    const i = (await create()).fsiInterface;
    assert.equal(i.addFeaMesh1D({ nodes: at, beams: [[0, 2, 1]] }), 0);
    const [m] = i.solids().meshes1D;
    assert.deepEqual(m.elements.map(e => e.map(n => m.nodes[n])), [[0, 1], [1, 2]]);
}

// Refusals leave the coupling as it was.
{
    const fsi = await coupling(1, 1, false), i = fsi.fsiInterface, nodes = makeNodes();
    const all = () => JSON.stringify([i.solids(), i.storeSolidStates(), i.bodyForces(), i.nodeForces(), fsi.state()]);
    const before = all();
    const bad = [() => i.addFeaMesh1D({ nodes: at, surfaces: [S2] }), () => i.addFeaMesh1D({ nodes, surfaces: [{ segments: [[2, 2]] }] }),
        () => i.addFeaMesh1D({ nodes, surfaces: [{ segments: [[2, 9]] }] }), () => i.addFeaMesh1D({ nodes, beams: [[1, 9]] }),
        () => i.addFeaMesh2D({ nodes, surfaces: [{ triangles: [[0, 1]] }] }), () => i.addFeaMesh2D({ nodes, boundary: [[0, 1, 9]] }),
        () => i.addFeaMesh1D({ nodes: [{ pos: [0, NaN, 0] }], surfaces: [S2] }), () => i.setNodes(nodes.slice(1)),
        () => i.setNodes(nodes.map(n => ({ ...n, vel: [Infinity, 0, 0] }))), () => i.setKind("other"), () => i.useNodeDirections("all"),
        () => i.loadSolidForces({ bodies: [], meshes1D: [], meshes2D: [] })];
    for (const [k, f] of bad.entries()) {
        assert.throws(f, `refusal ${k}`);
        assert.equal(all(), before, `refusal ${k}`);
    }
}

// The largest mesh is taken and one more node is refused, below 96 MiB of memory.
{
    const fsi = await createFsiSpringCoupling(module, { stepCfd: 1e-3, k: 1, c: 0, ma: 0, kr: 0, mr: 0, axis: [1, 0, 0], bodies: [] });
    const i = fsi.fsiInterface, n = 20000;
    const cable = n => ({ nodes: Array.from({ length: n }, (_, i) => ({ pos: [i, 0, 0] })), surfaces: [{ segments: Array.from({ length: n - 1 }, (_, i) => [i, i + 1]) }] });
    i.useNodeDirections("average");
    assert.throws(() => i.addFeaMesh1D(cable(n + 1)));
    assert.equal(i.addFeaMesh1D(cable(n)), 0);
    fsi.step(1e-3);
    assert.equal(i.storeSolidStates().meshes1D[0].dir.length, n);
    assert.throws(() => i.addFeaMesh1D(cable(n)));
    assert.equal(i.solids().numNodes1D, n);
    const size = memory.buffer.byteLength;
    assert.ok(size < 96 * 2 ** 20, `memory ${size}`);
    console.log(`largest mesh: ${(size / 2 ** 20).toFixed(1)} MiB`);
}
console.log(`fsi_interface: largest error ${largest.toExponential(2)}`);

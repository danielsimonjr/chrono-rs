// The mixed mesh of fea::step through WebAssembly: the same fixture as fea_mixed_step.rs (a tetrahedron, an ANCF 3423
// shell, an ANCF 3833 shell, a Reissner shell and a rigid body joined by ChLinkNodeFrame and ChLinkNodeSlopeFrame,
// src/tests/rust/fea-mixed-step.sh, with the ChLinkMateFix and ChLoaderPressure variants), the limits of the export
// and the state after rejected calls.
// Tolerances as in fea_mixed_step.rs: 1e-9 on positions, velocities and reactions (largest errors 1.7e-10 and 3.8e-10:
// Eigen's SparseLU and the dense LU of the port eliminate the stiff shell and link rows in another order).
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMixedMesh } from "../web/chrono.mjs";

const STATE_TOL = 1e-9;
const REACTION_TOL = 1e-9;
const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const table = async name => (await readFile(new URL(name, import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const kindNames = ["xyz", "xyzD", "xyzDD", "xyzrot", "xyzrot"];
const sizes = [[3, 3], [6, 6], [9, 9], [7, 6], [7, 6]];

async function build(rows, compiledQuirks) {
    const mesh = await createMixedMesh(module, { gravity: [0, 0, -9.81] });
    mesh.setCompiledQuirks(true);
    const kinds = [];
    for (const r of rows.filter(r => r[0] === 1)) {
        const [np, nv] = sizes[r[2]];
        const id = mesh.addNode(kindNames[r[2]], { x: r.slice(4, 4 + np), v: r.slice(4 + np, 4 + np + nv) }, r[3] === 1);
        assert.equal(id, r[1]);
        kinds.push(r[2]);
    }
    mesh.setMass(0, 1, [[0.02, 0.002, -0.001], [0.002, 0.03, 0.0015], [-0.001, 0.0015, 0.04]]);
    mesh.setLoad(19, [0, 0, -0.5], [0.01, 0, 0]);
    mesh.addTetra([1, 2, 3, 4], { density: 1000, young: 2e6, poisson: 0.3, alpha: 0.1, beta: 0.001 });
    const ancf = { thickness: 0.01, angle: 0, density: 500, young: 1e6, poisson: 0.3 };
    mesh.addShellAncf([5, 6, 7, 8], { lengthX: 0.3, lengthY: 0.3, alpha: 0.01, layers: [ancf] });
    const quad = { thickness: 0.02, angle: 0, density: 500, young: 5e7, poisson: 0.3 };
    mesh.addShell3833([9, 10, 11, 12, 13, 14, 15, 16], { alpha: 0.01, layers: [quad] });
    const reissner = { thickness: 0.01, density: 500, young: 1e6, poisson: 0.3, shearFactor: 1, torqueFactor: 0.1, damping: 0.01 };
    mesh.addReissner([17, 18, 19, 20], { layers: [reissner], compiledQuirks });
    const links = [
        mesh.addFrameLink(4, 0), mesh.addFrameLink(5, 0), mesh.addSlopeLink(5, 0),
        mesh.addFrameLink(8, 0), mesh.addSlopeLink(8, 0), mesh.addFrameLink(14, 0),
    ];
    // The mate variant frees the Reissner nodes 17 and 18 and holds them to the body by ChLinkMateFix.
    if (rows.some(r => r[0] === 1 && r[1] === 17 && r[3] === 0)) {
        mesh.addMateLink(17, 0);
        mesh.addMateLink(18, 0);
    }
    return { mesh, kinds, links };
}

for (const [name, solver] of ["fea-mixed-step.csv", "fea-mixed-mate.csv", "fea-mixed-pressure.csv"]
    .flatMap(name => [[name, "automatic"], [name, "sparse"]])) {
    const rows = await table(name);
    const { mesh, kinds, links } = await build(rows, true);
    // The sparse LU after its fill-reducing order replays the same tables within the same tolerances.
    mesh.setLinearSolver(solver);
    // The pressure variant loads the three shells, with the compiled row shift behind the fixed 3833 nodes.
    if (name === "fea-mixed-pressure.csv") {
        assert.equal(mesh.addPressure(1, 200, 2, true), 0);
        assert.equal(mesh.addPressure(2, -1500, 1, true), 1);
        assert.equal(mesh.addPressure(3, 800, 2, true), 2);
    }
    let [state, reaction, samples] = [0, 0, 0];
    for (const r of rows.filter(r => r[0] === 2)) {
        mesh.step(1e-3);
        let k = 3;
        for (const [id, kind] of kinds.entries()) {
            const { time, x, v } = mesh.node(id, kindNames[kind]);
            assert.ok(Math.abs(time - r[2]) < 1e-15);
            const [np, nv] = sizes[kind];
            [...x, ...v].forEach((a, j) => {
                state = Math.max(state, Math.abs(a - r[k + j]));
                samples++;
            });
            k += np + nv;
        }
        for (const link of links) {
            mesh.reaction(link).forEach((a, j) => {
                reaction = Math.max(reaction, Math.abs(a - r[k + j]));
                samples++;
            });
            k += 3;
        }
        assert.equal(k, r.length);
    }
    console.log(`${name} (${solver}): ${samples} values, largest state error ${state}, reaction error ${reaction}`);
    assert.ok(state < STATE_TOL, `state error ${state}`);
    assert.ok(reaction < REACTION_TOL, `reaction error ${reaction}`);
}
// ChLoad::LoadIntLoadResidual_F behind one fixed node (fea-mixed-rows.csv): the compiled row shift and the own rows.
{
    const [q, r] = (await table("fea-mixed-rows.csv")).map(row => row.slice(1));
    const residual = async (fixed, compiledQuirks) => {
        const mesh = await createMixedMesh(module);
        mesh.setCompiledQuirks(true);
        [[0, 0, 0], [0.3, 0, 0.02], [0.3, 0.3, 0], [0, 0.3, -0.01]].forEach((p, i) =>
            mesh.addNode("xyzD", { x: [...p, 0, 0, 1], v: [0, 0, 0, 0, 0, 0] }, i === fixed));
        const layers = [{ thickness: 0.01, angle: 0, density: 500, young: 1e6, poisson: 0.3 }];
        mesh.addShellAncf([0, 1, 2, 3], { lengthX: 0.3, lengthY: 0.3, layers });
        const without = mesh.residual();
        if (compiledQuirks !== undefined) mesh.addPressure(0, 1000, 2, compiledQuirks);
        return mesh.residual().map((a, k) => a - without[k]);
    };
    const compiled = await residual(1, true);
    const own = await residual(1, false);
    const expected = [0, 2, 3].flatMap(n => q.slice(6 * n, 6 * n + 6));
    compiled.forEach((a, k) => assert.ok(Math.abs(a - r[k]) < 1e-12, `compiled row ${k}: ${a} ${r[k]}`));
    own.forEach((a, k) => assert.ok(Math.abs(a - expected[k]) < 1e-12, `own row ${k}: ${a} ${expected[k]}`));
    assert.deepEqual(await residual(9, true), await residual(9, false));
}

const rows = await table("fea-mixed-step.csv");
const kinds = rows.filter(r => r[0] === 1).map(r => r[2]);

// Rejected calls leave the mesh as it was.
{
    const { mesh } = await build(rows, false);
    assert.throws(() => mesh.addMateLink(5, 0));
    assert.throws(() => mesh.addMateLink(0, 0));
    assert.throws(() => mesh.addPressure(0, 1, 1));
    assert.throws(() => mesh.addPressure(1, 1, 0));
    assert.throws(() => mesh.addPressure(1, 1, 11));
    assert.throws(() => mesh.addPressure(9, 1, 1));
    assert.throws(() => mesh.addPressure(1, NaN, 1));
    const before = kinds.map((kind, id) => mesh.node(id, kindNames[kind]));
    assert.throws(() => mesh.step(-1e-3));
    assert.throws(() => mesh.step(0));
    assert.throws(() => mesh.addFrameLink(0, 4));
    assert.throws(() => mesh.addSlopeLink(4, 0));
    // The same link twice, and a link between two fixed nodes, would make every step singular.
    assert.throws(() => mesh.addFrameLink(4, 0));
    assert.throws(() => mesh.addSlopeLink(5, 0));
    const fixedBody = mesh.addNode("xyzrot", { x: [0, 0, 2, 1, 0, 0, 0], v: [0, 0, 0, 0, 0, 0] }, true);
    assert.throws(() => mesh.addFrameLink(1, fixedBody));
    assert.throws(() => mesh.addTetra([1, 2, 3, 99], { density: 1000, young: 2e6, poisson: 0.3 }));
    assert.throws(() => mesh.addReissner([5, 6, 7, 8], { layers: [{ thickness: 0.01, density: 500, young: 1e6, poisson: 0.3 }] }));
    assert.throws(() => mesh.setLoad(5, [0, 0, 1], [1, 0, 0]));
    assert.throws(() => mesh.setMass(5, 1, [[1, 0, 0], [0, 0, 0], [0, 0, 0]]));
    assert.throws(() => mesh.addShellAncf([5, 6, 7, 8], { lengthX: 0.3, lengthY: 0.3,
        layers: new Array(17).fill({ thickness: 0.001, density: 500, young: 1e6, poisson: 0.3 }) }));
    assert.throws(() => mesh.reaction(6));
    kinds.forEach((kind, id) => assert.deepEqual(mesh.node(id, kindNames[kind]), before[id]));
}

// The limit of unknowns (16384 coordinates plus three per link in WebAssembly): the largest mesh steps by the sparse LU
// with the memory below 96 MiB, one node more is refused; the dense solver refuses it at the step, which leaves it.
{
    const mesh = await createMixedMesh(module, { gravity: [0, 0, -9.81] });
    mesh.setCompiledQuirks(true);
    for (let i = 0; i < 5461; i++) {
        mesh.addNode("xyz", { x: [i, 0, 0], v: [0, 0, 0] });
        mesh.setMass(i, 1);
    }
    assert.throws(() => mesh.addNode("xyz", { x: [0, 0, 0], v: [0, 0, 0] }));
    assert.throws(() => mesh.setLinearSolver("lu"));
    mesh.setLinearSolver("dense");
    assert.throws(() => mesh.step(1e-3));
    const kept = mesh.node(5460, "xyz");
    assert.deepEqual([kept.time, ...kept.x, ...kept.v], [0, 5460, 0, 0, 0, 0, 0]);
    mesh.setLinearSolver("automatic");
    mesh.step(1e-3);
    const { v } = mesh.node(5460, "xyz");
    assert.ok(Math.abs(v[2] + 9.81e-3) < 1e-15);
    assert.ok(mesh.memoryBytes() < 96 * 2 ** 20, `memory ${mesh.memoryBytes()}`);
}

// A grid of nx x ny ANCF 3833 shells (eight xyzDD nodes each, 0.1 m, the edge x = 0 fixed). Returns the mesh and
// the id of the free corner.
async function grid3833(nx, ny) {
    const mesh = await createMixedMesh(module, { gravity: [0, 0, -9.81] });
    mesh.setCompiledQuirks(true);
    const id = new Map();
    for (let i = 0; i <= 2 * nx; i++) {
        for (let j = 0; j <= 2 * ny; j++) {
            if (i % 2 && j % 2) continue;
            id.set(`${i},${j}`, mesh.addNode("xyzDD", { x: [0.05 * i, 0.05 * j, 0, 0, 0, 1, 0, 0, 0], v: new Array(9).fill(0) }, i === 0));
        }
    }
    const layers = [{ thickness: 0.002, angle: 0, density: 500, young: 5e7, poisson: 0.3 }];
    for (let a = 0; a < nx; a++) {
        for (let b = 0; b < ny; b++) {
            const [i, j] = [2 * a, 2 * b];
            const at = [[i, j], [i + 2, j], [i + 2, j + 2], [i, j + 2], [i + 1, j], [i + 2, j + 1], [i + 1, j + 2], [i, j + 1]];
            mesh.addShell3833(at.map(([p, q]) => id.get(`${p},${q}`)), { alpha: 0.01, layers });
        }
    }
    return { mesh, corner: id.get(`${2 * nx},${2 * ny}`) };
}

// The sparse matrix of a step holds at most 786432 entries in WebAssembly and its factors 3 Mi entries: a grid of
// 15 x 14 ANCF 3833 shells (5940 free unknowns, 779382 entries of the pattern, 2262096 in the factors) steps below
// 96 MiB, and a grid of
// 5 x 5 with the same result as the dense solver; a grid of 15 x 15 (6345 unknowns, 834381 entries) exceeds the
// matrix budget, and its step fails before the allocation with the mesh unchanged.
{
    const { mesh, corner } = await grid3833(15, 14);
    const start = performance.now();
    mesh.step(1e-3);
    const elapsed = performance.now() - start;
    const sparse = mesh.node(corner, "xyzDD");
    console.log(`15 x 14 ANCF 3833 shells, sparse step: ${elapsed.toFixed(0)} ms, memory ${mesh.memoryBytes()} bytes`);
    assert.ok(mesh.memoryBytes() < 96 * 2 ** 20, `memory ${mesh.memoryBytes()}`);
    assert.ok(sparse.x[2] < 0);
    const dense = (await grid3833(15, 14)).mesh;
    dense.setLinearSolver("dense");
    assert.throws(() => dense.step(1e-3));
    const small = await grid3833(5, 5);
    small.mesh.step(1e-3);
    const smallDense = await grid3833(5, 5);
    smallDense.mesh.setLinearSolver("dense");
    smallDense.mesh.step(1e-3);
    const [a, b] = [small.mesh.node(small.corner, "xyzDD"), smallDense.mesh.node(smallDense.corner, "xyzDD")];
    [...a.x, ...a.v].forEach((value, k) => assert.ok(Math.abs(value - [...b.x, ...b.v][k]) < 1e-12, `${value}`));
}
{
    const { mesh, corner } = await grid3833(15, 15);
    const before = mesh.node(corner, "xyzDD");
    assert.throws(() => mesh.step(1e-3));
    assert.deepEqual(mesh.node(corner, "xyzDD"), before);
    assert.ok(mesh.memoryBytes() < 96 * 2 ** 20, `memory ${mesh.memoryBytes()}`);
}

// A strip of 1001 x 2 ANCF 3423 shell nodes (12012 unknowns, 1000 elements), which the sparse LU of natural order
// could not factor within its budget, steps below 96 MiB: in one step from rest the far end falls by -g dt and the
// two rows stay mirror images.
{
    const mesh = await createMixedMesh(module, { gravity: [0, 0, -9.81] });
    mesh.setCompiledQuirks(true);
    for (let i = 0; i < 1001; i++) {
        for (let j = 0; j < 2; j++) mesh.addNode("xyzD", { x: [0.05 * i, 0.05 * j, 0, 0, 0, 1], v: new Array(6).fill(0) }, i === 0);
    }
    const layers = [{ thickness: 0.01, angle: 0, density: 500, young: 1e7, poisson: 0.3 }];
    for (let i = 0; i < 1000; i++) mesh.addShellAncf([2 * i, 2 * i + 2, 2 * i + 3, 2 * i + 1], { lengthX: 0.05, lengthY: 0.05, layers });
    const start = performance.now();
    mesh.step(1e-3);
    console.log(`1001 x 2 strip, sparse step: ${(performance.now() - start).toFixed(0)} ms, memory ${mesh.memoryBytes()} bytes`);
    const [a, b] = [mesh.node(2000, "xyzD"), mesh.node(2001, "xyzD")];
    assert.ok(Math.abs(a.v[2] + 9.81e-3) < 1e-9, `${a.v[2]}`);
    assert.ok(Math.abs(a.v[2] - b.v[2]) < 1e-12 && Math.abs(a.v[1] + b.v[1]) < 1e-12);
    assert.ok(mesh.memoryBytes() < 96 * 2 ** 20, `memory ${mesh.memoryBytes()}`);
}

// The largest grid of ANCF 3423 shells in WebAssembly, 32 x 32 elements (1024, the limit of elements and of layers;
// 6534 unknowns), steps by the sparse LU below 96 MiB.
{
    const mesh = await createMixedMesh(module, { gravity: [0, 0, -9.81] });
    mesh.setCompiledQuirks(true);
    const n = 33;
    for (let i = 0; i < n; i++) {
        for (let j = 0; j < n; j++) mesh.addNode("xyzD", { x: [0.05 * i, 0.05 * j, 0, 0, 0, 1], v: new Array(6).fill(0) }, i === 0);
    }
    const layers = [{ thickness: 0.01, angle: 0, density: 500, young: 1e7, poisson: 0.3 }];
    for (let i = 0; i < n - 1; i++) {
        for (let j = 0; j < n - 1; j++) {
            const ids = [i * n + j, (i + 1) * n + j, (i + 1) * n + j + 1, i * n + j + 1];
            mesh.addShellAncf(ids, { lengthX: 0.05, lengthY: 0.05, layers });
        }
    }
    assert.throws(() => mesh.addShellAncf([0, 1, n + 1, n], { lengthX: 0.05, lengthY: 0.05, layers }));
    const start = performance.now();
    mesh.step(1e-3);
    mesh.step(1e-3);
    const elapsed = (performance.now() - start) / 2;
    console.log(`32 x 32 ANCF 3423 shells, sparse step: ${elapsed.toFixed(0)} ms, memory ${mesh.memoryBytes()} bytes`);
    assert.ok(mesh.node(n * n - 1, "xyzD").x[2] < 0);
    assert.ok(mesh.memoryBytes() < 96 * 2 ** 20, `memory ${mesh.memoryBytes()}`);
}

// The limit of elements (1024 in WebAssembly), with the largest element, the Reissner shell.
{
    const mesh = await createMixedMesh(module);
    mesh.setCompiledQuirks(true);
    const corners = [[0, 0, 0], [1, 0, 0], [1, 1, 0], [0, 1, 0]];
    const nodes = corners.map(p => mesh.addNode("xyzrot", { x: [...p, 1, 0, 0, 0], v: [0, 0, 0, 0, 0, 0] }));
    const layers = [{ thickness: 0.01, density: 500, young: 1e6, poisson: 0.3 }];
    for (let i = 0; i < 1024; i++) mesh.addReissner(nodes, { layers });
    assert.throws(() => mesh.addReissner(nodes, { layers }));
    assert.ok(mesh.memoryBytes() < 96 * 2 ** 20, `memory ${mesh.memoryBytes()}`);
    // The limit of pressure loads (1024) with the largest Gauss order (10), then one step.
    for (let i = 0; i < 1024; i++) assert.equal(mesh.addPressure(i, 100, 10), i);
    assert.throws(() => mesh.addPressure(0, 100, 10));
    mesh.step(1e-3);
    assert.ok(mesh.memoryBytes() < 96 * 2 ** 20, `memory ${mesh.memoryBytes()}`);
}

// The layers of all elements share one budget of 1024 in WebAssembly: 64 ANCF 3833 shells of 16 layers fit and step
// below 96 MiB, a 65th is refused; 1024 single-layer Reissner shells keep the memory bounded over repeated calls.
{
    const mesh = await createMixedMesh(module, { gravity: [0, 0, -9.81] });
    mesh.setCompiledQuirks(true);
    const p = [[0, 0], [1, 0], [1, 1], [0, 1], [0.5, 0], [1, 0.5], [0.5, 1], [0, 0.5]];
    const nodes = p.map(([x, y]) => mesh.addNode("xyzDD", { x: [x, y, 0, 0, 0, 1, 0, 0, 0], v: new Array(9).fill(0) }));
    const layers = new Array(16).fill({ thickness: 0.002, angle: 0, density: 500, young: 5e7, poisson: 0.3 });
    for (let i = 0; i < 64; i++) mesh.addShell3833(nodes, { alpha: 0.01, layers });
    assert.throws(() => mesh.addShell3833(nodes, { alpha: 0.01, layers }));
    assert.throws(() => mesh.addShell3833(nodes, { alpha: 0.01, layers: layers.slice(0, 1) }));
    mesh.step(1e-3);
    mesh.residual();
    assert.ok(mesh.memoryBytes() < 96 * 2 ** 20, `memory ${mesh.memoryBytes()}`);
}
{
    const mesh = await createMixedMesh(module);
    mesh.setCompiledQuirks(true);
    const nodes = [[0, 0, 0], [1, 0, 0], [1, 1, 0], [0, 1, 0]].map(p => mesh.addNode("xyzrot", { x: [...p, 1, 0, 0, 0], v: [0, 0, 0, 0, 0, 0] }));
    const layers = [{ thickness: 0.01, density: 500, young: 1e6, poisson: 0.3 }];
    for (let i = 0; i < 1024; i++) mesh.addReissner(nodes, { layers });
    for (let i = 0; i < 6; i++) {
        mesh.step(1e-3);
        mesh.residual();
    }
    assert.ok(mesh.memoryBytes() < 96 * 2 ** 20, `memory ${mesh.memoryBytes()}`);
}

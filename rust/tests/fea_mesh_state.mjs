// The state functions of ChMesh through WebAssembly: the fixture of fea_mesh_state.rs (fea-mixed-state.csv, option --state of
// src/tests/rust/fea-mixed-step.sh), with the same tolerance of 1e-10 relative to the largest value of a record.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMixedMesh } from "../web/chrono.mjs";

const TOLERANCE = 1e-10;
const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const table = async name => (await readFile(new URL(name, import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const kindNames = ["xyz", "xyzD", "xyzDD", "xyzrot", "xyzrot"];
const sizes = [[3, 3], [6, 6], [9, 9], [7, 6], [7, 6]];

async function build(rows, body) {
    const mesh = await createMixedMesh(module, { gravity: [0, 0, -9.81] });
    mesh.setCompiledQuirks(true);
    const kinds = [];
    // Without `body` the rigid body is a fixed node without mass, as the ChMesh does not hold it.
    for (const r of rows.filter(r => r[0] === 1)) {
        const [np, nv] = sizes[r[2]];
        const id = mesh.addNode(kindNames[r[2]], { x: r.slice(4, 4 + np), v: r.slice(4 + np, 4 + np + nv) }, r[3] === 1 || (r[1] === 0 && !body));
        assert.equal(id, r[1]);
        kinds.push(r[2]);
    }
    if (body) mesh.setMass(0, 1, [[0.02, 0.002, -0.001], [0.002, 0.03, 0.0015], [-0.001, 0.0015, 0.04]]);
    mesh.setLoad(19, [0, 0, -0.5], [0.01, 0, 0]);
    mesh.addTetra([1, 2, 3, 4], { density: 1000, young: 2e6, poisson: 0.3, alpha: 0.1, beta: 0.001 });
    const ancf = { thickness: 0.01, angle: 0, density: 500, young: 1e6, poisson: 0.3 };
    mesh.addShellAncf([5, 6, 7, 8], { lengthX: 0.3, lengthY: 0.3, alpha: 0.01, layers: [ancf] });
    const quad = { thickness: 0.02, angle: 0, density: 500, young: 5e7, poisson: 0.3 };
    mesh.addShell3833([9, 10, 11, 12, 13, 14, 15, 16], { alpha: 0.01, layers: [quad] });
    const reissner = { thickness: 0.01, density: 500, young: 1e6, poisson: 0.3, shearFactor: 1, torqueFactor: 0.1, damping: 0.01 };
    mesh.addReissner([17, 18, 19, 20], { layers: [reissner], compiledQuirks: true });
    return { mesh, kinds };
}

const rows = await table("fea-mixed-step.csv");
const records = new Map((await table("fea-mixed-state.csv")).map(([id, ...values]) => [id, values]));
const { mesh, kinds } = await build(rows, false);
let [samples, largest] = [0, 0];
const check = (id, got) => {
    const expected = records.get(id);
    assert.equal(got.length, expected.length, `record ${id}`);
    const scale = Math.max(1e-300, ...expected.map(Math.abs));
    const error = Math.max(...got.map((g, i) => Math.abs(g - expected[i])));
    assert.ok(error <= TOLERANCE * scale, `record ${id}: ${error} of ${scale}`);
    largest = Math.max(largest, error / scale);
    samples += got.length;
};
const counts = mesh.counts();
check(10, [counts.positions, counts.velocities, counts.nodes - 1, counts.elements]);
const { x, v } = mesh.state();
check(11, x);
check(12, v);
const w = v.map((_, i) => Math.sin(1 + i));
const a = v.map((_, i) => 3 * Math.cos(i));
assert.deepEqual(mesh.accelerations(), v.map(() => 0));
check(16, mesh.residual());
mesh.setGravity([0, 0, 0]);
check(17, mesh.residual());
assert.throws(() => mesh.setGravity([0, NaN, 0]));
check(17, mesh.residual());
mesh.setGravity([0, 0, -9.81]);
check(18, mesh.appliedForces(2));
check(19, mesh.massProduct(w, 0.7));
const { mass, error } = mesh.lumpedMass();
check(20, [...mass, error]);
const p = mesh.massProperties();
check(21, [p.mass, ...p.center, ...p.inertia.flat()]);
const moved = mesh.incrementState(x, w.map(k => 1e-2 * k));
check(14, moved);
check(15, mesh.stateIncrement(moved, x));

// Rejected calls leave the mesh as it was.
assert.throws(() => mesh.setState({ x: x.slice(1), v }));
assert.throws(() => mesh.setState({ x, v: v.map((k, i) => (i === 3 ? NaN : k)) }));
assert.throws(() => mesh.setState({ x: x.map((k, i) => (i === x.length - 4 ? k + 0.1 : k)), v }));
assert.throws(() => mesh.setAccelerations(v.slice(1)));
assert.throws(() => mesh.incrementState(x, v.slice(1)));
assert.throws(() => mesh.stateIncrement(x, x.slice(1)));
assert.throws(() => mesh.massProduct(w, NaN));
assert.throws(() => mesh.lumpedMass(Infinity));
assert.throws(() => mesh.appliedForces(NaN));
assert.deepEqual(mesh.state(), { x, v });
mesh.setState({ x: moved, v: v.map((k, i) => k + w[i]) });
check(22, mesh.residual());
mesh.setAccelerations(a);
check(13, mesh.accelerations());
// The body, node 0 of the port, gets an accumulator too.
mesh.setState({ x, v: w.map(k => 1e-2 * k) });
assert.equal(mesh.addAccumulator(1), 0);
const slots = mesh.addAccumulators();
check(25, slots.slice(1));
for (let node = 1; node < slots.length; node++) {
    const i = node - 1;
    const torque = kindNames[kinds[node]] === "xyzrot" ? [0.02, -0.01 * i, 0.03] : undefined;
    mesh.accumulate(node, slots[node], [Math.sin(i), Math.cos(i), 0.1 * i], torque);
}
check(26, mesh.residual());
const loaded = mesh.appliedForces();
assert.throws(() => mesh.accumulate(2, 9, [1, 1, 1]));
assert.throws(() => mesh.accumulate(2, 0, [NaN, 1, 1]));
assert.throws(() => mesh.accumulate(2, 0, [1, 1, 1], [1, 1, 1]));
assert.throws(() => mesh.emptyAccumulators(slots.slice(1)));
assert.throws(() => mesh.emptyAccumulators(slots.map(() => 9)));
assert.throws(() => mesh.addAccumulator(99));
assert.deepEqual(mesh.appliedForces(), loaded);
mesh.emptyAccumulators(slots);
check(27, mesh.residual());
const faces = mesh.addMeshSurface({ nodes: [1, 2, 3] });
mesh.addMeshSurface({});
mesh.setContact({ envelope: 0.03, margin: 0.01 });
const material = { friction: 0.4, restitution: 0.1, young: 1e6, poisson: 0.25 };
const cloud = mesh.addNodeCloud([1, 2], 0.005, material);
const surfaceSizes = [mesh.meshSurfaceCount(), mesh.meshSurface(faces).length, mesh.meshSurfaces()[1].length,
    mesh.contactSurfaces().length, mesh.contactSurface(cloud).nodes.length];
assert.deepEqual(mesh.meshSurface(faces)[0], { kind: "tetrahedron", element: 0, face: 3 });
assert.deepEqual(mesh.contactSurface(cloud), { nodes: [1, 2], radius: 0.005, material });
assert.throws(() => mesh.addMeshSurface({ faces: [{ kind: "shell", element: 9 }] }));
assert.throws(() => mesh.addMeshSurface({ faces: [{ kind: "hexahedron", element: 0, face: 0 }] }));
assert.throws(() => mesh.addMeshSurface({ faces: [{ kind: "tetrahedron", element: 0, face: 4 }] }));
assert.throws(() => mesh.addMeshSurface({ nodes: [99] }));
assert.throws(() => mesh.meshSurface(2));
assert.throws(() => mesh.contactSurface(1));
assert.equal(mesh.meshSurfaceCount(), 2);
mesh.clearMeshSurfaces();
mesh.clearContactSurfaces();
check(28, [...surfaceSizes, mesh.meshSurfaceCount(), mesh.counts().contactSurfaces]);
console.log(`fea-mixed-state.csv: ${samples} samples, largest relative error ${largest}`);

// One evaluation of the forces and one of the matrices for each step.
{
    const { mesh } = await build(rows, true);
    mesh.step(1e-3);
    mesh.resetCallCounts();
    mesh.step(1e-3);
    mesh.step(1e-3);
    const { forceCalls, matrixCalls } = mesh.counts();
    check(24, [forceCalls, matrixCalls]);
    // Record 23: three force queries; its two matrix loads without a step are not ported.
    mesh.resetCallCounts();
    for (let i = 0; i < 3; i++) mesh.residual();
    assert.equal(mesh.counts().forceCalls, records.get(23)[0]);
}

// The largest accepted mesh of shells with 72 x 72 mass matrices: a strip up to the limit of the nodes, then shells on the
// last nodes up to the limit of 1024 elements; and one node and one element more.
{
    const mesh = await createMixedMesh(module, { gravity: [0, 0, 0] });
    const node = (x, y) => mesh.addNode("xyzDD", { x: [x, y, 0, 0, 0, 1, 0, 0, 0], v: Array(9).fill(0) });
    const layers = [{ thickness: 0.02, angle: 0, density: 500, young: 5e7, poisson: 0.3 }];
    let left = [node(0, 0), node(0, 0.1), node(0, 0.05)];
    let nodes, sum = 0, strip = 0;
    const shell = () => mesh.addShell3833(nodes, { alpha: 0.01, layers });
    // 16384 unknowns hold 1820 of these nodes.
    for (; strip < 363; strip++) {
        const x = 0.1 * strip;
        const right = [node(x + 0.1, 0), node(x + 0.1, 0.1), node(x + 0.1, 0.05)];
        const middle = [node(x + 0.05, 0), node(x + 0.05, 0.1)];
        nodes = [left[0], right[0], right[1], left[1], middle[0], right[2], middle[1], left[2]];
        left = right;
        shell();
        sum += x + 0.05;
    }
    node(-1, 0);
    node(-1, 1);
    assert.throws(() => node(-1, 2));
    for (let i = strip; i < 1024; i++) {
        shell();
        sum += 0.1 * strip - 0.05;
    }
    const built = mesh.memoryBytes();
    const { mass, center } = mesh.massProperties();
    // 0.1 x 0.1 x 0.02 m of 500 kg/m³ each.
    assert.ok(Math.abs(mass - 102.4) < 1e-9 && Math.abs(center[0] - sum / 1024) < 1e-9, `${mass} ${center}`);
    const lumped = mesh.lumpedMass().mass, ones = lumped.map(() => 1);
    assert.equal(mesh.massProduct(ones).length, lumped.length);
    assert.throws(shell);
    const bytes = mesh.memoryBytes();
    console.log(`1024 shells: ${built} bytes, ${bytes} bytes after the mass functions`);
    assert.ok(bytes < 96 * 2 ** 20);
}

// Every element has mass without the compiled quirks. A cleared mesh gives its budget back: 1100 shells of one layer, above
// the 1024 of one mesh, fit one after the other.
{
    const compiled = mesh.massProperties().mass;
    mesh.setCompiledQuirks(false);
    assert.ok(Math.abs(mesh.massProperties().mass - compiled - 0.45) < 1e-12);
    const { nodes } = mesh.counts();
    mesh.clearElements();
    assert.equal(mesh.counts().elements, 0);
    assert.equal(mesh.counts().nodes, nodes);
    mesh.clearContactSurfaces();
    assert.equal(mesh.counts().contactSurfaces, 0);
    const layers = [{ thickness: 0.01, angle: 0, density: 500, young: 1e6, poisson: 0.3 }];
    for (let i = 0; i < 1100; i++) {
        mesh.addShellAncf([5, 6, 7, 8], { lengthX: 0.3, lengthY: 0.3, layers });
        mesh.clearElements();
    }
    mesh.clearNodes();
    assert.deepEqual(mesh.state(), { x: [], v: [] });
    assert.equal(mesh.addNode("xyz", { x: [0, 0, 0], v: [0, 0, 0] }), 0);
}

// Replay fea-ffrf-mesh.csv and .txt (ChFfrfReduction::Build and BuildWithRotations of ChFfrfReduction.h) through
// WebAssembly; see fea_ffrf_mesh.rs for the tolerances.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createEulerSection, createFfrfReductionFromMesh } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const table = (await readFile(new URL("fea-ffrf-mesh.csv", import.meta.url), "utf8")).trim().split("\n")
    .map(line => line.split(",").map(x => x === "" ? NaN : Number(x)));
const all = (id, code) => table.filter(r => r[0] === id && r[1] === code).map(r => r.slice(2));
const chunk = (d, w) => Array.from({ length: d.length / w }, (_, i) => d.slice(w * i, w * i + w));
const OPERATORS = 1e-14, REDUCTION = 4e-11;

const simple = (await createEulerSection(source)).simple();
simple.set({ young: 2e7, shear: 8e6, density: 1250 });
simple.setRectangular(0.04, 0.025);
const generic = center => ({ ea: 18000, gj: 1.2, eiy: 1.35, eiz: 2.5, rotation: 0.37, centroid: [0.004, -0.007],
    shearCenter: [-0.01, 0.003], massPerLength: 1.125, polarInertiaPerLength: 0.0004 - 1.125 * center * center,
    massCenter: [center, 0], alpha: 0.5, beta: 0.004 });

function mesh(id) {
    const nodes = chunk(all(id, 0)[0], 18).map(n => ({ position: n.slice(1, 4), ...(n[0] === 1 ? { rotation: n.slice(4, 8) } : {}),
        mass: n[8], inertia: chunk(n.slice(9), 3) }));
    const elements = table.filter(r => r[0] === id && r[1] >= 1 && r[1] <= 3).map(([, code, index, ...r]) => {
        if (code === 1) {
            const n = r[0];
            const [young, poisson, density] = r.slice(n + 1);
            return { nodes: r.slice(1, n + 1), young, poisson, density };
        }
        if (code === 2) return { nodes: r.slice(0, 2), stiffness: r.slice(2, 38), mass: r.slice(38), force: Array(6).fill(0) };
        return { nodes: r.slice(0, 2), up: r.slice(2, 5), section: id === 8 ? simple.values() : generic(0),
            sectionShape: [[[0, 1], [index, 2]]] };
    });
    const [numModes, gravity, rotations] = all(id, 5)[0];
    return { nodes, elements, boundary: all(id, 4)[0], numModes, gravityShapes: gravity === 1,
        boundaryRotations: rotations === 1, compiledQuirks: true };
}
const error = (got, want) => {
    assert.equal(got.length, want.length);
    const scale = want.reduce((s, v) => Math.max(s, Math.abs(v)), 1e-300);
    return want.reduce((worst, w, i) => { assert.ok(Number.isFinite(got[i])); return Math.max(worst, Math.abs(got[i] - w)); }, 0) / scale;
};
const dense = (size, entries) => {
    const a = new Float64Array(size * size);
    for (const [r, c, v] of chunk(entries, 3)) a[r * size + c] += v;
    return a;
};
const worst = [0, 0];
for (let id = 0; id < 9; ++id) {
    const r = await createFfrfReductionFromMesh(source, mesh(id));
    const near = (kind, got, code) => { worst[kind] = Math.max(worst[kind], error(got, all(id, code)[0])); };
    near(0, r.referenceCenter, 6);
    near(0, r.referencePositions.flat(), 7);
    near(0, r.referenceRotations.flat(), 8);
    assert.deepEqual(r.nodeDofOffsets, all(id, 9)[0]);
    assert.deepEqual([r.numRequestedModes, r.numDynamicModes, r.numGravityShapes], all(id, 10)[0]);
    const some = code => all(id, code)[0].filter(x => !Number.isNaN(x));
    worst[1] = Math.max(worst[1], error(r.fixedInterfaceEigenvalues, some(11)));
    near(1, r.psi, 14);
    near(1, r.model.mbar, 15);
    near(1, r.model.kbar, 16);
    near(1, r.model.gamma, 17);
    near(1, r.model.m0, 18);
    if (all(id, 19).length) {
        near(1, r.model.c, 19);
        near(1, r.model.h, 20);
    }
    near(0, r.model.boundaryReference.flat(), 21);
    worst[0] = Math.max(worst[0], error(r.model.boundaryRotations.flat(), some(22)));
    assert.deepEqual(r.surface.flat(), some(23));
    assert.deepEqual(r.boundaryIndices, all(id, 4)[0]);
    const solids = all(id, 24);
    assert.deepEqual(r.solidRecovery.map(s => [s.elementIndex, ...s.nodes]), solids.map(s => s.slice(0, 5)));
    solids.forEach((s, i) => { worst[0] = Math.max(worst[0], error(r.solidStress.subarray(72 * i, 72 * i + 72), s.slice(5))); });
    const beams = all(id, 25);
    assert.deepEqual(r.beamRecovery.map(b => [b.elementIndex, b.nodeA, b.nodeB]), beams.map(b => b.slice(0, 3)));
    beams.forEach((b, i) => {
        const got = r.beamRecovery[i];
        assert.deepEqual(got.sectionShape, [[[0, 1], [b[0], 2]]]);
        worst[0] = Math.max(worst[0], error(got.referenceRotation, b.slice(3, 7)), error(got.stiffness, b.slice(7)));
    });
    worst[0] = Math.max(worst[0], error(r.mass, dense(r.rows, all(id, 12)[0])), error(r.stiffness, dense(r.rows, all(id, 13)[0])));
}
assert.ok(worst[0] < OPERATORS && worst[1] < REDUCTION, `${worst}`);

// The exact rule of the quadratic tetrahedron is the default.
const exact = await createFfrfReductionFromMesh(source, { ...mesh(1), compiledQuirks: false });
const rule = error(exact.stiffness, dense(exact.rows, all(1, 13)[0]));
assert.ok(rule > 1e-11 && rule < 1e-7);

// The refused meshes of the generator. A nonfinite number does not reach the module.
const split = text => {
    const m = text.match(/^(.*) \((\S+), limit (\S+)\)$/);
    return m ? [m[1], Number(m[2]), Number(m[3])] : [text];
};
const attempt = async m => {
    try {
        await createFfrfReductionFromMesh(source, m);
        return "no exception";
    } catch (e) {
        return e.message;
    }
};
const plain = m => ({ ...m, numModes: 0, gravityShapes: false, boundaryRotations: false });
const refused = {
    few_boundary: m => { m.boundary = [0, 2]; },
    no_rotational_boundary: m => { m.boundary = []; m.boundaryRotations = true; },
    fixed_node: m => { m.nodes[4].fixed = true; },
    nonfinite_node: null,
    moved_node: m => { const [x, y, z] = m.nodes[4].position; m.nodes[4].current = { position: [x + 1e-6, y, z] }; },
    turned_node: m => {
        const [w, x, y, z] = m.nodes[2].rotation, s = 5e-7;
        m.nodes[2].current = { rotation: [w - s * x, x + s * w, y + s * z, z - s * y] };
    },
    unlisted_node: m => { m.elements.push({ nodes: [0, 1, 99, 7], young: 1, poisson: 0, density: 1 }); },
    coordinates: m => { m.elements.push({ nodes: [3, 4, 0], young: 1, poisson: 0, density: 1 }); },
    reference_force: m => { m.elements[4].force[0] = 0.5; },
    nonfinite_operators: null,
    element_rigid: m => { m.elements[3].stiffness[7] += 7; },
    offset_mass: m => { for (const e of m.elements) e.section = generic(0.007); },
    boundary_null: m => { m.boundary[2] = 0xffffffff; },
    boundary_duplicate: m => { m.boundary.push(2); },
    applied_force: m => { m.nodes[4].force = [0, 1, 0]; },
    applied_frame_force: m => { m.nodes[2].force = [0, 1, 0]; },
    applied_torque: m => { m.nodes[2].torque = [0, 1, 0]; },
    applied_boundary_torque: m => { m.nodes[3].torque = [0, 1, 0]; },
    applied_boundary_force: m => { m.nodes[3].force = [0, 1, 0]; },
    load: m => { m.loads = [[0], [5]]; },
    load_on_rotations: m => { m.loads = [[1, 4]]; },
    contact: m => { m.contacts = [[], [2, 8]]; },
    constraint: m => { m.constraints = [0, 0, 0, 7, 7, 7].map(n => [[n, 0], [n, 2]]); },
    boundary_constraint: m => { m.constraints = [[[0, 0]], [[9, 2]]]; },
    too_many_modes: m => { m.numModes = 28; },
};
const texts = (await readFile(new URL("fea-ffrf-mesh.txt", import.meta.url), "utf8")).trim().split("\n").map(l => l.split("\t"));
assert.deepEqual(texts.map(t => t[0]).sort(), Object.keys(refused).sort());
for (const [label, want] of texts) {
    if (refused[label] === null) continue;
    const id = ["coordinates", "reference_force", "element_rigid"].includes(label) ? 4 :
        /frame|torque|rotation|turned|offset|applied_boundary/.test(label) ? 5 : 0;
    const m = { ...plain(mesh(id)), boundary: { 0: [0, 2, 9], 4: [0, 1, 2], 5: [1, 3, 4] }[id] };
    refused[label](m);
    const got = split(await attempt(m)), expected = split(want);
    assert.equal(got[0], expected[0], label);
    assert.equal(got.length, expected.length, label);
    for (let i = 1; i < got.length; ++i) assert.ok(Math.abs(got[i] - expected[i]) <= 1e-6 * expected[i], label);
}
const good = () => plain(mesh(0));
await assert.rejects(createFfrfReductionFromMesh(source, { ...good(), nodes: [{ position: [NaN, 0, 0] }] }), RangeError);
await assert.rejects(createFfrfReductionFromMesh(source, { ...good(), extra: 1, elements: [{ nodes: [0, 1, 2, 3], young: 1 }] }), RangeError);
assert.equal(await attempt({ ...good(), boundaryRotations: true }), "FFRF boundary node 0 is not xyzrot");
assert.equal(await attempt({ ...good(), constraints: [[[0, 256]]] }), "FFRF mesh input is invalid");
assert.equal(await attempt({ ...good(), boundary: [0, 2, 0.5] }), "FFRF mesh input is invalid");
assert.equal(await attempt({ ...good(), constraints: [[[0, 3]]] }), "FFRF constraint 0 has an unlisted coordinate");

// Limits, with one instance: the largest number of beams, whose recovery data are the largest result, and one more. A
// refused call leaves the held result.
const wasm = (await WebAssembly.instantiate(source, {})).exports;
const put = data => {
    const at = wasm.mesh_values(data.length) >>> 0;
    assert.notEqual(at, 0);
    new Float64Array(wasm.memory.buffer, at, data.length).set(data);
};
const nodes = 45;
const frames = Array.from({ length: nodes }, (_, i) => [...[i, 0, 0, 1, 0, 0, 0], ...[i, 0, 0, 1, 0, 0, 0],
    1, 0, 1, 1, 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0]).flat();
const beam = i => [2, 2, i % (nodes - 1), i % (nodes - 1) + 1, 0, 1, 0, 0, 0, 0, 0, 0, 1, 0.1, 0.1, 1000, 1e7, 4e6, 0, 0, 0];
const beams = count => [nodes, ...frames, count, ...Array.from({ length: count }, (_, i) => beam(i)).flat(), 0, 0, 0, 3, 0, 20, 44];
const text = () => {
    const size = wasm.ffrf_reduction_error();
    return new TextDecoder().decode(new Uint8Array(wasm.memory.buffer, wasm.surface_bytes() >>> 0, size));
};
put(beams(4096));
assert.equal(wasm.ffrf_reduction_mesh(0, 0, 1, 0), 18, text());
assert.equal(wasm.ffrf_reduction_get(21), 1 + 151 * 4096);
for (const [data, message] of [
    [beams(4097), "FFRF model has too many elements, attached items or section points for this port"],
    [new Float64Array(3 * 512 * 512 + 1), "FFRF mesh input is invalid"],
]) {
    put(data);
    assert.equal(wasm.ffrf_reduction_mesh(0, 0, 1, 0), 0);
    assert.equal(text(), message);
    assert.equal(wasm.ffrf_reduction_get(21), 1 + 151 * 4096);
}
assert.ok(wasm.memory.buffer.byteLength < 96 << 20, `memory ${wasm.memory.buffer.byteLength}`);
console.log(`fea_ffrf_mesh: operators ${worst[0].toExponential(1)}, reduction ${worst[1].toExponential(1)}, exact rule ${rule.toExponential(1)}, memory ${wasm.memory.buffer.byteLength >> 20} MiB`);

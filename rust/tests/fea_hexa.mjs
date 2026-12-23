// ChElementHexaCorot_8 and _20, the hexahedron face loader and two mesh
// problems, replayed through WebAssembly from the CSV files of fea_hexa.rs.
// Tolerances match the native test: 1e-11 scaled by (1 + |expected|) for
// element values and 1e-9 for the mesh solves. Blocks of twenty-node
// hexahedra stay below 96 MiB: an 8 x 6 x 6 block (the densest accepted
// block measured, 80 MiB with the residual check of the static solve)
// solves, and a 16 x 8 x 8 cube at the 1,024-element limit exceeds the
// sparse matrix limit of the mixed mesh and is refused.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createHexahedra } from "../web/chrono.mjs";

let memory;
const instantiate = WebAssembly.instantiate;
WebAssembly.instantiate = async (...args) => {
    const result = await instantiate(...args);
    memory = (result.exports ?? result.instance.exports).memory;
    return result;
};
const LIMIT = 96 << 20;
const wasm = await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm");
const ELEMENT_TOLERANCE = 1e-11;
const MESH_TOLERANCE = 1e-9;
const stats = { compared: 0, worst: 0 };

async function rows(name) {
    const text = await readFile(new URL(name, import.meta.url), "utf8");
    return text.trim().split("\n").map(line => line.split(",").map(Number));
}
function close(label, actual, expected, tolerance) {
    const error = Math.abs(actual - expected) / (1 + Math.abs(expected));
    stats.compared += 1;
    stats.worst = Math.max(stats.worst, error);
    assert.ok(error <= tolerance, `${label}: ${actual} vs ${expected} (error ${error})`);
}
function all(label, actual, expected, tolerance) {
    assert.equal(actual.length, expected.length, `${label} length`);
    actual.forEach((value, i) => close(`${label}[${i}]`, value, expected[i], tolerance));
}
function triples(values) {
    const out = [];
    for (let i = 0; i < values.length; i += 3) out.push(Array.from(values.slice(i, i + 3)));
    return out;
}
const material = (young, poisson, density, alpha = 0, beta = 0) => ({ young, poisson, density, alpha, beta });
const base = material(300, 0.3, 8);
const norm = v => Math.hypot(...v);
const total = values => norm(triples(values).reduce((a, b) => a.map((x, i) => x + b[i]), [0, 0, 0]));

async function element(name, csv, expectedCounts) {
    const hexa = await createHexahedra(wasm);
    const n = name === "hexa8" ? 8 : 20;
    const d = 3 * n;
    const geometry = [];
    let positions = [];
    const counts = new Array(10).fill(0);
    for (const row of await rows(csv)) {
        const code = row[0];
        counts[code] += 1;
        const zero = Array.from({ length: n }, () => [0, 0, 0]);
        if (code === 0) {
            assert.equal(row[1], geometry.length);
            geometry.push(triples(row.slice(2)));
        } else if (code === 1) {
            const e = hexa.element(name, geometry[0], base);
            const z = row.slice(1, 4);
            const s = e.shape(z);
            let at = 4;
            all("N", s.functions, row.slice(at, at + n), ELEMENT_TOLERANCE);
            at += n;
            all("J", s.jacobian, row.slice(at, at + 9), ELEMENT_TOLERANCE);
            at += 9;
            all("J1", s.derivatives, row.slice(at, at + 3 * n), ELEMENT_TOLERANCE);
            at += 3 * n;
            close("detJ", s.determinant, row[at], ELEMENT_TOLERANCE);
            all("B", s.strainMatrix, row.slice(at + 1, at + 1 + 6 * d), ELEMENT_TOLERANCE);
        } else if (code === 2) {
            const e = hexa.element(name, geometry[row[1]], material(row[3], row[4], row[5]), row[2]);
            const k = e.stiffness();
            close("volume", k.volume, row[6], ELEMENT_TOLERANCE);
            close("mass", k.nodeMass, row[7], ELEMENT_TOLERANCE);
            all("K", k.matrix, row.slice(8), ELEMENT_TOLERANCE);
        } else if (code === 3) {
            const e = hexa.element(name, geometry[0], material(300, 0.3, 8, row[2], row[3]));
            positions = triples(row.slice(4, 4 + d));
            const state = e.state(positions, triples(row.slice(4 + d, 4 + 2 * d)));
            let at = 4 + 2 * d;
            all("A", state.rotation, row.slice(at, at + 9), ELEMENT_TOLERANCE);
            at += 9;
            all("u", state.displacement, row.slice(at, at + d), ELEMENT_TOLERANCE);
            all("Fi", state.forces, row.slice(at + d, at + 2 * d), ELEMENT_TOLERANCE);
        } else if (code === 4) {
            const e = hexa.element(name, geometry[0], base);
            e.state(positions, zero);
            const s = e.strain(row.slice(2, 5));
            all("strain", s.strain, row.slice(5, 11), ELEMENT_TOLERANCE);
            all("stress", s.stress, row.slice(11, 17), ELEMENT_TOLERANCE);
        } else if (code === 5) {
            const e = hexa.element(name, geometry[0], material(300, 0.3, 8, row[2], row[3]));
            e.state(positions, zero);
            all("KRM", e.krm(row[4], row[5], row[6]), row.slice(7), ELEMENT_TOLERANCE);
        } else if (code === 6) {
            const e = hexa.element(name, geometry[0], base);
            const load = e.load(row.slice(1, 4), row.slice(4, 7));
            all("NF", load.loads, row.slice(7, 7 + d), ELEMENT_TOLERANCE);
            close("NF detJ", load.determinant, row[7 + d], ELEMENT_TOLERANCE);
        } else if (code === 7) {
            const e = hexa.element(name, geometry[0], base);
            all("gravity", e.gravity(row[1], row.slice(2, 5)), row.slice(5), ELEMENT_TOLERANCE);
        } else if (code === 8) {
            const e = hexa.element(name, geometry[row[1]], base);
            const geometryRow = e.faceGeometry(row[2], 0.3, -0.2);
            close("face detJ", geometryRow.determinant, row[5], ELEMENT_TOLERANCE);
            all("normal", geometryRow.normal, row.slice(6, 9), ELEMENT_TOLERANCE);
            const q = e.face(row[2], row[3], row[4], { chrono: true });
            all("face Q", q, row.slice(9), ELEMENT_TOLERANCE);
            if (row[1] === 1) {
                // A rectangle: Chrono's determinant is four times the true one, so the
                // default load is the pressure times the area.
                const exact = e.face(row[2], row[3], row[4]);
                close("Chrono / exact", total(q) / total(exact), 4, ELEMENT_TOLERANCE);
                close("pressure x area", total(exact), row[4] * [1, 3, 0.75, 3, 0.75, 1][row[2]], ELEMENT_TOLERANCE);
            }
        } else if (code === 9) {
            assert.ok(row[2] < 1e-12);
            assert.equal(row[3], 1);
        } else {
            assert.fail(`unknown record ${code}`);
        }
    }
    assert.deepEqual(counts.slice(1), expectedCounts);
}

async function mesh(name, csv) {
    const nodes = [], elements = [], solution = [], history = [];
    for (const row of await rows(csv)) {
        if (row[0] === 10) nodes.push({ position: row.slice(2, 5), fixed: row[5] !== 0, loaded: row[6] !== 0 });
        else if (row[0] === 11) elements.push(row.slice(2));
        else if (row[0] === 12) solution.push(row.slice(2, 5));
        else if (row[0] === 13) history.push(row);
        else assert.fail(`unknown record ${row[0]}`);
    }
    assert.equal(history.length, 10);
    assert.equal(solution.length, nodes.length);
    const steel = material(2.0e4, 0.3, 1, 0.1, 0.002);
    async function build() {
        const hexa = await createHexahedra(wasm);
        const m = hexa.mesh([0, 0, -9.81]);
        m.setCompiledQuirks(true);
        nodes.forEach(node => m.addNode(node.position, node.fixed));
        elements.forEach(ids => m.addElement(name, ids, steel));
        nodes.forEach((node, id) => node.loaded && m.setLoad(id, [0, 0.2, -0.5]));
        return m;
    }
    const statics = await build();
    statics.solveStatic();
    statics.state().nodes.forEach((node, id) => all("static", node.position, solution[id], MESH_TOLERANCE));
    const transient = await build();
    history.forEach((row, step) => {
        transient.step(0.01);
        const state = transient.state();
        assert.equal(row[1], step + 1);
        close("time", state.time, row[2], 1e-14);
        state.nodes.forEach((node, id) =>
            all("transient", [...node.position, ...node.velocity], row.slice(3 + 6 * id, 9 + 6 * id), MESH_TOLERANCE));
    });
}

const counts = [8, 5, 6, 4, 4, 3, 3, 36, 2];
await element("hexa8", "fea-hexa8.csv", counts);
await element("hexa20", "fea-hexa20.csv", counts);
await mesh("hexa8", "fea-hexa8-mesh.csv");
await mesh("hexa20", "fea-hexa20-mesh.csv");

{
    const hexa = await createHexahedra(wasm);
    const table = await rows("fea-hexa-ancf-material.csv");
    assert.equal(table.length, 4);
    table.forEach((row, i) => {
        assert.equal(row[0], 14);
        const d = i === 0
            ? hexa.ancfMaterial({ density: row[1], young: row[2], poisson: row[5] })
            : hexa.ancfMaterial({ density: row[1], young: row.slice(2, 5), poisson: row.slice(5, 8), shear: row.slice(8, 11) });
        all("ancf D", d, row.slice(11), ELEMENT_TOLERANCE);
    });
    assert.throws(() => hexa.ancfMaterial({ density: 1, young: 0, poisson: 0.3 }));
    assert.throws(() => hexa.ancfMaterial({ density: 1, young: 1, poisson: 1 }));
}

// Rejections leave the stored element and mesh usable.
const hexa = await createHexahedra(wasm);
const unit = [[0, 0, 0], [1, 0, 0], [1, 1, 0], [0, 1, 0], [0, 0, 1], [1, 0, 1], [1, 1, 1], [0, 1, 1]];
const good = hexa.element("hexa8", unit, base);
assert.throws(() => hexa.element("hexa8", unit.slice(1), base));
assert.throws(() => hexa.element("hexa9", unit, base));
assert.throws(() => hexa.element("hexa8", unit, material(300, 0.5, 8)));
assert.throws(() => hexa.element("hexa8", unit, base, 5));
assert.throws(() => hexa.element("hexa8", [...unit.slice(0, 7), [NaN, 1, 1]], base));
assert.throws(() => hexa.element("hexa8", [...unit.slice(4), ...unit.slice(0, 4)], base));
assert.ok(Math.abs(good.stiffness().volume - 1) < 1e-13);
assert.throws(() => good.state(unit.slice(1), unit));
assert.throws(() => good.face(6, 2, 1));
assert.throws(() => good.gravity(0, [0, 0, -9.81]));
const m = hexa.mesh([0, 0, 0]);
m.setCompiledQuirks(true);
assert.throws(() => m.addNode([0, NaN, 0]));
assert.throws(() => m.addElement("hexa8", [0, 1, 2, 3, 4, 5, 6, 7], base));
assert.throws(() => m.setLoad(0, [0, 0, 1]));
assert.throws(() => m.solveStatic());
// Twenty-node hexahedra of 0.1 m on an a x b x c block, the x = 0 face fixed.
async function block20(a, b, c) {
    const hexa = await createHexahedra(wasm);
    const m = hexa.mesh([0, 0, -9.81]);
    m.setCompiledQuirks(true);
    const ids = new Map();
    const node = (x, y, z) => {
        const key = `${x},${y},${z}`;
        if (!ids.has(key)) ids.set(key, m.addNode([0.05 * x, 0.05 * y, 0.05 * z], x === 0));
        return ids.get(key);
    };
    const corners = [[0, 0, 0], [2, 0, 0], [2, 2, 0], [0, 2, 0], [0, 0, 2], [2, 0, 2], [2, 2, 2], [0, 2, 2]];
    const edges = [[0, 1], [1, 2], [2, 3], [3, 0], [4, 5], [5, 6], [6, 7], [7, 4], [0, 4], [1, 5], [2, 6], [3, 7]];
    for (let i = 0; i < a; i++) for (let j = 0; j < b; j++) for (let k = 0; k < c; k++) {
        const p = corners.map(([x, y, z]) => [2 * i + x, 2 * j + y, 2 * k + z]);
        const mid = edges.map(([u, v]) => p[u].map((q, d) => (q + p[v][d]) / 2));
        m.addElement("hexa20", [...p, ...mid].map(q => node(...q)), base);
    }
    return m;
}
const beam = await block20(8, 6, 6);
beam.solveStatic();
beam.step(0.01);
assert.ok(memory.buffer.byteLength < LIMIT, `${memory.buffer.byteLength >> 20} MiB`);
// The other order, with the damping matrix of the documented step, and a block whose matrix fits but whose factors
// exceed the budget late in the elimination: the static solve keeps no copy of its matrix.
for (const [a, refused] of [[8, false], [10, true]]) {
    const block = await block20(a, 6, 6);
    block.setCompiledQuirks(false);
    for (const run of [() => block.step(0.01), () => block.solveStatic()]) {
        if (refused) assert.throws(run);
        else run();
    }
    assert.ok(memory.buffer.byteLength < LIMIT, `${a}: ${memory.buffer.byteLength >> 20} MiB`);
    console.log(`${a} x 6 x 6 blocks of twenty-node hexahedra: ${memory.buffer.byteLength >> 20} MiB`);
}
const cube = await block20(16, 8, 8);
assert.throws(() => cube.solveStatic());
assert.throws(() => cube.step(0.01));
assert.ok(memory.buffer.byteLength < LIMIT, `${memory.buffer.byteLength >> 20} MiB`);
console.log(`${stats.compared} values compared through WebAssembly, largest scaled error ${stats.worst.toExponential(2)}`);

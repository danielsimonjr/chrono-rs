// Replay fea-ffrf-reduction.csv and .txt (ChFfrfReduction.h) through WebAssembly; see fea_ffrf_reduction.rs.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createFfrfReduction } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
// Relative to the largest entry of each matrix, as in the native replay (measured 1.3e-13 there).
const TOLERANCE = 1e-12;
const NAMES = ["positions", "M", "K", "boundary", "settings", "tetrahedra", "reference_center", "reference_positions", "Psi", "eigenvalues", "counts", "Mbar", "Kbar", "Gamma", "M0", "C", "H", "boundary_reference", "surface", "solid_stress", "rayleigh", "modal", "recover_q", "recover_frame", "recovered_nodes", "recovered_solids"];
const cases = new Map();
for (const line of (await readFile(new URL("fea-ffrf-reduction.csv", import.meta.url), "utf8")).trim().split("\n")) {
    const [c, code, ...rest] = line.split(",");
    const name = NAMES[+code];
    const v = rest.map(Number);
    if (!cases.has(+c)) cases.set(+c, new Map());
    cases.get(+c).set(name, { rows: v[0], cols: v[1], data: v.slice(2) });
}
let worst = 0;
function compare(label, actual, expected) {
    assert.equal(actual.length, expected.length, `${label} length`);
    const scale = expected.reduce((s, v) => Math.max(s, Math.abs(v)), 1e-300);
    for (let i = 0; i < expected.length; ++i) {
        const error = Math.abs(actual[i] - expected[i]) / scale;
        worst = Math.max(worst, error);
        assert.ok(error <= TOLERANCE, `${label}[${i}]: ${actual[i]} vs ${expected[i]}`);
    }
}
const chunk = (d, w) => Array.from({ length: d.length / w }, (_, i) => d.slice(w * i, w * i + w));
function input(c) {
    const f = name => c.get(name).data;
    const matrix = name => ({ size: c.get(name).rows, entries: chunk(f(name), 3) });
    return {
        positions: chunk(f("positions"), 3), mass: matrix("M"), stiffness: matrix("K"), boundary: f("boundary"),
        numModes: f("settings")[0], gravityShapes: f("settings")[1] !== 0,
        tetrahedra: chunk(f("tetrahedra"), 6).map(t => ({ nodes: t.slice(0, 4), youngModulus: t[4], poissonRatio: t[5] })),
    };
}
const projector = (psi, rows, cols, from, to) => {
    const p = new Float64Array(rows * rows);
    for (let i = 0; i < rows; ++i)
        for (let j = 0; j < rows; ++j)
            for (let k = from; k < to; ++k) p[i * rows + j] += psi[i * cols + k] * psi[j * cols + k];
    return p;
};
const columns = (a, rows, cols, from, to) => Array.from({ length: rows }, (_, i) => Array.from(a.slice(i * cols + from, i * cols + to))).flat();
for (const [id, c] of cases) {
    const r = await createFfrfReduction(module, input(c));
    const e = name => c.get(name).data;
    assert.deepEqual([r.numRequestedModes, r.numDynamicModes, r.numGravityShapes], e("counts"), `${id} counts`);
    compare(`${id} center`, r.referenceCenter, e("reference_center"));
    compare(`${id} positions`, r.referencePositions.flat(), e("reference_positions"));
    compare(`${id} eigenvalues`, r.fixedInterfaceEigenvalues, e("eigenvalues"));
    compare(`${id} boundary_reference`, r.model.boundaryReference.flat(), e("boundary_reference"));
    assert.deepEqual(r.surface.flat(), e("surface"), `${id} surface`);
    compare(`${id} solid_stress`, r.solidStress, e("solid_stress"));
    const { rows, cols } = c.get("Psi");
    const nb = 3 * e("boundary").length, nd = r.numDynamicModes;
    assert.equal(r.numCoordinates, cols);
    if (id < 3) {
        compare(`${id} Psi`, r.psi, e("Psi"));
        for (const name of ["Mbar", "Kbar", "Gamma", "M0", "C", "H"]) compare(`${id} ${name}`, r.model[name.toLowerCase()], e(name));
    } else {
        compare(`${id} static`, columns(r.psi, rows, cols, 0, nb), columns(e("Psi"), rows, cols, 0, nb));
        compare(`${id} gravity`, columns(r.psi, rows, cols, nb + nd, cols), columns(e("Psi"), rows, cols, nb + nd, cols));
        compare(`${id} projector`, projector(r.psi, rows, cols, nb, nb + nd), projector(e("Psi"), rows, cols, nb, nb + nd));
    }
    if (c.has("rayleigh")) {
        compare(`${id} rayleigh`, r.setRayleighDamping(0.7, 2e-4).rbar, e("rayleigh"));
        compare(`${id} modal`, r.setModalDamping(0.03).rbar, e("modal"));
        const f = e("recover_frame");
        const s = r.recover({ position: f.slice(0, 3), rotation: f.slice(3) }, e("recover_q"));
        compare(`${id} nodes`, s.nodes.flatMap(n => [...n.position, ...n.rotation]), e("recovered_nodes"));
        compare(`${id} solids`, s.solids.flat(), e("recovered_solids"));
        // Rejections keep the model and give the compiled texts.
        const texts = new Map((await readFile(new URL("fea-ffrf-reduction.txt", import.meta.url), "utf8")).trim().split("\n")
            .map(l => l.split("\t")));
        const before = r.model.rbar.slice();
        assert.throws(() => r.setRayleighDamping(-1, 0), { message: texts.get("rayleigh_negative") });
        assert.throws(() => r.setModalDamping(-0.1), { message: texts.get("modal_negative") });
        assert.deepEqual(r.model.rbar, before);
        assert.deepEqual(Array.from(r.setModalDamping(0.03).rbar), Array.from(before));
        const q = e("recover_q");
        assert.throws(() => r.recover({}, [...q.slice(0, -1), NaN]));
        await assert.rejects(createFfrfReduction(module, { ...input(c), boundary: [0, 2] }), { message: texts.get("two_boundary") });
        await assert.rejects(createFfrfReduction(module, { ...input(c), boundary: [0, 2, 12] }), { message: texts.get("boundary_range") });
        await assert.rejects(createFfrfReduction(module, { ...input(c), numModes: 28 }), { message: texts.get("too_many_modes") });
        const k = input(c);
        k.stiffness.entries.push([4, 4, 1e3]);
        await assert.rejects(createFfrfReduction(module, k), { message: texts.get("rigid_motion") });
    }
}
// Limits: the largest accepted entry count (512 x 512 per matrix, 170 nodes) and one entry more.
const wasm = (await WebAssembly.instantiate(module, {})).exports;
const n = 170, nm = 512 * 512;
const write = count => {
    const at = wasm.mesh_values(count) >>> 0;
    assert.notEqual(at, 0);
    new Float64Array(wasm.memory.buffer, at, count).fill(0).set([0, 1, 2], count - 3);
};
write(3 * n + 6 * nm + 3);
assert.equal(wasm.ffrf_reduction_build(n, 3 * n, nm, nm, 3, 0, 0, 1), 0);
const errorSize = wasm.ffrf_reduction_error();
const sizeError = new TextDecoder().decode(new Uint8Array(wasm.memory.buffer, wasm.surface_bytes() >>> 0, errorSize));
assert.equal(sizeError, "FFRF reference bounding box has a nonpositive or nonfinite diagonal");
write(3 * n + 6 * nm + 6);
assert.equal(wasm.ffrf_reduction_build(n, 3 * n, nm + 1, nm, 3, 0, 0, 1), 0);
assert.ok(wasm.memory.buffer.byteLength < 96 << 20, `memory ${wasm.memory.buffer.byteLength}`);
assert.equal(wasm.ffrf_reduction_get(0), 0);
console.log(`fea_ffrf_reduction: ${cases.size} cases, largest relative error ${worst.toExponential(2)}`);

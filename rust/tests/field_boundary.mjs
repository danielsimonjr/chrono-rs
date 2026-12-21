// Independent ten-node thermal assembly from src/tests/rust/field-boundary.sh.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { parseMesh } from "../web/chrono.mjs";

const wasm = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const input = await readFile(new URL("../web/quadratic.inp", import.meta.url), "utf8");
const csv = await readFile(process.argv[3] ?? new URL("field-boundary.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 34);
const near = (x, y, tol) => assert.ok(Math.abs(x - y) < tol, `${x} vs ${y}`);
function compare(a, b, tol) {
    assert.equal(a.length, b.length);
    a.forEach((v, i) => near(v, b[i], tol));
}
const sum = v => v.reduce((a, b) => a + b, 0);
const q = [-12, 18, -30];
const top = [18, 20, 26, 19, 23, 22];
const mesh = await parseMesh(wasm, "abaqus10", input);
const curved = await parseMesh(wasm, "abaqus10", input.replace("23, 0.5, 0.5, 1", "23, 0.5, 0.5, 1.125"));
for (const [bowed, surface] of [mesh, curved].entries()) {
    const faces = surface.boundary();
    assert.equal(faces.length, 12);
    const remaining = new Set(faces.map(ids => ids.join(",")));
    for (const row of rows.slice(bowed * 12, (bowed + 1) * 12)) {
        assert.equal(row.length, 37);
        assert.equal(row[0], bowed);
        const face = row.slice(1, 7);
        assert.ok(remaining.delete(face.join(",")));
        const [a, b, c, ab, bc, ca] = face;
        const reverse = [a, c, b, ca, bc, ab];
        const load = surface.directionalFlux([face], q);
        compare(load, row.slice(10), 2e-12);
        compare(load.map(v => -v), surface.directionalFlux([reverse], q), 2e-12);
        compare(surface.surfaceFlux([face], 30), surface.surfaceFlux([reverse], 30), 2e-12);
    }
    near(sum(surface.directionalFlux(faces, q)), 0, 2e-12);
    near(sum(surface.directionalFlux([top], q)), bowed ? 17.5 : 15, 2e-12);
}

const patch = mesh.directionalFlux([top], q);
const all = mesh.directionalFlux(mesh.boundary(), q);
let previous = new Float64Array(27).fill(20);
let heat = 480;
for (const [step, row] of rows.slice(24).entries()) {
    assert.equal(row.length, 85);
    assert.deepEqual(row.slice(0, 2), [2, step]);
    const transient = step > 0 && step <= 8;
    const prescribed = new Map((step ? mesh.sets.get("BASE") : [0]).map(i => [i, 20]));
    const sources = step ? patch : all;
    compare(sources, row.slice(4, 31), 2e-12);
    const result = mesh.solveField({ coefficient: 6, capacity: 24, sources, prescribed,
        tolerance: 1e-13, ...(transient ? { previous, dt: 0.125 } : {}) });
    near(result.thermalEnergy, row[2], 1e-9);
    near(result.energy, row[3], 1e-9);
    compare(result.values, row.slice(31, 58), 1e-10);
    compare(result.reactions, row.slice(58), 1e-10);
    const net = sum(sources) + sum(result.reactions);
    if (transient) {
        near(result.thermalEnergy - heat, net * 0.125, 1e-10);
        heat = result.thermalEnergy;
        previous = result.values;
    } else {
        near(net, 0, 1e-10);
        if (!step) {
            mesh.points.forEach(([x, y, z], i) => near(result.values[i], 20 + 2*x - 3*y + 5*z, 1e-10));
            for (const g of mesh.gradients(result.values)) compare(g.map(v => -6*v), q, 1e-10);
        }
    }
}

const linear = await parseMesh(wasm, "abaqus", input);
const linearTop = linear.boundary().filter(ids => ids.every(i => linear.points[i][2] === 1));
near(sum(linear.directionalFlux(linearTop, q)), 30, 1e-12);
for (const bad of [[0, 1], [0, NaN, 0], [0, Infinity, 0]]) {
    assert.throws(() => mesh.directionalFlux([top], bad), RangeError);
}
assert.throws(() => mesh.directionalFlux([top, top], q), RangeError);
assert.throws(() => linear.directionalFlux([top], q), RangeError);

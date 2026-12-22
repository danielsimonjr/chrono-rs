// Match local ChElementTetraCorot_4_P state, loads and assembly.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createThermalMesh } from "../web/chrono.mjs";

const wasm = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(process.argv[3] ?? new URL("thermal-element.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 24);
const orders = [[0, 1, 2, 3], [3, 2, 0, 1], [1, 2, 3, 0], [2, 0, 1, 3]];
const uvw = [[1,0,0], [0,0.5,0.5], [0.25,0.25,0.25], [0,0,0], [0.125,0.25,0.5], [0.6,0.5,-0.2]];
const watts = [4, -3, 9, 0.75, 1.125, -2];
const maxima = { state: 0, operators: 0, projection: 0, rotation: 0 };
for (const [kind, ids] of orders.entries()) {
    const mesh = await createThermalMesh(wasm);
    const points = kind === 0 ? [[0,0,0], [1,0,0], [0,1,0], [0,0,1]]
        : [[1,-2,3], [3,-1,3], [1,-0.25,3.5], [0.5,-2.25,4.125]];
    const mask = [1, 10, 0, 12][kind];
    points.forEach((p, i) => {
        mesh.addNode(p, 10 + 4*i*i, Boolean(mask & (1 << i)));
        mesh.setTemperatureRate(i, 0.25 - i*0.125);
    });
    mesh.addTetra(ids, { conductivity: 3, density: 4, specificHeat: 6 });
    const before = mesh.element(0);
    for (let step = 0; step <= 5; step++) {
        if (step === 3) mesh.setMaterial(0, { conductivity: 7, density: 2, specificHeat: 5 });
        if (step === 4) mesh.setFixed(0, !mesh.isFixed(0));
        if (step) mesh.stepDirect(1 / 32);
        const ref = rows[6 * kind + step];
        assert.equal(ref.length, 101);
        const e = mesh.element(0);
        assert.deepEqual(e.rates, ids.map(i => mesh.temperatureRate(i)));
        const h = mesh.elementKrm(0, step - 2, 0.125 * step, -50);
        const inc = mesh.elementIncrement(0, [-1.5,-0.5,0.5,1.5].map(x => x*(step + 1)));
        const p = mesh.elementLoad(0, uvw[step], watts[step]);
        const rot = mesh.elementRotation(0, ids.map(i => {
            const [x,y,z] = points[i];
            return [4-y+0.125*step*x, 5+x, 6+z*(1+0.05*step)];
        }));
        const actual = [kind, step, ...e.nodes, ...e.active.map(Number), ...e.offsets, ...e.temperatures,
            ...e.rates, ...inc, e.volume, e.conductivity, e.density, e.specificHeat, e.nodalCapacity,
            ...e.gradient, ...e.gradients.flat(), ...e.stiffness.flat(), ...e.internal, ...h.flat(),
            ...p.shape, ...p.powers, p.detJ, p.temperature, ...rot.flat()];
        assert.equal(actual.length, ref.length);
        actual.forEach((x, i) => {
            const error = Math.abs(x - ref[i]);
            const field = i < 26 ? "state" : i < 82 ? "operators" : i < 92 ? "projection" : "rotation";
            maxima[field] = Math.max(maxima[field], error);
            assert.ok(error < 1e-10, `case ${kind} step ${step}, column ${i}: ${x} vs ${ref[i]}`);
        });
        if (step < 5) mesh.addPointPower(0, uvw[step], watts[step]);
    }
    assert.equal(before.conductivity, 3);
    assert.deepEqual(before.temperatures, ids.map(i => 10 + 4*i*i));
    assert.throws(() => mesh.element(1), RangeError);
    assert.throws(() => mesh.elementKrm(0, NaN), RangeError);
    assert.throws(() => mesh.setMaterial(0, { conductivity: 0, density: 4, specificHeat: 6 }), RangeError);
    assert.throws(() => mesh.setTemperatureRate(4, 1), RangeError);
    assert.throws(() => mesh.addPointPower(0, uvw[5], 1), RangeError);
    assert.throws(() => mesh.elementLoad(0, uvw[1], Infinity), RangeError);
    assert.throws(() => mesh.elementIncrement(0, [1,2,3]), RangeError);
    assert.throws(() => mesh.elementRotation(0, Array(4).fill(points[0])), RangeError);
    // A cell mirrored in X gets the negated reflection, a proper rotation,
    // as ChElementTetraCorot_4_P::UpdateRotation.
    const [a, b, c] = mesh.elementRotation(0, ids.map(i => [-points[i][0], points[i][1], points[i][2]]));
    const det = a[0] * (b[1] * c[2] - b[2] * c[1]) - a[1] * (b[0] * c[2] - b[2] * c[0]) + a[2] * (b[0] * c[1] - b[1] * c[0]);
    assert.ok(Math.abs(det - 1) < 1e-12 && Math.abs(a[0] - 1) < 1e-12, `${a} ${b} ${c}`);
    mesh.setConductivityCurve(0, [[10, 1]]);
    assert.throws(() => mesh.element(0), RangeError);
}
console.log("Thermal element C++ differences", maxima);

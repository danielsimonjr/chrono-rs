// ChFEModelThermal with ChMaterial3DThermalNonlinear and implicit Euler.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createThermalMesh } from "../web/chrono.mjs";

const wasm = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(process.argv[3] ?? new URL("thermal-implicit.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 108);
const curve = [[0, 0.16], [250, 0.17], [300, 0.11]];
async function block(kind) {
    const mesh = await createThermalMesh(wasm);
    const positions = [[0.5, 0, 0], [0, 0.5, 0], [0, 0, 0.5], [0, 0, 0], [0, 0, -0.5]];
    const temperatures = [100, 230, 300, 260, 390];
    positions.forEach((p, i) => mesh.addNode(p, temperatures[i], i === 0));
    for (const ids of [[0, 1, 2, 3], [1, 0, 4, 3]]) {
        const id = mesh.addTetra(ids, { conductivity: 0.16, density: 1000, specificHeat: 1.11 });
        if (id < kind) mesh.setConductivityCurve(id, curve);
    }
    return mesh;
}
const maxima = { temperature: 0, reaction: 0, energy: 0, residual: 0, flux: 0, balance: 0 };
const near = (name, x, ref, tol) => {
    const error = Math.abs(x - ref);
    maxima[name] = Math.max(maxima[name], error);
    assert.ok(error < tol, `${name} ${x} != ${ref}`);
};
for (let kind = 0; kind <= 2; kind++) {
    const mesh = await block(kind);
    let time = 0;
    for (let step = 1; step <= 36; step++) {
        const r = rows[36 * kind + step - 1];
        const dt = step <= 12 ? 50 : step <= 24 ? 25 : 100;
        time += dt;
        assert.equal(r.length, 43);
        assert.deepEqual(r.slice(0, 4), [kind, step, dt, time]);
        mesh.setPower(1, r[4]);
        mesh.setPower(4, r[5]);
        const start = mesh.thermalEnergy();
        const old = [0, 1, 2, 3, 4].map(i => mesh.temperature(i));
        const { iterations, residual, thermalEnergy, rates, reactions } = mesh.stepImplicit(dt);
        assert.equal(iterations, r[6]);
        assert.ok(residual < 1e-8);
        near("residual", residual, r[7], 1e-10);
        near("energy", thermalEnergy, r[8], 1e-9);
        assert.equal(thermalEnergy, mesh.thermalEnergy());
        near("balance", thermalEnergy - start, dt * (r[4] + r[5] + reactions[0]), 4.1e-8);
        for (let j = 0; j < 5; j++) {
            near("temperature", mesh.temperature(j), r[9 + j], 1e-10);
            assert.ok(Math.abs(rates[j] - (r[9 + j] - old[j]) / dt) < 1e-11);
            near("reaction", reactions[j], r[14 + j], 1e-10);
        }
        for (let j = 0; j < 2; j++) {
            const samples = mesh.heatFluxSamples(j);
            assert.equal(samples.length, 4);
            samples.flat().forEach((q, i) => near("flux", q, r[19 + 12*j + i], 1e-10));
            mesh.heatFlux(j).forEach((q, i) =>
                near("flux", q, samples.reduce((mean, x) => mean + x[i] / 4, 0), 1e-10));
        }
    }
}
console.log("Implicit thermal field", maxima);
const mesh = await block(1);
const snapshot = mesh.heatFluxSamples(0);
for (const invalid of [undefined, [], [[1, -1]], [[1, 2, 3]], [[0, 1], [0, 2]], [[1, NaN]]]) {
    assert.throws(() => mesh.setConductivityCurve(0, invalid), RangeError);
}
assert.throws(() => mesh.heatFluxSamples(2), RangeError);
assert.throws(() => mesh.setConductivityCurve(-1, curve), RangeError);
assert.throws(() => mesh.stepImplicit(0), RangeError);
for (const options of [{ tolerance: 0 }, { maxIterations: 1.5 }, { maxIterations: 100001 },
    { maxIterations: 1, tolerance: 1e-12 }]) {
    assert.throws(() => mesh.stepImplicit(50, options), RangeError);
}
assert.throws(() => mesh.step(1), RangeError);
assert.deepEqual(mesh.heatFluxSamples(0), snapshot);
assert.equal(mesh.temperature(1), 230);
mesh.setConductivityCurve(0, null);
assert.deepEqual(mesh.heatFluxSamples(0), (await block(0)).heatFluxSamples(0));
mesh.stepDirect(1);

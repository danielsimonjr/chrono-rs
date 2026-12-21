// ChSystemSMC, ChElementTetraCorot_4_P, backward Euler with changing fixed temperatures.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createThermalMesh } from "../web/chrono.mjs";

const wasm = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(process.argv[3] ?? new URL("thermal-prescribed.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 64);
for (const direct of [false, true]) {
    const mesh = await createThermalMesh(wasm);
    for (const x of [0, 0.375, 1]) for (const z of [0, 0.25]) for (const y of [0, 0.5])
        mesh.addNode([x, y, z], 20);
    for (const a of [0, 4]) {
        const material = a === 0
            ? { conductivity: 3, density: 2, specificHeat: 8 }
            : { conductivity: 12, density: 4, specificHeat: 12 };
        for (const u of [1, 2, 4]) for (const v of [1, 2, 4]) {
            if (u !== v) mesh.addTetra([a, a + u, a + u + v, a + 7], material);
        }
    }
    mesh.setPower(0, 0.125);
    mesh.setPower(11, -0.25);
    const maxima = { energy: 0, temperature: 0, rate: 0, reaction: 0, flux: 0, balance: 0 };
    const close = (field, x, reference, tol) => {
        const error = Math.abs(x - reference);
        maxima[field] = Math.max(maxima[field], error);
        assert.ok(error < tol, `${field} ${x} != ${reference}`);
    };
    close("energy", mesh.thermalEnergy(), 90, 1e-12);
    let time = 0;
    for (const [i, row] of rows.entries()) {
        const step = i + 1;
        const dt = step >= 25 && step <= 48 ? 1 / 32 : 1 / 64;
        time += dt;
        assert.equal(row.length, 77);
        assert.deepEqual(row.slice(0, 3), [step, dt, time]);
        const power = step <= 16 ? 1.5 : step <= 24 ? -0.75 : 0;
        mesh.setPower(5, power);
        const prescribed = new Map();
        for (let j = 0; j < 12; j++) {
            const fixed = (row[4] & (1 << j)) !== 0;
            mesh.setFixed(j, fixed);
            assert.equal(mesh.isFixed(j), fixed);
            if (fixed && !(j < 4 && step >= 33 && step <= 40)) prescribed.set(j, row[5 + j]);
        }
        const start = mesh.thermalEnergy();
        const { thermalEnergy, rates, reactions } = mesh.stepPrescribed(dt, prescribed, { direct });
        assert.equal(thermalEnergy, mesh.thermalEnergy());
        close("energy", thermalEnergy, row[3], 1e-10);
        let input = power + 0.125 - 0.25;
        for (let j = 0; j < 12; j++) {
            close("temperature", mesh.temperature(j), row[5 + j], 1e-10);
            close("rate", rates[j], row[17 + j], 1e-9);
            close("reaction", reactions[j], row[29 + j], 1e-10);
            if (mesh.isFixed(j)) input += reactions[j];
            else close("reaction", reactions[j], 0, 1e-10);
            mesh.heatFlux(j).forEach((x, k) => close("flux", x, row[41 + j * 3 + k], 1e-9));
        }
        close("balance", thermalEnergy - start, dt * input, 1e-11);
    }
    console.log("Prescribed thermal block", direct ? "sparse LU" : "CG", maxima);
}

const mesh = await createThermalMesh(wasm);
for (const p of [[0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1]]) mesh.addNode(p, 20, true);
mesh.addTetra([0, 1, 2, 3], { conductivity: 6, density: 4, specificHeat: 12 });
mesh.setPower(3, 1.5);
const first = mesh.stepPrescribed(0.5, new Map([[3, 22]]));
assert.equal(first.thermalEnergy, 164);
assert.deepEqual([...first.rates], [0, 0, 0, 4]);
assert.throws(() => mesh.setFixed(0, 1), RangeError);
assert.throws(() => mesh.isFixed(4), RangeError);
assert.throws(() => mesh.stepPrescribed(0.25, new Map([[2, Number.MAX_VALUE]])), RangeError);
mesh.setFixed(3, false);
for (const invalid of [[], {}, new Map([[0, 21], [3, 0]]), new Map([[0, NaN]]), new Map([[-1, 21]])]) {
    assert.throws(() => mesh.stepPrescribed(1, invalid), RangeError);
}
assert.throws(() => mesh.stepPrescribed(1, new Map(), { direct: 1 }), RangeError);
assert.throws(() => mesh.stepPrescribed(0), RangeError);
assert.equal(mesh.thermalEnergy(), 164);
const second = mesh.stepPrescribed(1, new Map([[0, 22]]), { direct: true });
assert.equal(mesh.temperature(3), 22.5);
assert.equal(second.reactions[3], 0);
mesh.stepPrescribed(1);  // no changes to fixed nodes
assert.deepEqual([...first.reactions], [-2, 0, 0, 8.5]);  // no alias into later calls

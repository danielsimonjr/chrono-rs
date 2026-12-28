// Same TET4 and tolerances as field_thermal_shared.rs. The older scalar
// step has a lumped capacity while the implicit field uses consistent mass.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createFieldHeat, createThermalMesh, parseMesh } from "../web/chrono.mjs";
const wasm = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("field-thermal-shared.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 12);
const positions = [[1,0,0],[0,1,0],[0,0,1],[0,0,0]], cell = [0,1,2,3], fixed = [0,1,3];
const temperatures = [300,300,305,300], force = [0,1200,500], zero = [0,0,0], dt = 0.001;
const thermal = { density: 1000, specificHeat: 50, conductivity: 40 };
const stress = { kind: "stvenant", young: 2e6, poisson: 0.25, density: 1000 };
const options = { temperatures, fixed, orders: [[0,2]], heat: [[2,2000]], dt, maxIterations: 16, tolerance: 1e-10,
    acceptTerminated: false };
async function scalar() {
    const m = await createThermalMesh(wasm);
    positions.forEach((p, i) => m.addNode(p, temperatures[i], i !== 2));
    m.addTetra(cell, thermal);
    m.setPower(2, 2000);
    return m;
}
function close(a, b, tol) {
    assert.ok(Math.abs(a - b) <= tol, `${a} != ${b}, bound ${tol}`);
}
function vector(a, b, tol) {
    assert.equal(a.length, 3);
    a.forEach((v, i) => close(v, b[i], tol));
}
const mesh = await parseMesh(wasm, "tetgen", `4 3 0 0
1 1 0 0
2 0 1 0
3 0 0 1
4 0 0 0`, `1 4 0
1 1 2 3 4`);
const { model, thermoModel } = await createFieldHeat(wasm);
const field = thermoModel(thermal, stress, positions, [cell], {
    ...options, fixedPositions: fixed, loads: [[2,force]], expansion: 2e-4, rest: 300, steps: 12,
});
const heat = await scalar(), lumped = await scalar();
const config = { ...thermal, ...stress, dt, expansion: 2e-4, referenceTemperature: 300, fixed,
    prescribed: new Map(fixed.map(i => [i,300])), heat: [0,0,2000,0], forces: [zero,zero,force,zero],
    tolerance: 1e-8, maxIterations: 16 };
let previous = { temperature: temperatures };
for (const [i, r] of rows.entries()) {
    assert.equal(r.length, 13);
    assert.equal(i + 1, r[0]);
    const f = field[i+1];
    assert.ok(f.converged);
    close(f.time, r[1], 1e-14);
    const { state, flux } = mesh.stepThermoelastic({ ...config, previous });
    previous = state;
    heat.stepImplicit(dt, options);
    lumped.stepDirect(dt);
    for (const t of [f.temperatures[2], state.temperature[2], heat.temperature(2)]) close(t, r[2], 1e-9);
    close(lumped.temperature(2), r[12], 1e-9);
    assert.ok(Math.abs(r[2] - r[12]) > 1e-4);
    for (const q of [heat.heatFluxSamples(0)[0], flux[0]]) vector(q, r.slice(3,6), 1e-7);
    vector(f.positions[2], r.slice(6,9), 1e-10);
    vector(state.displacement[2].map((v,j) => v+positions[2][j]), r.slice(6,9), 1e-10);
    for (const v of [f.velocities[2], state.velocity[2]]) vector(v, r.slice(9,12), 1e-8);
}
const table = [[295,5],[301,40],[320,72]], curved = await scalar();
curved.setConductivityCurve(0, table);
const nonlinear = model({ ...thermal, conductivity: table, specificHeat: [[300,50]] }, positions, [cell],
    { ...options, steps: 5, dt: 0.1, maxIterations: 40, tolerance: 1e-8 });
for (const f of nonlinear.slice(1)) {
    curved.stepImplicit(0.1);
    close(f.temperatures[2], curved.temperature(2), 1e-9);
}
console.log("field-thermal-shared: 12 C++ states and 5 nonlinear cross-interface steps");

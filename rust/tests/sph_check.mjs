// Run from the repository root after building the Wasm module. Replays sph-check.csv (CheckSPHParameters, SetContainerDim,
// the default domain of Initialize and AddBoxSPH of ChFsiFluidSystemSPH.cpp, src/tests/rust/sph-check.sh) through
// checkSphParameters, sphContainerDomain and createSphRun().addBox, as sph_check.rs: texts, counts and domains are equal
// bit for bit, particle positions within 1e-15 m.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { checkSphParameters, createSphRun, sphContainerDomain } from "../web/chrono.mjs";

const TOLERANCE = 1e-15;
const source = await WebAssembly.compile(await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const all = (await readFile(new URL("sph-check.csv", import.meta.url), "utf8")).trimEnd().split("\n")
    .map(l => l.split(",").map(Number));
const rows = tag => all.filter(r => r[0] === tag).map(r => r.slice(1));
const text = codes => new TextDecoder().decode(Uint8Array.from(codes));

const cases = rows(1), errors = rows(2), warnings = rows(3);
// Rows 7: the parameters that were not finite numbers.
for (const [id, column, infinite] of rows(7)) cases.find(r => r[0] === id)[column - 1] = infinite ? Infinity : NaN;
let refused = 0;
const options = r => ({
    problem: ["cfd", "crm"][r[1]], implicit: r[2] === 1, nonNewtonian: r[3] === 1,
    viscosityMethod: ["laminar", "artificialUnilateral", "artificialBilateral"][r[4]], viscosity: r[5], rheology: ["muOfI", "mcc"][r[6]],
    mccM: r[7], mccKappa: r[8], mccLambda: r[9], mccVLambda: r[10], domain: { min: r.slice(11, 14), max: r.slice(14, 17) }, h: r[17],
    spacingRatio: r[18], kernel: ["quadratic", "cubic", "quintic", "wendland"][r[19]], layers: r[20],
    shifting: { method: [null, "ppst", "xsph", "ppstXsph", "diffusion", "diffusionXsph"][r[21]], xsph: r[22], push: r[23], pull: r[24] } });
for (const r of cases) {
    const error = errors.find(e => e[0] === r[0]);
    // Values that are not finite do not reach the module.
    if (!r.every(Number.isFinite)) {
        await assert.rejects(checkSphParameters(source, options(r)), RangeError);
        refused++;
    } else if (error) await assert.rejects(checkSphParameters(source, options(r)), e => e.message === text(error.slice(1)), `case ${r[0]}`);
    else {
        const expected = warnings.filter(w => w[0] === r[0]).map(w => text(w.slice(1)));
        assert.deepEqual(await checkSphParameters(source, options(r)), expected, `case ${r[0]}`);
    }
}
assert.deepEqual([cases.length, refused], [99, 4]);
// The defaults are those of InitParams.
assert.deepEqual(await checkSphParameters(source), await checkSphParameters(source, options(cases[0])));
for (const bad of [{ problem: "gas" }, { implicit: 1 }, { layers: 2.5 }, { layers: -1 }, { h: NaN }, { kernel: "gauss" }, { shifting: { method: "none" } }])
    await assert.rejects(checkSphParameters(source, bad), RangeError);

for (const r of rows(4))
    assert.deepEqual(await sphContainerDomain(source, r.slice(0, 3), r[3]), { min: r.slice(4, 7), max: r.slice(7, 10) });
for (const [size, h] of [[[-1, 2, 3], 0.1], [[1, NaN, 3], 0.1], [[1, 2, 1e308], 0.1], [[1, 2, 3], 0], [[1, 2, 3], -1], [[1, 2, 3], NaN]])
    await assert.rejects(sphContainerDomain(source, size, h), RangeError);

// AddBoxSPH next to a small tank: the points follow its particles, before its walls.
const tank = (spacing, more = {}) => createSphRun(source, { spacing, soundSpeed: 30, viscosityMethod: "artificialUnilateral",
    box: { size: [spacing, spacing, spacing], pos: [-3, -3, -3], sides: 1 }, domain: { min: [-5, -5, -5], max: [5, 5, 5] }, ...more });
let largest = 0;
const points = rows(6);
for (const r of rows(5)) {
    const run = await tank(r[1]), before = run.state();
    assert.equal(run.addBox({ center: r.slice(2, 5), halfDim: r.slice(5, 8), zeroHeight: 3.5, velocity: [0.1, 0.2, -0.3] }), r[8]);
    const after = run.state(), expected = points.filter(p => p[0] === r[0]);
    assert.equal(run.markers, before.markers.length + r[8]);
    assert.deepEqual([after.fluid, after.wall], [before.fluid + r[8], before.wall]);
    expected.forEach((p, i) => {
        const m = after.markers[before.fluid + i], e = Math.hypot(...m.position.map((x, k) => x - p[1 + k]));
        assert.ok(e <= TOLERANCE, `box ${r[0]} point ${i}: ${m.position}`);
        largest = Math.max(largest, e);
        // DepthPressurePropertiesCallback with the density, gravity and sound speed of the system.
        const pressure = 1000 * 9.81 * (3.5 - m.position[2]);
        assert.ok(Math.abs(m.pressure - pressure) <= 1e-11 * pressure && Math.abs(m.rho - 1000 - pressure / 900) <= 1e-10);
        assert.deepEqual(m.velocity, [0.1, 0.2, -0.3]);
    });
    assert.deepEqual(after.markers.slice(0, before.fluid), before.markers.slice(0, before.fluid));
    assert.deepEqual(after.markers.slice(before.fluid + r[8]), before.markers.slice(before.fluid));
}
{
    const run = await tank(0.05, { problem: "crm", granular: { rheology: "mcc" } });
    assert.match(run.checkParameters()[0], /^Viscosity type ARTIFICIAL_UNILATERAL/);
    const before = JSON.stringify(run.state()), box = { center: [0, 0, 0], halfDim: [0.05, 0.05, 0.05] };
    for (const bad of [{ center: [NaN, 0, 0] }, { halfDim: [0.1, -0.1, 0.1] }, { halfDim: [1e3, 1e3, 1e3] }, { halfDim: [1e300, 1, 1] }, { zeroHeight: NaN }])
        assert.throws(() => run.addBox({ ...box, ...bad }), RangeError);
    assert.equal(JSON.stringify(run.state()), before);
    assert.equal(run.addBox(box), 27);
    run.step(1e-5);
    const stepped = JSON.stringify(run.state());
    assert.throws(() => run.addBox(box), RangeError);
    assert.equal(JSON.stringify(run.state()), stepped);
}
await assert.rejects(tank(0.05, { problem: "crm", viscosityMethod: "laminar" }), RangeError);
console.log(`${all.length} rows, largest position error ${largest} m`);

// ChVehicleCosimTerrainNodeGranularDEM through Wasm (createGranularDemTerrain) against the
// host reference of vehicle_cosim_granular_dem.rs (src/tests/rust/vehicle-cosim-granular-dem.sh),
// with the same tolerances, then the limits and rejections of the exports.
// Usage: node rust/tests/vehicle_cosim_granular_dem.mjs WASM
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import { createGranularDemTerrain } from "../web/chrono.mjs";

const wasm = readFileSync(process.argv[2]);
const table = readFileSync(new URL("vehicle-cosim-granular-dem.csv", import.meta.url), "utf8").trim().split("\n");
// Declared before comparing; see vehicle_cosim_granular_dem.rs.
const POSITION = 0, DENSITY = 1e-15;
const MIB = 1 << 20;
// The contact material of data/vehicle/cosim/tire/RigidTire_mesh_coarse.json.
const TIRE = { friction: 0.9, restitution: 0.1, youngModulus: 2e7, poissonRatio: 0.3, kn: 2e5, gn: 40, kt: 2e5, gt: 20 };

const rows = (kind, c) => table.filter(l => l.startsWith(kind)).map(l => l.split(",").slice(1).map(Number)).filter(r => r[0] === c);
const spec = c => Buffer.from(table.find(l => l.startsWith(`J,${c},`)).split(",")[2], "hex").toString("utf8");

let worst = 0;
for (let c = 0; c < 5; c++) {
    const s = rows("S,", c)[0];
    const bed = await createGranularDemTerrain(wasm, spec(c), { compiledQuirks: true });
    const m = bed.summary();
    assert.equal(m.frictionMode, s[1], `case ${c}: friction mode`);
    assert.equal(m.particles, s[2], `case ${c}: count`);
    assert.deepEqual(m.lengths, [s[4], s[5], s[3]], `case ${c}: lengths`);
    assert.deepEqual(m.coefficients, s.slice(9, 14), `case ${c}: grain coefficients`);
    assert.deepEqual([...bed.meshCoefficients(TIRE)], s.slice(14, 19), `case ${c}: mesh coefficients`);
    for (const p of rows("P,", c)) {
        const q = bed.particle(p[1]).position;
        for (let k = 0; k < 3; k++) {
            worst = Math.max(worst, Math.abs(q[k] - p[2 + k]));
            assert.ok(Math.abs(q[k] - p[2 + k]) <= POSITION, `case ${c} particle ${p[1]}`);
        }
    }
    assert.ok(Math.abs(m.initHeight - s[6]) <= POSITION, `case ${c}: height`);
    assert.ok(Math.abs(m.depth - s[7]) <= POSITION, `case ${c}: depth`);
    assert.ok(Math.abs(m.packingDensity - s[8]) / s[8] <= DENSITY, `case ${c}: packing density`);
}

// Rejections keep the previous bed of the instance.
const bed = await createGranularDemTerrain(wasm, spec(1), { stepSize: 2e-4, settlingTime: 2e-4 });
assert.equal(bed.settle(), 1);
const before = JSON.stringify([bed.summary(), bed.particle(0)]);
for (const [text, options] of [
    [spec(1).replace('"Length": 0.36, "Width": 0.16', '"Length": 40, "Width": 4'), {}],
    [spec(1), { stepSize: 0 }],
    [spec(1), { settlingTime: NaN }],
    [spec(1) + " ".repeat(65536), {}],
    [spec(1).replace("GRANULAR_DEM", "GRANULAR_OMP"), {}],
    [spec(1).replace('"Radius": 0.02', '"Radius": -0.02'), {}],
    [spec(1).replace('"Kn": 1e6', '"Kn": 0'), {}],
    ["not json", {}],
]) {
    assert.equal(bed.reopen(text, options), false);
    assert.equal(JSON.stringify([bed.summary(), bed.particle(0)]), before);
}
assert.throws(() => bed.particle(bed.summary().particles));
assert.throws(() => bed.advance(NaN));
assert.throws(() => bed.advance(-1));
assert.throws(() => bed.meshCoefficients({ ...TIRE, friction: -1 }));
assert.throws(() => bed.meshCoefficients({ ...TIRE, youngModulus: -1 }));
// A string is not converted to a number.
assert.throws(() => bed.meshCoefficients({ ...TIRE, kn: "2e5" }));
assert.equal(JSON.stringify([bed.summary(), bed.particle(0)]), before);
await assert.rejects(createGranularDemTerrain(wasm, spec(1), { stepSize: 0 }));

// The checkpoint text: the count, then index, position, velocity and angular velocity, a space after each value. A bed
// built from it holds the same state; a bad one is refused with the bed kept.
{
    const text = bed.checkpoint(), lines = text.split("\n");
    assert.equal(lines[0], `${bed.summary().particles} `);
    assert.equal(lines.length, bed.summary().particles + 2);
    assert.ok(lines.slice(1, -1).every((l, i) => l.startsWith(`${i} `) && l.endsWith(" ") && l.split(" ").length === 11));
    const again = await createGranularDemTerrain(wasm, spec(1), { stepSize: 2e-4, checkpoint: text });
    assert.equal(again.checkpoint(), text);
    for (const checkpoint of ["", "x", text.slice(0, -30), text.replace("\n1 ", "\n2 "), "16001 \n"]) {
        assert.equal(again.reopen(spec(1), { checkpoint }), false);
    }
    assert.equal(again.checkpoint(), text);
}

// The largest bed: one layer of 200 x 80 grid points of 1 cm radius (16,000 particles,
// checked on an upper estimate before sampling), built, settled and stepped within 96 MiB;
// a slightly wider bed (16,200 particles) is refused.
const sized = w => spec(1).replace('"Length": 0.36, "Width": 0.16', `"Length": 4, "Width": ${w}`)
    .replace('"Radius": 0.02', '"Radius": 0.01').replace('"Initial height": 0.1', '"Initial height": 0.03');
const top = await createGranularDemTerrain(wasm, sized(1.6), { stepSize: 2e-4, settlingTime: 2e-4 });
assert.equal(top.summary().particles, 16000);
assert.equal(top.settle(), 1);
top.advance(1e-3);
assert.ok(top.memoryBytes() < 96 * MIB, `${top.memoryBytes()} bytes`);
assert.equal(top.reopen(sized(1.6), { checkpoint: top.checkpoint() }), true);
assert.ok(top.memoryBytes() < 96 * MIB, `${top.memoryBytes()} bytes with a checkpoint`);
assert.equal(top.reopen(sized(1.62)), false);
assert.equal(top.summary().particles, 16000);
console.log(`vehicle_cosim_granular_dem.mjs: five beds within ${worst.toExponential(2)} m; 16000 particles in ${(top.memoryBytes() / MIB).toFixed(0)} MiB`);

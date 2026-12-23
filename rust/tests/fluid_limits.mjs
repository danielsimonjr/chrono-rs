// Size limits of the SPH boundary in a wasm32 instance: one fluid holds at most 2^16 particles, one rigid or flexible
// coupling at most 2^16 boundary markers (bce::MAX_MARKERS) and one neighbor search, of the fluid or of the DEM grains,
// at most 2^21 pairs, so the largest accepted scene steps below 96 MiB. A request above a limit is refused and leaves
// the fluid, the grains, the markers and the clock as they were.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createFlexibleSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const LIMIT = 2 ** 16;
const PAIRS = 2 ** 21;
const MEMORY = 96 * 2 ** 20;
const mib = wasm => (wasm.memory.buffer.byteLength / 2 ** 20).toFixed(1);

// A fixed body, a fluid with support radius 0.04 and `dense` particles on a line 1e-5 apart (all pairs within the
// support), the rest of the particles on a unit grid far from each other and from the markers.
async function scene(dense) {
    const wasm = (await WebAssembly.instantiate(module, {})).exports;
    assert.ok(wasm.reset(0, -9.81, 0));
    const body = wasm.add_body(1, 0, 0, 0, true, 0.1);
    assert.ok(body >= 0);
    assert.ok(wasm.fluid_init(0.02, 0.001, 1000, 10, 0.001, 0, -9.81, 0, 0, 0, 0));
    for (let i = 0; i < LIMIT; i++) {
        const at = i < dense ? [1000 + i * 1e-5, 0, 0] : [i % 256, Math.floor(i / 256), 10];
        assert.equal(wasm.fluid_particle(...at, 0, 0, 0, 1000), i);
    }
    // One layer of a 255 x 257 plate holds 65535 markers; one single marker fills the coupling.
    assert.equal(wasm.attach_shape(body, 0, 254, 256, 0, 1, 1, false, false, 0, 0, 0), LIMIT - 1);
    assert.ok(wasm.attach_marker(body, 0, 0, -20));
    return [wasm, body];
}

function snapshot(wasm, body) {
    return [wasm.fluid_time(), ...[0, 1, LIMIT - 1].flatMap(i => [0, 1, 2, 3, 4, 5, 6].map(k => wasm.fluid_read(i, k))),
        ...[0, 1, 2, 3, 4, 5].map(k => wasm.fluid_load(body, k))];
}

// The largest accepted scene: every particle and marker, and 2048 particles whose 2096128 pairs fit the search.
const [largest, body] = await scene(2048);
assert.ok(2048 * 2047 / 2 <= PAIRS);
let before = snapshot(largest, body);
assert.equal(largest.fluid_particle(0, 0, 50, 0, 0, 0, 1000), -1, "particle above the limit");
assert.equal(largest.seed_fluid(0, 0, 0, 0, 50, 1, 1, 1, 0.5, 0, 0, 0, 0, 1000), -1, "seed above the limit");
assert.ok(!largest.attach_marker(body, 0, 0, -30), "marker above the limit");
assert.equal(largest.attach_shape(body, 0, 2, 2, 0, 1, 1, false, false, 0, 0, 0), -1, "shape above the limit");
assert.ok(Number.isNaN(largest.fluid_read(LIMIT, 0)));
assert.deepEqual(snapshot(largest, body), before);
assert.ok(largest.coupled_step(1e-6), "largest accepted coupled step");
assert.ok(largest.fluid_time() > 0);
assert.ok(largest.memory.buffer.byteLength < MEMORY, `largest: ${mib(largest)} MiB`);
console.log(`${LIMIT} particles, ${LIMIT} markers, ${2048 * 2047 / 2} pairs: stepped at ${mib(largest)} MiB`);

// One particle more in the dense line: 2098176 pairs. The coupled and the plain step fail and change nothing.
const [above, aboveBody] = await scene(2049);
before = snapshot(above, aboveBody);
assert.ok(!above.coupled_step(1e-6), "coupled step above the pair limit");
assert.ok(!above.fluid_step(1e-6), "fluid step above the pair limit");
assert.deepEqual(snapshot(above, aboveBody), before);
assert.ok(above.memory.buffer.byteLength < MEMORY, `above: ${mib(above)} MiB`);
console.log(`2049 particles within one support radius refused at ${mib(above)} MiB`);

// A seeded cloud that does not fit is refused whole: no particle of it is added.
const seeded = (await WebAssembly.instantiate(module, {})).exports;
assert.ok(seeded.fluid_init(0.02, 0.001, 1000, 10, 0.001, 0, -9.81, 0, 0, 0, 0));
for (let i = 0; i < LIMIT - 4; i++) seeded.fluid_particle(i % 256, Math.floor(i / 256), 10, 0, 0, 0, 1000);
assert.equal(seeded.seed_fluid(0, 0, 0, 0, 50, 1, 1, 1, 0.5, 0, 0, 0, 0, 1000), -1, "seed above the limit");
assert.ok(Number.isNaN(seeded.fluid_read(LIMIT - 4, 0)), "a refused seed added particles");
assert.equal(seeded.seed_fluid(0, 0, 0, 0, 50, 0.5, 0.5, 0.01, 0.5, 0, 0, 0, 0, 1000), 4, "seed that fits");
assert.ok(Number.isFinite(seeded.fluid_read(LIMIT - 1, 0)));

// A wave tank takes its walls from the shared number buffer, under the same marker limit.
const tank = (await WebAssembly.instantiate(module, {})).exports;
assert.ok(tank.fluid_init(0.02, 0.001, 1000, 10, 0.001, 0, -9.81, 0, 0, 0, 0));
assert.equal(tank.fluid_particle(0, 0, 0, 0, 0, 0, 1000), 0);
for (const [count, ok] of [[LIMIT, true], [LIMIT + 1, false]]) {
    const pointer = tank.mesh_values(3 * count) >>> 0;
    const values = new Float64Array(tank.memory.buffer, pointer, 3 * count);
    for (let i = 0; i < count; i++) values.set([i % 256, Math.floor(i / 256), -10], 3 * i);
    assert.equal(tank.fluid_step_piston(1e-6, 0, 0.01, 1, 1) > 0, ok, `${count} piston walls`);
    assert.ok(tank.memory.buffer.byteLength < MEMORY, `tank: ${mib(tank)} MiB`);
}
console.log(`wave tank: ${LIMIT} walls accepted, one more refused, ${mib(tank)} MiB`);

// DEM grains within one diameter: each touches every other one. 13 grains
// step (12 partners each, MAX_SPHERES_TOUCHED_BY_SPHERE of ChDemDefines.h);
// 14 are refused unchanged, where the CUDA kernel aborts. The partner limit
// acts long before the 2048 grains of one neighbor-grid cell.
for (const [count, ok] of [[13, true], [14, false]]) {
    const dem = (await WebAssembly.instantiate(module, {})).exports;
    assert.ok(dem.dem_init(0.01, 0.001, 1e5, 0.1, 0, -9.81, 0, -1, -1, -1, 1, 1, 1));
    for (let i = 0; i < count; i++) assert.ok(dem.dem_add(i * 1e-7, 0, 0, 0, 0, 0));
    const energy = dem.dem_kinetic_energy();
    assert.equal(dem.dem_run(1e-6, 1) > 0, ok, `${count} grains`);
    assert.equal(dem.dem_time() > 0, ok);
    if (!ok) assert.equal(dem.dem_kinetic_energy(), energy);
    assert.ok(dem.memory.buffer.byteLength < MEMORY, `${count} grains: ${mib(dem)} MiB`);
    console.log(`DEM: ${count} grains within one diameter ${ok ? "stepped" : "refused"} at ${mib(dem)} MiB`);
}

// A flexible coupling holds the same number of markers as a rigid one.
const flex = await createFlexibleSystem(module, { h: 0.02, mass: 0.001, restDensity: 1000, soundSpeed: 10, viscosity: 0.001 });
for (const p of [[0, 0, 1], [1, 0, 1], [0, 1, 1]]) flex.addNode(p, true);
flex.addTriangle([0, 1, 2], { density: 60, thickness: 0.1, young: 1000, poisson: 0 });
for (let i = 0; i < LIMIT; i++) flex.attachMarker(0, [1, 0, 0]);
assert.throws(() => flex.attachMarker(0, [1, 0, 0]), RangeError);
flex.addParticle([0, 0, 0]);
flex.step(1e-6);
console.log(`flexible coupling: ${LIMIT} markers accepted, one more refused`);
console.log("fluid_limits.mjs: all checks passed");

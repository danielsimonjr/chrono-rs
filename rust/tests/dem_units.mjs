import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createDem, createDemUnits } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("dem-units.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(","));
// The port rounds as the compiled C++ does, except in the cube root of the
// Hertz length unit, which can differ from the cbrt of a C library in the last
// bit (see dem_units.rs). Cases whose length unit has the bits of the table
// must match exactly. In the other cases floats must agree within a few units
// in the last place (ulp) of their own type; integers and counts are equal.
// The largest differences are 3 ulp of f64 and 2 ulp of f32.
const MAX_ULPS_F64 = 4n, MAX_ULPS_F32 = 3n;
const f64 = new Float64Array(1), i64 = new BigInt64Array(f64.buffer);
const f32 = new Float32Array(1), i32 = new Int32Array(f32.buffer);
function key64(v) { f64[0] = v; return i64[0] < 0n ? -(1n << 63n) - i64[0] : i64[0]; }
function key32(v) { f32[0] = v; return i32[0] < 0 ? BigInt(-(2 ** 31) - i32[0]) : BigInt(i32[0]); }
const distance = (a, b) => (a > b ? a - b : b - a);
function nextUp32(v) { f32[0] = v; i32[0] += f32[0] >= 0 ? 1 : -1; return f32[0]; }
// The kinds of the fields of `units`: 6 f64, then step, radius, 21 floats,
// 13 integers and the inertia over radius.
const fields = [...Array(6).fill("f64"), "f32", "int", ...Array(21).fill("f32"), ...Array(13).fill("int"), "f32"];
let loose = false, looseCases = 0;
const largest = { f64: 0n, f32: 0n };
function check(kind, actual, expected, what) {
    if (kind === "int" || !loose) {
        assert.equal(actual, expected, what);
        return;
    }
    if (kind === "f32") assert.equal(Math.fround(expected), expected, what);
    const ulps = kind === "f64" ? distance(key64(actual), key64(expected)) : distance(key32(actual), key32(expected));
    assert.ok(ulps <= (kind === "f64" ? MAX_ULPS_F64 : MAX_ULPS_F32), `${what}: ${actual} vs ${expected}`);
    if (ulps > largest[kind]) largest[kind] = ulps;
}

function options(c, compiledQuirks) {
    return {
        radius: c[0], density: c[1], size: c.slice(2, 5), origin: c.slice(5, 8), gravity: c.slice(8, 11),
        step: c[11], psi: c.slice(12, 15), minLength: c[15] === 1, materialLaw: c[16] === 1,
        normalStiffness: c.slice(17, 19), tangentialStiffness: c.slice(19, 21),
        normalDamping: c.slice(21, 23), tangentialDamping: c.slice(23, 25),
        sphere: { young: c[25], poisson: c[27], restitution: c[29] },
        wall: { young: c[26], poisson: c[28], restitution: c[30] },
        cohesion: c[31], adhesion: c[32], rolling: c.slice(33, 35),
        mesh: c[35] ? { normalStiffness: c[36], material: { young: c[37], poisson: c[38] } } : null,
        compiledQuirks,
    };
}

let system, cases = 0, points = 0, queries = 0, grains = [];
for (const [kind, ...rest] of rows) {
    const values = rest.map(Number);
    if (kind === "0") {
        system = await createDemUnits(module, options(values.slice(1, 40), true));
        const actual = Object.values(system.units).flat();
        const expected = values.slice(40);
        assert.equal(actual.length, fields.length);
        assert.equal(actual.length, expected.length);
        // The length unit is the third field.
        loose = actual[2] !== expected[2];
        if (loose) looseCases++;
        actual.forEach((a, k) => check(fields[k], a, expected[k], `case ${values[0]}, field ${k}`));
        grains = [];
        cases++;
        continue;
    }
    if (kind === "2") {
        // Counts at or above a threshold, then the largest and smallest Z.
        // The generator puts the thresholds of point k at its Z, the next
        // float above it and its X. The replay takes them from the
        // coordinates of the port, so that a difference of one ulp in a
        // coordinate cannot move a point across its threshold.
        const [tableThreshold, aboveZ, aboveX, high, low] = values.slice(1);
        const row = queries % 15, point = grains[Math.floor(row / 3)];
        const threshold = [point[2], nextUp32(point[2]), point[0]][row % 3];
        check("f32", threshold, tableThreshold, "threshold");
        const count = axis => grains.filter(q => q[axis] >= threshold).length;
        const zs = grains.map(q => q[2]);
        assert.deepEqual([count(2), count(0)], [aboveZ, aboveX], `case ${values[0]}`);
        check("f32", Math.max(...zs), high, "range");
        check("f32", Math.min(...zs), low, "range");
        queries++;
        continue;
    }
    const { subdomain, offset, position, query } = system.local(values.slice(1, 4));
    assert.deepEqual([subdomain, ...offset], values.slice(4, 8), `case ${values[0]}`);
    [...position, query[0], query[2]].forEach((a, k) => check("f32", a, values[8 + k], `case ${values[0]}, point`));
    grains.push(query);
    points++;
}
assert.deepEqual([cases, points, queries], [8, 40, 120]);
console.log(`${looseCases} of ${cases} cases have another length unit; largest differences: ` +
    `${largest.f64} ulp of f64, ${largest.f32} ulp of f32`);

// The same queries on the f64 positions of the solver.
const sim = await createDem(module, { radius: 0.05, mass: 0.1, stiffness: 1e4, damping: 0, gravity: [0, 0, 0],
    min: [-1, -1, -1], max: [1, 1, 1], particles: [-0.5, 0.25, 0.75].map(z => ({ position: [-z, 0, z] })) });
assert.deepEqual(sim.particleRange(2), [-0.5, 0.75]);
assert.deepEqual(sim.particleRange(0), [-0.75, 0.5]);
assert.equal(sim.countAtOrAbove(2, 0.25), 2);
assert.equal(sim.countAtOrAbove(0, -0.75), 3);
assert.throws(() => sim.countAtOrAbove(3, 0), RangeError);
assert.throws(() => sim.countAtOrAbove(2, NaN), RangeError);
assert.throws(() => sim.particleRange(-1), RangeError);
const pair = await createDem(module, { radius: 0.05, mass: 0.1, stiffness: 1e4, damping: 0, gravity: [0, 0, 0],
    min: [-1, -1, -1], max: [1, 1, 1], particles: [0, 0.09, 0.18, 0.5].map(x => ({ position: [x, 0, 0] })) });
assert.equal(pair.contactCount(), 0);
await pair.step(1e-4);
assert.equal(pair.contactCount(), 2);

// The device exports of the WebGPU backend move at most 16 MiB in one call
// (setup contents, a packed batch or a readback). The largest scene that they
// accept, with the integrator that keeps the most per grain, runs within
// 96 MiB of Wasm memory. A larger one is refused before anything is packed,
// and repeated batches do not grow the memory.
{
    const limit = 96 * 2 ** 20;
    // A readback holds 192 bytes per grain without boundaries.
    const largest = Math.floor((16 * 2 ** 20) / 192);
    const scene = async count => {
        const { exports: wasm } = await WebAssembly.instantiate(module);
        assert.ok(wasm.dem_init(0.001, 1e-6, 1e4, 0, 0, 0, -9.81, -1, -1, -1, 1, 1, 1));
        assert.ok(wasm.dem_set_integrator(3));
        for (let k = 0; k < count; k++) {
            const [x, y, z] = [k % 600, Math.floor(k / 600) % 600, Math.floor(k / 360000)];
            assert.ok(wasm.dem_add(-0.9 + 0.003 * x, -0.9 + 0.003 * y, -0.9 + 0.003 * z, 0, 0, 0));
        }
        return wasm;
    };
    const bytes = (wasm, size) => new Uint8Array(wasm.memory.buffer, wasm.checkpoint_buffer() >>> 0, size).slice();
    const batch = wasm => {
        const count = wasm.dem_device_setup();
        assert.ok(count > 0);
        const layout = new Float64Array(wasm.memory.buffer, wasm.output_buffer() >>> 0, count).slice();
        const [state, parameters, readback] = [layout[0], layout[1], layout[10]];
        const packed = wasm.dem_device_begin(1e-5, 1);
        assert.ok(packed > 0);
        const reply = new Uint8Array(readback);
        reply.set(bytes(wasm, packed).subarray(parameters, parameters + state));
        const offset = wasm.input_buffer(readback) >>> 0;
        new Uint8Array(wasm.memory.buffer, offset, readback).set(reply);
        assert.ok(wasm.dem_device_finish() > 0);
    };
    const wasm = await scene(largest);
    batch(wasm);
    const used = wasm.memory.buffer.byteLength;
    assert.ok(used <= limit, `${used} bytes of Wasm memory`);
    batch(wasm);
    batch(wasm);
    assert.equal(wasm.memory.buffer.byteLength, used);
    assert.ok(wasm.dem_add(0.9, 0.9, 0.9, 0, 0, 0));
    assert.ok(wasm.dem_device_setup() < 0);
    assert.ok(wasm.dem_device_begin(1e-5, 1) < 0);
    assert.ok(wasm.memory.buffer.byteLength <= limit);
    console.log(`${largest} grains: ${(used / 2 ** 20).toFixed(1)} MiB of Wasm memory`);
}

// Rejections: zero gravity gives a zero length unit, positions outside the
// big domain have no owner, and malformed options are range errors.
const base = options(rows[0].slice(2, 41).map(Number), false);
await assert.rejects(createDemUnits(module, { ...base, gravity: [0, 0, 0] }), RangeError);
await assert.rejects(createDemUnits(module, { ...base, radius: -1 }), RangeError);
await assert.rejects(createDemUnits(module, { ...base, psi: [0, 16, 1] }), RangeError);
await assert.rejects(createDemUnits(module, { ...base, minLength: 1 }), RangeError);
// A rejected call of the raw export leaves the units of the last accepted
// call in place.
{
    const { exports: wasm } = await WebAssembly.instantiate(module);
    const derive = inputs => {
        const offset = wasm.input_buffer(8 * inputs.length) >>> 0;
        const view = new DataView(wasm.memory.buffer, offset, 8 * inputs.length);
        inputs.forEach((v, k) => view.setFloat64(8 * k, v, true));
        return wasm.dem_units();
    };
    const read = count => Array.from(new Float64Array(wasm.memory.buffer, wasm.output_buffer() >>> 0, count));
    const valid = [...rows[0].slice(2, 41).map(Number), 0];
    assert.equal(derive(valid), 43);
    const units = read(43);
    assert.equal(wasm.dem_units_local(1, 2, 3), 10);
    const local = read(10);
    const zeroGravity = valid.map((v, k) => (k >= 8 && k < 11 ? 0 : v));
    assert.equal(derive(zeroGravity), 0);
    assert.equal(derive(valid.slice(0, 39)), 0);
    assert.equal(wasm.dem_units_local(1, 2, 3), 10);
    assert.deepEqual(read(10), local);
    assert.equal(derive(valid), 43);
    assert.deepEqual(read(43), units);
}
const box = await createDemUnits(module, base);
assert.equal(box.units.subdomainCount, 1920);
assert.throws(() => box.local([0, 0, 26]), RangeError);
assert.throws(() => box.local([0, NaN, 0]), RangeError);

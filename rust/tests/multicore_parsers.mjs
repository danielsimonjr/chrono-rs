// The record parsers of the Chrono::Multicore system exports
// (rust/src/wasm/multicore_system.rs, multicore_contact.rs), called as the
// host calls them: DATA filled through mesh_values, then the export. Each
// case names one code or count a parser accepts or refuses, so that a
// mutation of the parser fails here.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const { exports: wasm } = await WebAssembly.instantiate(module);
function set(values) {
    const offset = wasm.mesh_values(values.length) >>> 0;
    assert.ok(values.length === 0 || offset !== 0);
    new Float64Array(wasm.memory.buffer, offset, values.length).set(values);
}
// A free unit body record of the add_body exports: mass, moments, products,
// position, rotation, velocity, angular velocity, fixed and collide flags.
const body = (fixed = 0, collide = 1) => [1, 1, 1, 1, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, fixed, collide];
// A shape record (type, four sizes: 0.1 on three axes, position, rotation)
// with an NSC material.
const sphere = (code = 0, friction = .5) => [code, .1, .1, .1, 0, 0, 0, 0, 1, 0, 0, 0, friction, 0, 0, 0, 0, 0, 0, 0];
const triangle = [0, 0, 0, 1, 0, 0, 0, 1, 0];
let cases = 0;
// Exports return bool as 0 or 1.
const expect = (ok, got, what) => {
    assert.equal(typeof ok === "boolean" ? Boolean(got) : got, ok, what);
    cases++;
};

// Body flags, shape codes, material values and counts of add_body.
wasm.multicore_nsc_create(false);
for (const [fixed, collide, ok] of [[0, 1, true], [1, 0, true], [2, 1, false], [.5, 1, false], [0, -1, false]]) {
    set([...body(fixed, collide), ...sphere()]);
    expect(ok, wasm.multicore_nsc_add_body(1) >= 0, `flags ${fixed} ${collide}`);
}
for (const [code, ok] of [[0, true], [14, true], [6, true], [7, false], [12, false], [15, false], [-1, false]]) {
    set([...body(), ...sphere(code)]);
    expect(ok, wasm.multicore_nsc_add_body(1) >= 0, `shape ${code}`);
}
for (const friction of [-.1, NaN, 1e39]) {
    set([...body(), ...sphere(0, friction)]);
    expect(false, wasm.multicore_nsc_add_body(1) >= 0, `friction ${friction}`);
}
set([...body(), ...sphere()]);
expect(false, wasm.multicore_nsc_add_body(2) >= 0, "shape count");
expect(false, wasm.multicore_nsc_add_body(0) >= 0, "shape count 0 with a record");
expect(false, wasm.multicore_nsc_add_body(65) >= 0, "65 shapes");

// Mesh bodies, their triangles and families, for both systems.
for (const smc of [false, true]) {
    const name = smc ? "multicore_smc_system" : "multicore_nsc";
    wasm[`${name}_create`](false);
    const material = smc ? [.5, .4, 2e5, .3, 0, 0, 0, 0, 0, 2e5, 2e5, 40, 20] : [.5, 0, 0, 0, 0, 0, 0, 0];
    const record = n => [...body(1, 1), ...material, ...Array(n).fill(triangle).flat()];
    const add = n => wasm[`${name}_add_mesh_body`](n);
    set(record(2));
    expect(-1, add(1), `${name} mesh count below`);
    expect(-1, add(3), `${name} mesh count above`);
    expect(0, add(2), `${name} mesh of 2`);
    set(record(0));
    expect(-1, add(0), `${name} empty mesh`);
    set(record(1));
    expect(-1, add(4097), `${name} 4097 triangles`);
    set([...body(1, 1), ...material.map((v, i) => i === 0 ? -1 : v), ...triangle]);
    expect(-1, add(1), `${name} negative friction`);
    set(record(1));
    expect(1, add(1), `${name} mesh of 1`);
    const move = (index, count, values) => {
        set(values);
        return wasm[`${name}_set_triangles`](index, count);
    };
    expect(true, move(0, 2, [...triangle, ...triangle]), `${name} move`);
    expect(false, move(0, 1, triangle), `${name} move fewer`);
    expect(false, move(0, 1, [...triangle, ...triangle]), `${name} move with a longer record`);
    expect(false, move(1, 2, [...triangle, ...triangle]), `${name} move more`);
    expect(false, move(2, 1, triangle), `${name} move a missing body`);
    expect(false, move(1, 1, Array(9).fill(0)), `${name} move to a point`);
    expect(false, move(1, 1, [NaN, ...triangle.slice(1)]), `${name} move to NaN`);
    expect(false, move(0, 4097, []), `${name} move 4097`);
    const family = (index, bits, mask) => wasm[`${name}_set_family`](index, bits, mask);
    expect(true, family(0, 2, 0x7ffd), `${name} family`);
    expect(true, family(1, 0x7fff, 0x7fff), `${name} family 0x7fff`);
    expect(false, family(0, 0x8000, 0), `${name} family 0x8000`);
    expect(false, family(0, 1, 0x8000), `${name} mask 0x8000`);
    expect(false, family(2, 1, 1), `${name} family of a missing body`);
}

// Particle and fluid records.
wasm.multicore_nsc_create(false);
const settings = (family = 1, mask = 0x7fff) => [.04, 0, 10, 0, 0, 0, 20, 0, family, mask, .037, 0, 0, 0];
const fluid = (pressure = 0, viscous = 0) => [1000, 0, 1e-3, .004, pressure, .01, .008, 4, viscous];
const particle = [0, 0, 0, 0, 0, 0];
for (const [family, mask, ok] of [[1, 0x7fff, true], [0x7fff, 0, true], [0x8000, 0x7fff, false], [1, 0x8000, false], [-1, 0, false], [1.5, 0, false]]) {
    set([...settings(family, mask), ...particle]);
    expect(ok, wasm.multicore_nsc_set_particles(1), `particle family ${family} ${mask}`);
}
set([...settings(), ...particle]);
expect(false, wasm.multicore_nsc_set_particles(2), "particle count");
expect(false, wasm.multicore_nsc_set_particles(4097), "4097 particles");
for (const [pressure, viscous, ok] of [[0, 0, true], [1, 1, true], [2, 0, false], [0, .5, false], [-1, 0, false], [0, 2, false]]) {
    set([...settings(), ...fluid(pressure, viscous), ...particle]);
    expect(ok, wasm.multicore_nsc_set_fluid(1), `fluid flags ${pressure} ${viscous}`);
}
set([...settings(), ...fluid(), ...particle]);
expect(false, wasm.multicore_nsc_set_particles(1), "a fluid record as particles");
expect(false, wasm.multicore_nsc_set_fluid(2), "fluid count");
set([...settings(), ...particle]);
expect(false, wasm.multicore_nsc_set_fluid(1), "a particle record as a fluid");

// The properties code of the SMC kernel exports: bit 0 material properties,
// bit 1 the compiled duration growth; 4 and above are refused.
wasm.multicore_smc_reset(2);
const contact = [0, 1, 0, 1, .3, 0, 0, 1e7, 4e6, 0, 0, 0, .3, 2e5, 2e5, 40, 20, 0, 0, .099, 0, 0, .1, 0, 0, 1, -.001, .05];
const state = [1, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 0, 0, .2, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0];
for (const [code, ok] of [[0, true], [1, true], [2, true], [3, true], [4, false], [7, false]]) {
    set([2, ...state, ...contact]);
    expect(ok, wasm.multicore_smc_forces(1, 0, 2, code, 1, 1e-4, 1e-4, 1e-4, 1e-3) > 0, `properties ${code}`);
}
// The settings record of multicore_nsc_configure: one value at a time past
// its range.
wasm.multicore_nsc_create(false);
const configure = [0, 0, -9.81, 0, 10, 10, 10, 1, 0, 100, 0, .2, .6, 1e-4, 1, 0, 100, 0, 0, 15, .1, 0, 0, 2, .6, 1];
assert.equal(configure.length, 26);
set(configure);
expect(true, wasm.multicore_nsc_configure(), "configure");
const bad = [
    [2, NaN, "gravity"], [3, -1, "envelope"], [4, 0, "bins 0"], [5, 65536, "bins 65536"], [6, 2.5, "bins 2.5"],
    [7, 3, "layout"], [8, 10001, "normal iterations"], [9, -1, "sliding iterations"], [10, 10001, "spinning iterations"],
    [11, -1, "alpha"], [12, NaN, "recovery speed"], [13, -1, "tolerance"], [14, 2, "full inertia"], [15, 15, "solver"],
    [16, 10001, "bilateral iterations"], [17, 2, "cache"], [18, 2, "power"], [19, 10001, "power iterations"],
    [20, Infinity, "power tolerance"], [21, 2, "update rhs"], [22, 2, "compute N"], [23, 3, "narrowphase"],
    [24, -1, "clamp speed"], [25, 2, "clamp"],
];
for (const [i, v, what] of bad) {
    set(configure.map((x, j) => j === i ? v : x));
    expect(false, wasm.multicore_nsc_configure(), `configure ${what}`);
}
for (const [i, v, what] of [[4, 65535, "bins 65535"], [8, 10000, "10000 iterations"], [15, 7, "MINRES"], [15, 14, "PDIP, refused by the step"], [23, 0, "MPR"]]) {
    set(configure.map((x, j) => j === i ? v : x));
    expect(true, wasm.multicore_nsc_configure(), `configure ${what}`);
}
set(configure.slice(1));
expect(false, wasm.multicore_nsc_configure(), "configure of 25 values");

// Bilateral rows, links and prescribed bodies need two bodies.
set([...body(), ...sphere()]);
wasm.multicore_nsc_add_body(1);
set([...body(), ...sphere()]);
wasm.multicore_nsc_add_body(1);
const row = (a = 0, b = 1) => [a, b, 0, 0, 1, 0, 0, 0, 0, 0, -1, 0, 0, 0, 0];
set(row());
expect(true, wasm.multicore_nsc_bilaterals(1), "bilateral row");
expect(false, wasm.multicore_nsc_bilaterals(2), "bilateral count");
set([...row(), ...row()]);
expect(false, wasm.multicore_nsc_bilaterals(16385), "16385 bilateral rows");
for (const [a, b, what] of [[0, 2, "body out of range"], [1, 1, "one body"], [0.5, 1, "fractional body"], [-1, 1, "negative body"]]) {
    set(row(a, b));
    expect(false, wasm.multicore_nsc_bilaterals(1), `bilateral ${what}`);
}
set(row().map((v, i) => i === 14 ? NaN : v));
expect(false, wasm.multicore_nsc_bilaterals(1), "bilateral NaN rhs");
const frames = [0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0];
for (const [kind, b1, b2, values, ok, what] of [
    [0, 0, 1, frames, true, "lock"], [12, 0, 1, frames, true, "revolute-prismatic"], [13, 0, 1, frames, false, "kind 13"],
    [0, 0, 2, frames, false, "missing body"], [0, 0, 0, frames, false, "one body"], [0, 0, 1, frames.slice(1), false, "13 values"],
    [0, 0, 1, frames.map((v, i) => i === 3 ? 2 : v), false, "rotation not unit"],
]) {
    set(values);
    expect(ok, wasm.multicore_nsc_add_link(kind, b1, b2) >= 0, `link ${what}`);
}
const prescribed = [0, 0, 1, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0];
for (const [index, values, ok, what] of [
    [1, prescribed, true, "body"], [2, prescribed, false, "missing body"], [1, prescribed.slice(1), false, "12 values"],
    [1, prescribed.map((v, i) => i === 3 ? 0 : v), false, "zero rotation"], [1, prescribed.map((v, i) => i === 7 ? NaN : v), false, "NaN velocity"],
]) {
    set(values);
    expect(ok, wasm.multicore_nsc_set_body(index), `set_body ${what}`);
}
console.log(`multicore parsers: ${cases} cases`);

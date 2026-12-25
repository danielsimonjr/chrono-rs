import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { collisionSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("collision-system.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));

// The same table as collision_system.rs, replayed operation by operation.
const tol = 1e-12;
const scenes = [];
for (const r of rows) {
    const s = scenes[r[0]] ??= {bodies: [], models: [], rows: []};
    s.rows.push(r);
    if (r[1] === 0) s.bodies.push({position: r.slice(3, 6), rotation: r.slice(6, 10), active: r[10] !== 0, collide: r[11] !== 0});
    else if (r[1] === 1) {
        const shape = {type: r[5], position: r.slice(6, 9), rotation: r.slice(9, 13), params: r.slice(14)};
        assert.equal(shape.params.length, r[13]);
        const last = s.models.at(-1);
        if (last && last.body === r[2]) last.shapes.push(shape);
        else s.models.push({body: r[2], family: r[3], mask: r[4], shapes: [shape]});
    } else if (r[1] === 2) {
        s.algorithm = ["mpr", "prims", "hybrid"][r[2]];
        s.envelope = r[3];
        s.grid = r[4] === 0 ? {bins: r.slice(5, 8)} : r[4] === 1 ? {binSize: r.slice(5, 8)} : {density: r[5]};
        s.activeBox = r[8] ? {min: r.slice(9, 12), max: r.slice(12, 15)} : null;
    } else if (r[1] === 7) (s.rays ??= []).push([r.slice(2, 5), r.slice(5, 8)]);
}
assert.equal(scenes.length, 7);
let worst = 0, contacts = 0, rays = 0;
const near = (got, want, what) => {
    assert.equal(got.length, want.length, what);
    got.forEach((g, i) => {
        const e = Math.abs(g - want[i]);
        assert.ok(e <= tol, `${what}: ${got} vs ${want}`);
        worst = Math.max(worst, e);
    });
};
for (const s of scenes) {
    const out = await collisionSystem(module, s, {compiledQuirks: true});
    const want = s.rows.filter(r => r[1] === 6);
    assert.equal(out.contacts.length, want.length);
    out.contacts.forEach((c, i) => {
        const r = want[i];
        assert.deepEqual([...c.bodies, ...c.shapes], r.slice(2, 6));
        near([...c.normal, ...c.pointA, ...c.pointB, c.depth, c.effectiveRadius], r.slice(6, 17), `contact ${i}`);
    });
    contacts += want.length;
    for (const r of s.rows.filter(r => r[1] === 3)) near([...out.aabbs[r[2]].min, ...out.aabbs[r[2]].max], r.slice(3, 9), "aabb");
    const g = s.rows.find(r => r[1] === 4);
    assert.deepEqual(out.grid.binsPerAxis, g.slice(2, 5));
    near([...out.grid.binSize, ...out.grid.origin, ...out.grid.top], g.slice(5, 14), "grid");
    assert.deepEqual(out.grid.pairs.flat(), g.slice(15));
    assert.deepEqual(out.active.map(Number), s.rows.find(r => r[1] === 5).slice(2));
    s.rows.filter(r => r[1] === 7).forEach((r, i) => {
        const h = out.hits[i];
        assert.equal(h !== null, r[8] !== 0, `ray ${i}`);
        if (h) {
            assert.deepEqual([h.shape, h.body], r.slice(9, 11));
            near([...h.point, ...h.normal, h.fraction, h.distance], r.slice(11, 19), `ray ${i}`);
        }
        rays++;
    });
}
assert.equal(contacts, 311);
assert.equal(rays, 54);
console.log(`collision_system.mjs: ${contacts} contacts, ${rays} rays, largest difference ${worst}`);

// Documented mode: a capsule of height 1 touches the floor with its cap.
{
    const scene = {envelope: 0, bodies: [
        {position: [0, 0, -0.1], rotation: [1, 0, 0, 0], active: false, collide: true},
        {position: [0, 0, 0.59], rotation: [1, 0, 0, 0], active: true, collide: true}],
    models: [{body: 0, shapes: [{type: 2, position: [0, 0, 0], rotation: [1, 0, 0, 0], params: [1, 1, 0.1]}]},
        {body: 1, shapes: [{type: 6, position: [0, 0, 0], rotation: [1, 0, 0, 0], params: [0.1, 1]}]}],
    rays: [[[0, 0, 2], [0, 0, 1]]]};
    const doc = await collisionSystem(module, scene);
    assert.equal(doc.contacts.length, 1);
    assert.ok(Math.abs(doc.contacts[0].depth + 0.01) < 1e-12);
    assert.ok(Math.abs(doc.hits[0].point[2] - 1.19) < 1e-12);
    const compiled = await collisionSystem(module, scene, {compiledQuirks: true});
    assert.equal(compiled.contacts.length, 0);
    assert.equal(compiled.hits[0], null);
}

// Limits: 512 coincident balls give 130816 contacts (at most 2^17), one
// more ball is rejected; memory stays below 96 MiB. Rejections leave the
// buffer unchanged and a later call still works.
const {exports: wasm} = await WebAssembly.instantiate(module);
function balls(n) {
    const values = [2, 0.01, 0, 2, 2, 2, 0, 0, 0, 0, 0, 0, 0, n];
    for (let i = 0; i < n; i++) values.push(0, 0, i * 1e-3, 1, 0, 0, 0, 1, 1);
    values.push(n);
    for (let i = 0; i < n; i++) values.push(i, 1, 0x7fff, 1, 0, 0, 0, 0, 1, 0, 0, 0, 1, 0.5);
    values.push(0);
    return values;
}
function call(values) {
    const offset = wasm.mesh_values(values.length) >>> 0;
    new Float64Array(wasm.memory.buffer, offset, values.length).set(values);
    return wasm.collision_system(false);
}
for (let k = 0; k < 3; k++) {
    const n = call(balls(512));
    assert.ok(n > 15 * 130816, `${n}`);
    assert.equal(new Float64Array(wasm.memory.buffer, wasm.output_buffer() >>> 0, 1)[0], 130816);
    assert.ok(wasm.memory.buffer.byteLength < 96 * 2 ** 20, `${wasm.memory.buffer.byteLength}`);
}
// Nearly the most input values: a lattice of 35^3 balls that touch, 124,950 contacts, again and again. With 48^3 bins
// the result takes more than 58 MiB and is refused.
for (const bins of [8, 48, 8]) {
    const n = 35 ** 3, lattice = [2, 1e-3, 0, bins, bins, bins, 0, 0, 0, 0, 0, 0, 0, n];
    for (let i = 0; i < n; i++) lattice.push(.19 * (i % 35), .19 * (Math.floor(i / 35) % 35), .19 * Math.floor(i / 1225), 1, 0, 0, 0, 1, 1);
    lattice.push(n);
    for (let i = 0; i < n; i++) lattice.push(i, 1, 0x7fff, 1, 0, 0, 0, 0, 1, 0, 0, 0, 1, .1);
    lattice.push(0);
    for (let k = 0; k < 3; k++) {
        const size = call(lattice), out = new Float64Array(wasm.memory.buffer, wasm.output_buffer() >>> 0, lattice.length);
        if (bins === 8) assert.deepEqual([size > 15 * 124950, out[0]], [true, 124950]);
        else assert.ok(size === -1 && out.every((x, i) => x === lattice[i]));
        assert.ok(wasm.memory.buffer.byteLength < 96 * 2 ** 20, `${wasm.memory.buffer.byteLength}`);
    }
}
for (const bad of [
    balls(513),                                    // 131328 contacts
    [...balls(4).slice(0, -1), 1, 0, 0, 0, 0, 0, 0], // a zero-length ray misses, but
    [...balls(4), 1],                              // a trailing value is not
    [...balls(4).map((x, i) => (i === 0 ? 3 : x))], // algorithm 3
    [...balls(4).map((x, i) => (i === 1 ? -1 : x))], // negative envelope
    new Array(2 ** 20 + 1).fill(0),                // too many values
]) {
    const r = call(bad);
    if (bad.length === balls(4).length + 6) {
        assert.ok(r > 0);
        assert.equal(new Float64Array(wasm.memory.buffer, wasm.output_buffer() >>> 0, r)[r - 11], 0);
        continue;
    }
    assert.equal(r, -1);
    assert.deepEqual([...new Float64Array(wasm.memory.buffer, wasm.output_buffer() >>> 0, 3)], bad.slice(0, 3));
}
assert.ok(call(balls(4)) > 0);
// Ray shape tests: rays times shape-bin entries at most 2^28. One ball in each bin of a
// 64 x 64 x 1 grid and rays that miss them all.
function grid(n, rays) {
    const values = [2, 0, 0, 64, 64, 1, 0, 0, 0, 0, 0, 0, 0, n];
    for (let i = 0; i < n; i++) values.push(i % 64, Math.floor(i / 64), 0, 1, 0, 0, 0, 1, 1);
    values.push(n);
    for (let i = 0; i < n; i++) values.push(i, 1, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 1, 0.1);
    values.push(rays);
    for (let i = 0; i < rays; i++) values.push(-1, 0.5, 0.5, 70, 0.5, 0.5);
    return values;
}
assert.equal(call(grid(4097, 65536)), -1);
assert.ok(call(grid(4097, 1000)) > 0);
console.log(`collision_system.mjs: ${wasm.memory.buffer.byteLength} bytes of memory at 2^17 contacts`);
console.log("collision_system.mjs: ok");

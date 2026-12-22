// Run from the repository root after building the Wasm module. Replays sph-bce.csv (the BCE marker
// generators of ChFsiFluidSystemSPH) through the Wasm exports with the tolerance of the native replay:
// marker count and order exact, every value within 1e-11 max(1, |reference|).
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createCoupledSystem, createSph } from "../web/chrono.mjs";
import { replay, rows as parse } from "./common/sph_replay.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
// Keep the instance memory to measure one call at the largest accepted input.
let memory, raw;
const instantiate = WebAssembly.instantiate;
WebAssembly.instantiate = async (...args) => {
    const result = await instantiate(...args);
    raw = result.exports ?? result.instance.exports;
    memory = raw.memory;
    return result;
};
const sph = await createSph(module);
const { close, largest } = replay(1e-11);
const cases = new Map();
const at = id => cases.get(id) ?? cases.set(id, { nodes: [], faces: [], segments: [], triangles: [], points: [] }).get(id);
for (const r of parse(await readFile(new URL("sph-bce.csv", import.meta.url), "utf8"))) {
    const c = at(r[1]);
    switch (r[0]) {
        case 1: case 3: case 8: case 9: c.head = r; break;
        case 4: case 10: c.nodes.push(r.slice(2, 5)); break;
        case 5: c.faces.push(r.slice(2, 5)); break;
        case 11: c.segments.push({ nodes: r.slice(2, 4), owns: r.slice(4, 6).map(Boolean) }); break;
        case 12: c.triangles.push({ nodes: r.slice(2, 5), ownsNode: r.slice(5, 8).map(Boolean), ownsEdge: r.slice(8, 11).map(Boolean) }); break;
        default: c.points.push(r.slice(2));
    }
}
const SHAPES = ["plate", "container", "box", "box", "sphere", "sphere", "cylinder", "cylinder", "cone", "cone", "annulus"];
function shape([, , kind, spacing, layers, ...a]) {
    const exterior = [3, 5, 7, 9].includes(kind);
    const options = { spacing, layers, exterior };
    if (kind <= 3) Object.assign(options, { size: kind === 0 ? [a[0], a[1], 0] : a.slice(0, 3), faces: kind === 1 ? a.slice(3, 6) : [0, 0, 0] });
    else if (kind <= 5) Object.assign(options, { radius: a[0], polar: Boolean(a[1]) });
    else if (kind <= 7) Object.assign(options, { radius: a[0], height: a[1], polar: Boolean(a[2]) });
    else if (kind <= 9) Object.assign(options, { radius: a[0], tipRadius: a[1], height: a[2], polar: Boolean(a[3]) });
    else Object.assign(options, { innerRadius: a[0], radius: a[1], height: a[2], polar: Boolean(a[3]), layers: 1 });
    return sph.bceShape(SHAPES[kind], { ...options, compiledQuirks: true });
}
let counted = 0;
for (const [id, c] of cases) {
    const [tag, , spacing, layers, mode, pattern, center] = c.head;
    let actual;
    if (tag === 1) actual = shape(c.head);
    else if (tag === 3) actual = sph.bceMesh(c.nodes, c.faces, spacing);
    else {
        const flat = m => [...m.position, ...m.coords, m.element];
        const options = { spacing, layers, removeCenter: Boolean(center) };
        actual = (tag === 8
            ? sph.bceCable(c.nodes, c.segments, { ...options, pattern: ["full", "star"][pattern], averageDirections: Boolean(mode) })
            : sph.bceShell(c.nodes, c.triangles, { ...options, pattern: ["centered", "outward", "inward"][pattern] })).map(flat);
    }
    assert.equal(actual.length, c.points.length, `case ${id}: marker count`);
    actual.forEach((a, i) => a.forEach((x, k) => close(x, c.points[i][k], `case ${id} marker ${i} value ${k}`)));
    counted += actual.length;
}
assert.equal(cases.size, 108);

// Rejections leave the last result in place; the largest accepted cloud and one above the limit.
const throws = f => assert.throws(f);
throws(() => sph.bceShape("plate", { size: [0.04, 1, 0], spacing: 0.1 }));
throws(() => sph.bceShape("cone", { radius: 0.4, tipRadius: 0.5, height: 1, spacing: 0.1 }));
throws(() => sph.bceShape("sphere", { radius: 0.5, spacing: 0.1, layers: 65 }));
throws(() => sph.bceShape("cylinder", { radius: 100, height: 1, spacing: 0.001, polar: false }));
// The Cartesian sphere of radius 0.457 keeps its poles by default and drops them as compiled.
const poles = quirks => sph.bceShape("sphere", { radius: 0.457, spacing: 0.1, layers: 2, polar: false, compiledQuirks: quirks })
    .filter(([x, y, z]) => x === 0 && y === 0 && Math.abs(z) > 0.457).length;
assert.deepEqual([poles(false), poles(true)], [2, 0]);
throws(() => sph.bceCable([[0, 0, 0], [0, 0, 0]], [{ nodes: [0, 1], owns: [true, true] }], { spacing: 0.1 }));
throws(() => sph.bceShell([[0, 0, 0], [1, 0, 0]], [{ nodes: [0, 1, 2], ownsNode: [true, true, true], ownsEdge: [true, true, true] }], { spacing: 0.1 }));
// A plate of (2 n + 1)^2 markers: n = 511 gives 1023^2 = 1046529 <= 2^20, n = 512 gives 1025^2 above it.
const big = sph.bceShape("plate", { size: [102.2, 102.2, 0], spacing: 0.1 });
assert.equal(big.length, 1023 * 1023);
throws(() => sph.bceShape("plate", { size: [102.4, 102.4, 0], spacing: 0.1 }));
// Cable markers carry seven values: 2^19 is the limit (one straight segment, 3 x 3 cross section).
const cable = len => sph.bceCable([[0, 0, 0], [len, 0, 0]], [{ nodes: [0, 1], owns: [true, true] }], { spacing: 0.01, layers: 3 });
assert.equal(cable(582.5).length, 9 * 58251);
throws(() => cable(582.6));
// A count of 2^32 - 1 from the caller wraps any unchecked product in 32-bit Wasm; every export refuses it.
const huge = 4294967295;
assert.equal(raw.bce_shape(3, 0.5, 0, 0, 0, 0, 0, 0.1, huge, false, true, false), -1);
assert.equal(raw.bce_mesh(huge, 1, 0.1), -1);
assert.equal(raw.bce_mesh(3, huge, 0.1), -1);
assert.equal(raw.bce_cable(huge, 1, false, 0, false, 0.1, 1), -1);
assert.equal(raw.bce_cable(2, huge, false, 0, false, 0.1, 1), -1);
assert.equal(raw.bce_cable(2, 1, false, 0, false, 0.1, huge), -1);
assert.equal(raw.bce_shell(huge, 1, 0, false, 0.1, 1), -1);
assert.equal(raw.bce_shell(3, huge, 0, false, 0.1, 1), -1);
const bytes = memory.buffer.byteLength;
assert.ok(bytes <= 96 << 20, `${bytes >> 20} MiB`);
console.log(`sph-bce: ${cases.size} cases, ${counted} markers, largest relative error ${largest()}, ${bytes >> 20} MiB`);

// attachShape builds the same clouds as bceShape (without the compiled quirks) for every shape.
const tank = await createCoupledSystem(module, { h: 0.1, mass: 1, restDensity: 1000, soundSpeed: 20, viscosity: 0 });
const body = tank.addBody({ fixed: true });
for (const [shape, options] of [
    ["plate", { size: [0.6, 0.4, 0] }], ["container", { size: [0.6, 0.4, 0.5], faces: [2, -1, 1] }], ["box", { size: [0.6, 0.4, 0.5], exterior: true }],
    ["sphere", { radius: 0.457, polar: false }], ["cylinder", { radius: 0.4, height: 1 }], ["cylinder", { radius: 0.33, height: 0.55, exterior: true, polar: false }],
    ["cone", { radius: 0.5, tipRadius: 0.2, height: 0.8 }], ["cone", { radius: 0.5, height: 0.8, exterior: true, polar: false }],
    ["annulus", { innerRadius: 0.25, radius: 0.42, height: 0.37, polar: false }],
]) {
    const o = { spacing: 0.1, layers: 2, ...options };
    assert.equal(tank.attachShape(body, { shape, ...o }), sph.bceShape(shape, o).length, shape);
}
assert.throws(() => tank.attachShape(body, { shape: "annulus", innerRadius: 0.5, radius: 0.4, height: 1, spacing: 0.1 }));
console.log("sph-bce: attachShape matches bceShape for every shape");

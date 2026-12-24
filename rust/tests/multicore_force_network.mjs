// forceNetwork of createMulticoreSystem and createMulticoreSmcSystem against
// the contacts of the step (the native test is multicore_force_network.rs):
// UpdateNetwork of ChMulticoreVisualizationVSG needs a window in C++.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMulticoreSmcSystem, createMulticoreSystem } from "../web/chrono.mjs";

const wasm = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const TOL = 1e-12;
const near = (a, b, tol = TOL) => a.forEach((v, i) => assert.ok(Math.abs(v - b[i]) <= tol, `${a} vs ${b}`));
// A fixed floor 6 m long and three balls that slide on it, the shape of the
// last one 0.05 m off its center of mass.
const bodies = [
    { fixed: true, shapes: [{ type: "box", size: [3, 2, .1], position: [0, 0, -.1], material: { friction: .25 } }] },
    ...[0, 1, 2].map(x => ({ mass: x + 1, position: [x, 0, .0999], velocity: [0, .5, 0],
        shapes: [{ type: "sphere", size: [.1], position: [x === 2 ? .05 : 0, 0, 0], material: { friction: .25 } }] })),
];
let checked = 0;
for (const create of [createMulticoreSystem, createMulticoreSmcSystem]) {
    const smooth = create === createMulticoreSmcSystem;
    const sim = await create(wasm, smooth ? { bodies, displacement: "multistep" } : { bodies, gravity: [0, 0, -10] });
    assert.deepEqual(sim.forceNetwork(), { segments: [], range: [0, 1], contacts: 0, medianBodySize: sim.forceNetwork().medianBodySize });
    // The second smooth-contact step gives the history a displacement; the
    // NSC step already lifts the balls off the floor.
    if (smooth) sim.step(1e-3);
    const out = sim.step(1e-3);
    const contacts = sim.contacts();
    assert.equal(contacts.length, 3);
    const middle = c => c.pointA.map((v, i) => .5 * (v + c.pointB[i]));
    const forces = contacts.map(c => c.force[0]);
    const net = sim.forceNetwork();
    // The floor is too large to anchor its half.
    near([net.medianBodySize], [.2]);
    assert.deepEqual([net.contacts, net.segments.length], [3, 3]);
    near(net.range, [0, Math.max(...forces)], 1e-9);
    net.segments.forEach((s, i) => {
        near(s.from, middle(contacts[i]));
        near(s.to, out.bodies[i + 1].position);
        near([s.value, s.radius], [forces[i], .02], 1e-9);
        ++checked;
    });
    // Every option reaches the native code.
    const count = options => sim.forceNetwork(options).segments.length;
    assert.equal(count({ sizeFactor: 35, maxHalfLength: 5 }), 6);
    assert.equal(count({ sizeFactor: 35, maxHalfLength: 1.5 }), 5);
    const sorted = [...forces].sort((a, b) => a - b);
    assert.equal(count({ threshold: .5 * (sorted[1] + sorted[2]) }), 1);
    const mean = forces.reduce((a, b) => a + b) / 3;
    assert.equal(count({ threshold: .5 * (sorted[0] + sorted[1]) / mean, relative: true }), 2);
    assert.equal(count({ slab: { point: [1.5, 0, 0], normal: [10, 0, 0], halfThickness: .6 } }), 2);
    assert.equal(count({ box: [[-1, -1, -1], [.5, 1, 1]] }), 1);
    assert.deepEqual(sim.forceNetwork({ range: [1, 5] }).range, [1, 5]);
    assert.ok(sim.forceNetwork({ radius: .007 }).segments.every(s => s.radius === .007));
    const scaled = sim.forceNetwork({ radius: { radius: [.01, .03], force: [sorted[0], sorted[2]] } }).segments.map(s => s.radius);
    assert.ok(Math.min(...scaled) < .01 + 1e-9 && Math.max(...scaled) > .03 - 1e-9);
    const ratio = sim.forceNetwork({ coloring: "coulombRatio" });
    assert.deepEqual(ratio.range, [0, 1]);
    ratio.segments.forEach((s, i) => near([s.value], [Math.hypot(...contacts[i].force.slice(1)) / (.25 * forces[i])], 1e-6));
    const moved = sim.forceNetwork({ coloring: "tangentialDisplacement" }).segments.map(s => s.value);
    assert.ok(moved.every(v => smooth ? v > 0 : v === 0));
    const shape = sim.forceNetwork({ anchor: "shape" }).segments[2];
    assert.ok(Math.abs(shape.to[0] - 2.05) < 1e-3 && Math.abs(net.segments[2].to[0] - 2) < 1e-3);
    for (const bad of [{ coloring: "force" }, { anchor: "corner" }, { relative: 1 }, { threshold: NaN }, { range: [0] }, { sizeFactor: -1 },
        { radius: { radius: [1, 2], force: [0, Infinity] } }, { slab: { point: [0, 0, 0], normal: [0, 0, 0], halfThickness: 1 } },
        { box: [[0, 0, 0], [NaN, 1, 1]] }]) {
        assert.throws(() => sim.forceNetwork(bad), RangeError, JSON.stringify(bad));
    }
}
const { exports: raw } = await WebAssembly.instantiate(wasm);
for (const smooth of [0, 1]) assert.equal(raw.multicore_system_force_network(smooth), -1);
console.log(`multicore force network: ${checked} half-segments`);

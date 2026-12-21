import assert from "node:assert/strict";
import {readFile} from "node:fs/promises";
import {createEulerBeam, createGenericEulerBeam} from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = [];
for (const file of ["euler-beam.csv", "euler-beam-offset.csv"]) {
    const data = await readFile(new URL(file, import.meta.url), "utf8");
    rows.push(...data.trim().split("\n").map(line => line.split(",").map(Number)));
}
const base = {
    start: [0, 0, 0], end: [.75, 0, 0], up: [0, 1, 0], elements: 3, fixed: [0],
    young: 2e7, shear: 8e6, density: 1000,
};
const circle = {...base, diameter: .035, beta: 0};
const rect = {...base, end: [.5, .25, -.25], up: [0, 0, 1],
    widthY: .04, widthZ: .025, alpha: .5, beta: .004};
const offsets = {rotation: .37, centroid: [.004, -.007], shearCenter: [-.01, .003]};
const generic = {
    start: rect.start, end: rect.end, up: rect.up, elements: 3, fixed: [0],
    ...offsets, ea: 18000, gj: 1.2, eiy: 1.35, eiz: 2.5,
    massPerLength: 1.125, polarInertiaPerLength: .00025, massCenter: [.007, -.004],
    alpha: .5, beta: .004,
};
for (const [trial, setup] of [circle, rect, {...rect, ...offsets}, generic].entries()) {
    const build = trial === 3 ? createGenericEulerBeam : createEulerBeam;
    const beam = await build(source, setup);
    const peak = Array(8).fill(0);
    for (let step = 0; step <= 96; ++step) {
        const tip = step <= 48
            ? {force: [1, 2, -1], torque: [.2, -.05, .125]}
            : {force: [-2, -1, .25], torque: [-.125, .25, 0]};
        const state = step ? beam.step(1/512, undefined, [{}, {}, {}, tip]) : beam.state();
        if (step !== 1 && step !== 49 && step % 8) continue;
        const row = rows.shift();
        assert.deepEqual(row.slice(0, 3), [trial, step, state.time]);
        let i = 3;
        function check(field, vector) {
            for (const x of vector) peak[field] = Math.max(peak[field], Math.abs(x - row[i++]));
        }
        for (const node of state.nodes) {
            check(0, node.position);
            check(1, node.rotation);
            check(2, node.velocity);
            check(3, node.spin);
        }
        for (const ends of state.internalForces) {
            for (const load of ends) {
                check(4, load.force);
                check(5, load.torque);
            }
        }
        if (trial >= 2) {
            const reaction = state.nodes[0].reaction;
            check(6, reaction.force);
            check(7, reaction.torque);
        }
        assert.equal(i, row.length);
    }
    const limits = [1e-13, 1e-13, 2e-12, 1e-11, 3e-10, 1e-12, 3e-10, 1e-11];
    assert.ok(peak.every((x, i) => x < limits[i]), "peak errors " + peak);
    const last = beam.state();
    for (const load of [{force: [1, 2]}, {torque: [Infinity, 0, 0]}, {torque: [Number.MAX_VALUE, 0, 0]}, {moment: [1, 0, 0]}]) {
        assert.throws(() => beam.step(1/512, undefined, [{}, {}, {}, load]), RangeError);
    }
    assert.throws(() => beam.step(0), RangeError);
    assert.throws(() => beam.step(1/512, undefined, [{}]), RangeError);
    assert.deepEqual(beam.state(), last);
    assert.ok(beam.step(1/512).time > last.time);
}
assert.equal(rows.length, 0);

for (const bad of [
    {fixed: [0, 0]}, {fixed: [4]}, {fixed: [-1]}, {fixed: [.5]}, {fixed: ["0"]},
    {up: [1, 0, 0]}, {end: [0, 0, 0]}, {start: [0, NaN, 0]},
    {elements: 1.5}, {elements: 0}, {elements: 512},
    {alpha: -1}, {beta: -1}, {shear: 0}, {density: Infinity}, {young: 0},
    {diameter: undefined}, {diameter: -1}, {widthY: .1}, {widthZ: .1},
]) {
    await assert.rejects(createEulerBeam(source, {...circle, ...bad}), RangeError);
}

// Clamp reactions include the eliminated rows of the implicit equations.
const fixed = await createEulerBeam(source, {...circle, elements: 1, fixed: [0, 1]});
const load = {force: [1, 2, 3], torque: [4, 5, 6]};
const step = fixed.step(1/512, [0, 0, 0], [load, {}]);
assert.deepEqual(step.nodes[0].reaction, {force: [-1, -2, -3], torque: [-4, -5, -6]});

for (const bad of [
    {centroid: [0]}, {shearCenter: [1, 0, 0]}, {rotation: NaN}, {massCenter: [1, 0]},
]) {
    await assert.rejects(createEulerBeam(source, {...rect, ...bad}), RangeError);
}
for (const bad of [
    {massCenter: [1, NaN]}, {polarInertiaPerLength: 0}, {massPerLength: -1},
    {ea: 0}, {eiy: undefined}, {gj: -1}, {eiz: Infinity}, {density: 1000},
]) {
    await assert.rejects(createGenericEulerBeam(source, {...generic, ...bad}), RangeError);
}

// With both ends clamped, each reaction cancels half the applied gravity
// and the torque about the nodal line through the displaced mass center.
const offset = await createGenericEulerBeam(source, {...generic, end: [1, 0, 0],
    up: [0, 1, 0], elements: 1, fixed: [0, 1]});
for (const n of offset.step(1/512, [1, 2, -8]).nodes) {
    const half = generic.massPerLength / 2;
    const expected = [-1, -2, 8, .048, .004, .007];
    [...n.reaction.force, ...n.reaction.torque].forEach((x, i) =>
        assert.ok(Math.abs(x - half * expected[i]) < 1e-12));
}

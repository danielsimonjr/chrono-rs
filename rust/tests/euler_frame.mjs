import assert from "node:assert/strict";
import {readFile} from "node:fs/promises";
import {createEulerFrame} from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("euler-frame.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const nodes = [
    {position: [0, 0, 0]},
    {position: [.375, 0, .0625], rotation: [.8, 0, .6, 0]},
    {position: [.5, .25, -.25], rotation: [.8, .6, 0, 0]},
    {position: [.25, -.25, -.125], rotation: [.8, 0, 0, -.6]},
];
const solid = {density: 1000, young: 2e7, shear: 8e6};
const offsets = {rotation: .37, centroid: [.004, -.007], shearCenter: [-.01, .003]};
const round = {...solid, diameter: .035, alpha: .125, beta: .002};
const rect = {...solid, ...offsets, widthY: .04, widthZ: .025, alpha: .5, beta: .004};
const direct = {...offsets, ea: 18000, gj: 1.2, eiy: 1.35, eiz: 2.5,
    massPerLength: 1.125, polarInertiaPerLength: .00025, massCenter: [.007, -.004],
    alpha: .25, beta: .003};
const members = [
    {nodes: [0, 1], up: [0, 1, 0], section: round},
    {nodes: [1, 2], up: [0, 0, 1], section: rect},
    {nodes: [3, 1], up: [1, 0, 0], section: direct},
    {nodes: [2, 3], up: [0, 0, 1], section: round},
];

for (const trial of [0, 1]) {
    // First a cantilever with a branch, then close the loop and clamp node 3.
    const frame = await createEulerFrame(source, {
        nodes, members: members.slice(0, 3 + trial), fixed: trial ? [0, 3] : [0],
    });
    const peak = Array(6).fill(0);
    for (let step = 0; step <= 64; ++step) {
        const force = step <= 32 ? [1, 2, -1] : [-2, -1, .25];
        const torque = step <= 32 ? [.2, -.05, .125] : [-.125, .25, 0];
        const state = step ? frame.step(1/512, undefined, [{}, {torque}, {force}, {}]) : frame.state();
        if (step !== 1 && step !== 33 && step % 8) continue;
        const row = rows.shift();
        assert.deepEqual(row.slice(0, 3), [trial, step, state.time]);
        let i = 3;
        function check(field, vector) {
            for (const x of vector) peak[field] = Math.max(peak[field], Math.abs(x - row[i++]));
        }
        for (const node of state.nodes) {
            check(0, node.position);
            check(0, node.rotation);
            check(1, node.velocity);
            check(1, node.spin);
            check(2, node.reaction.force);
            check(3, node.reaction.torque);
        }
        for (const [e, pair] of state.internalForces.entries()) {
            const axes = frame.memberFrames(e);
            assert.deepEqual(axes.nodes, members[e].nodes);
            for (const q of [...axes.ends, axes.reference, axes.current]) check(0, q);
            for (const load of pair) {
                check(4, load.force);
                check(5, load.torque);
            }
            const mid = frame.station(e, 0);
            check(0, mid.position);
            check(0, mid.rotation);
        }
        assert.equal(i, row.length);
    }
    const limits = [1e-12, 1e-11, 3e-10, 1e-11, 3e-10, 1e-11];
    assert.ok(peak.every((x, i) => x < limits[i]), "peak errors " + peak);
    const last = frame.state();
    const axes = frame.memberFrames(2);
    assert.throws(() => frame.memberFrames(3 + trial), RangeError);
    assert.throws(() => frame.step(1/512, undefined,
        [{}, {}, {force: [Number.MAX_VALUE, 0, 0]}, {}]), RangeError);
    assert.deepEqual(frame.state(), last);
    assert.deepEqual(frame.memberFrames(2), axes);
}
assert.equal(rows.length, 0);

for (const bad of [
    {nodes: []}, {members: []}, {members: members.slice(0, 2)}, {fixed: [4]}, {fixed: [1, 1]},
    {nodes: Array(513).fill(nodes[0])}, {members: Array(2049).fill(members[0])},
    {extra: true}, {nodes: [nodes[0], {...nodes[1], rotation: [0, 1, 0, 0]}, ...nodes.slice(2)]},
    {nodes: [nodes[0], {...nodes[1], rotation: [2, 0, 0, 0]}, ...nodes.slice(2)]},
]) {
    await assert.rejects(createEulerFrame(source, {nodes, members, ...bad}), RangeError);
}
for (const bad of [
    {nodes: [0, 0]}, {nodes: [0, 4]}, {nodes: [-1, 1]}, {nodes: [0, 1.5]}, {nodes: [0, 1, 2]},
    {up: nodes[1].position}, {up: [1, 0, NaN]}, {section: {...round, density: 0}},
    {section: {...direct, ea: NaN}}, {section: {...rect, extra: false}},
]) {
    const invalid = [{...members[0], ...bad}, ...members.slice(1)];
    await assert.rejects(createEulerFrame(source, {nodes, members: invalid}), RangeError);
}

// The original nodal Y axes are parallel to the chord, but the member
// up vector is not. Setup uses the fallback reference from ChVector3.
const alongY = await createEulerFrame(source, {
    nodes: [nodes[0], {position: [0, 1, 0]}],
    members: [{nodes: [0, 1], up: [0, 0, 1], section: round}],
    fixed: [0],
});
const ref = alongY.memberFrames(0).reference;
assert.ok(Math.abs(ref[1] - Math.SQRT1_2) < 1e-14 && Math.abs(ref[2] - Math.SQRT1_2) < 1e-14);
assert.ok(Math.abs(alongY.station(0, 0).position[1] - .5) < 1e-14);

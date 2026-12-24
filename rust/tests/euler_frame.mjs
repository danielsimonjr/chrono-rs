import assert from "node:assert/strict";
import {readFile} from "node:fs/promises";
import {createEulerFrame} from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = [];
for (const file of ["euler-frame.csv", "euler-support.csv", "euler-hinge.csv", "euler-pivot.csv", "euler-spring.csv", "euler-stiff.csv"]) {
    const text = await readFile(new URL(file, import.meta.url), "utf8");
    rows.push(...text.trim().split("\n").map(line => line.split(",").map(Number)));
}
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

for (const trial of [0, 1, 2, 3, 4, 5, 6]) {
    // First a branched cantilever, then close the loop and clamp node 3.
    // Finally drive the two clamps with linear and rotary speed motors.
    const driven = trial === 2;
    const axis = [-.96, .28, 0]; // global Y in node 3's local coordinates
    let work = 0;
    const released = trial >= 3;
    const offset = trial >= 4;
    const sprung = trial >= 5;
    const stiff = trial === 6;
    const position = offset ? [.34375, .09375, .03125] : undefined;
    const options = released ? {
        nodes: [...nodes, {position: offset ? [.4375, .0625, -.03125] : nodes[1].position, rotation: [.6, 0, .8, 0]}],
        members: [members[0], {...members[1], nodes: [4, 2]}, {...members[2], nodes: [3, 4]}, members[3]],
        fixed: [0], hinges: [{nodes: [1, 4], position, rotation: [.8, .6, 0, 0]}],
    } : {
        nodes, members: members.slice(0, trial ? 4 : 3), fixed: trial ? [0, 3] : [0],
    };
    const frame = await createEulerFrame(source, options);
    const law = stiff ? {stiffness: 64, damping: 1.5, restAngle: 1/128, actuatorTorque: .125} :
        {stiffness: 8, damping: .1875, restAngle: .0625, actuatorTorque: .125};
    if (sprung) {
        assert.equal(frame.hingeSpringStiff(0), false);
        frame.setHingeSpringStiff(0, stiff);
        frame.setHingeSpring(0, law);
        assert.equal(frame.hingeSpringStiff(0), stiff);
    }
    const peak = Array(11).fill(0);
    for (let step = 0; step <= 64; ++step) {
        const force = step <= 32 ? [1, 2, -1] : [-2, -1, .25];
        const torque = step <= 32 ? [.2, -.05, .125] : [-.125, .25, 0];
        const loads = [{}, {torque}, {force}, {}];
        if (released) loads.push({});
        const v = !step ? 0 : step <= 16 ? .125 : step <= 32 ? -.25 : step <= 48 ? 0 : .0625;
        const w = !step ? 0 : step <= 24 ? .5 : step <= 40 ? -.75 : step <= 56 ? .25 : 0;
        const supports = [{node: 0, velocity: [0, 0, v]}, {node: 3, spin: axis.map(x => w*x)}];
        const state = !step ? frame.state() : driven
            ? frame.stepWithSupports(1/512, supports, undefined, loads)
            : frame.step(1/512, undefined, loads);
        if (!driven && !released && step !== 1 && step !== 33 && step % 8) continue;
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
            assert.deepEqual(axes.nodes, options.members[e].nodes);
            for (const q of [...axes.ends, axes.reference, axes.current]) check(0, q);
            for (const load of pair) {
                check(4, load.force);
                check(5, load.torque);
            }
            const mid = frame.station(e, 0);
            check(0, mid.position);
            check(0, mid.rotation);
        }
        if (driven) {
            const reaction = state.nodes[3].reaction.torque;
            const moment = axis.reduce((sum, x, i) => sum + x*reaction[i], 0);
            const power = frame.supportPower(0) + frame.supportPower(3);
            work += power / 512;
            check(6, [v, w, state.nodes[0].reaction.force[2], moment]);
            check(7, [power, work]);
        }
        if (released) {
            const joint = frame.hinge(0);
            check(0, [joint.angle]);
            check(1, [joint.speed]);
            check(8, [joint.acceleration]);
            check(2, joint.force);
            check(3, joint.torque);
            if (offset) {
                for (const end of frame.hingeEnds(0)) {
                    check(0, end.position);
                    check(2, end.force);
                    check(3, end.torque);
                }
            } else {
                assert.ok(state.nodes[1].position.every((x, k) => Math.abs(x - state.nodes[4].position[k]) < 1e-13));
            }
        }
        if (sprung) {
            const spring = frame.hingeSpring(0);
            assert.deepEqual(spring.law, law);
            check(0, [spring.angle, spring.deformation]);
            check(1, [spring.speed]);
            check(3, [spring.torque]);
            check(0, spring.axis);
        }
        if (stiff) {
            const {stiffness, damping} = frame.hingeSpringJacobians(0);
            check(9, stiffness.flat());
            check(10, damping.flat());
        }
        assert.equal(i, row.length);
    }
    const limits = stiff ? [2e-9, 1e-6, 1e-5, 1e-6, 1e-5, 5e-7, 0, 0, 1e-3, 1e-5, 1e-6] :
        [1e-12, 1e-11, 3e-10, 1e-11, 3e-10, 1e-11, 3e-10, 1e-11, 1e-8, 0, 0];
    assert.ok(peak.every((x, i) => x <= limits[i]), "peak errors " + peak);
    const last = frame.state();
    const hinge = released && frame.hinge(0);
    const ends = released && frame.hingeEnds(0);
    const spring = released && frame.hingeSpring(0);
    if (sprung) assert.ok(spring.torque < -.8);
    else if (released) assert.ok(hinge.angle < -.25);
    assert.throws(() => frame.hinge(released ? 1 : 0), RangeError);
    const axes = frame.memberFrames(2);
    assert.throws(() => frame.memberFrames(trial ? 4 : 3), RangeError);
    const overflow = last.nodes.map((_, i) => i === 2 ? {force: [Number.MAX_VALUE, 0, 0]} : {});
    assert.throws(() => frame.step(1/512, undefined, overflow), RangeError);
    if (released) {
        assert.deepEqual(frame.hinge(0), hinge);
        assert.deepEqual(frame.hingeEnds(0), ends);
        assert.deepEqual(frame.hingeSpring(0), spring);
    }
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


// Prescriptions last for one velocity solve. The uncommanded clamp
// brakes at the pose reached after its last successful step.
const driven = await createEulerFrame(source, {nodes, members, fixed: [0, 3]});
const command = {node: 3, velocity: [.25, 0, 0], spin: [0, 1, 0]};
const rest = [0, 0, 0];
const last = driven.stepWithSupports(1/512, [command], rest);
const power = driven.supportPower(3);
assert.notEqual(power, 0);
assert.equal(driven.supportPower(2), 0);
for (const bad of [null, command, [command, command], [null], [{}], [{node: 2}], [{node: 4}],
    [{node: -1}], [{node: 3.5}], [{node: "3"}], [{node: 0, angularVelocity: rest}],
    [{node: 0, velocity: [0, 0]}], [{node: 0, spin: [0, Infinity, 0]}],
    [{node: 3, spin: [0, Number.MAX_VALUE, 0]}]]) {
    assert.throws(() => driven.stepWithSupports(1/512, bad, rest), RangeError);
    assert.equal(driven.supportPower(3), power);
    assert.deepEqual(driven.state(), last);
}
for (const id of [-1, 2**32, 1.5, "0"]) assert.throws(() => driven.supportPower(id), RangeError);
const stopped = driven.step(1/512, rest).nodes[3];
assert.deepEqual(stopped.position, last.nodes[3].position);
assert.deepEqual(stopped.rotation, last.nodes[3].rotation);
assert.deepEqual(stopped.velocity, rest);
assert.deepEqual(stopped.spin, rest);
assert.equal(driven.supportPower(3), 0);
assert.ok(stopped.reaction.force[0] < -1);

// Prescribe both ends. With no free unknowns the two half-kilogram
// nodal masses still produce acceleration and braking reactions.
const both = await createEulerFrame(source, {
    nodes: [nodes[0], {position: [1, 0, 0]}],
    members: [{nodes: [0, 1], up: [0, 1, 0], section: {
        widthY: .25, widthZ: .125, young: 1e5, shear: 4e4, density: 32, beta: 0,
    }}],
    fixed: [0, 1],
});
const commands = [0, 1].map(node => ({node, velocity: [0, 0, 1]}));
for (const [supports, fz] of [[commands, 64], [commands, 0], [[], -64]]) {
    for (const n of both.stepWithSupports(1/128, supports, rest).nodes) {
        assert.ok(Math.abs(n.reaction.force[2] - fz) < 1e-12);
        assert.ok(Math.hypot(...n.reaction.torque) < 1e-12);
    }
}
const before = both.state();
assert.throws(() => both.stepWithSupports(1/128, [{node: 1, velocity: [-128, 0, 0]}], rest), RangeError);
assert.deepEqual(both.state(), before);

// Three unit-mass beams with coincident left ends. Only one of those
// ends is clamped. Its two hinges carry the other two half-masses.
const common = {
    nodes: Array.from({length: 6}, (_, i) => ({position: [i % 2, 0, 0]})),
    members: [0, 2, 4].map(i => ({nodes: [i, i+1], up: [0, 1, 0], section: {
        widthY: .25, widthZ: .125, young: 1e5, shear: 4e4, density: 32, beta: 0,
    }})),
    fixed: [0, 1, 3, 5],
    hinges: [{nodes: [0, 2]}, {nodes: [2, 4]}],
};
const jointed = await createEulerFrame(source, common);
const supports = common.fixed.map(node => ({node, velocity: [0, 0, 1]}));
const moving = jointed.stepWithSupports(1/128, supports, rest);
assert.ok(Math.abs(moving.nodes[0].reaction.force[2] - 192) < 1e-11);
assert.ok(Math.abs(jointed.hinge(0).force[2] - 128) < 1e-11);
assert.ok(Math.abs(jointed.hinge(1).force[2] - 64) < 1e-11);
assert.throws(() => jointed.hinge(2 ** 32), RangeError);
assert.throws(() => jointed.hinge(.5), RangeError);
for (const hinges of [
    null, [null], [{nodes: [0, 2], unknown: true}], [{nodes: [0, 2], rotation: [0,0,0,0]}],
    [{nodes: [0, 2], rotation: [NaN,0,0,0]}], [{nodes: [0, 2], rotation: [1,0,0]}],
    [{nodes: [0, 0]}], [{nodes: [0, 1]}], [{nodes: [0, 6]}], [{nodes: [0, 2.5]}],
    [{nodes: [1, 3]}], [...common.hinges, {nodes: [4, 0]}],
]) {
    await assert.rejects(createEulerFrame(source, {...common, hinges}), RangeError);
}

// Move the last two beams sideways. The force from both left masses
// acts through an offset pivot with a different moment at each origin.
const remote = {nodes: [0, 2], position: [0, .375, 0]};
const pivotModel = {
    ...common,
    nodes: common.nodes.map(({position: [x]}, i) => ({position: [x, i < 2 ? 0 : .25, 0]})),
    hinges: [remote, common.hinges[1]],
};
const pivot = await createEulerFrame(source, pivotModel);
const translated = pivot.stepWithSupports(1/128, supports, rest);
const [a, b] = pivot.hingeEnds(0);
assert.ok(Math.abs(b.force[2] - 128) < 1e-11);
assert.ok(Math.abs(pivot.hinge(0).torque[0] + 16) < 1e-11);
assert.ok(Math.hypot(...b.torque) < 1e-11);
assert.ok(Math.abs(a.torque[0] + 32) < 1e-11);
assert.ok(Math.abs(translated.nodes[0].reaction.torque[0] + a.torque[0]) < 1e-11);
for (const id of [-1, .5, 2, 2**32]) assert.throws(() => pivot.hingeEnds(id), RangeError);
for (const position of [undefined, null, [0, 1], [0, NaN, 0], [0, Number.MAX_VALUE, 0]]) {
    await assert.rejects(createEulerFrame(source, {...pivotModel, hinges: [{...remote, position}]}), RangeError);
}
await assert.rejects(createEulerFrame(source, {...pivotModel, hinges: [
    common.hinges[0], {...common.hinges[1], position: [0, .25, 0]},
]}), RangeError);

// Pure kinematic RSDA reference. Spin the first member about X,
// sampling the spring law between steps with no torque during motion.
const winding = await createEulerFrame(source, {
    nodes: common.nodes.slice(0, 4), members: common.members.slice(0, 2), fixed: [0, 1, 3],
    hinges: [{nodes: [0, 2], rotation: [Math.SQRT1_2, 0, Math.SQRT1_2, 0]}],
});
const input = await readFile(new URL("euler-winding.csv", import.meta.url), "utf8");
const trace = input.trim().split("\n");
assert.equal(trace.length, 120);
const springLaw = {stiffness: 2, damping: .125, restAngle: -.25, actuatorTorque: .5};
for (const [i, line] of trace.entries()) {
    const speed = i < 40 ? 8 : -8;
    winding.stepWithSupports(1/32, [0, 1].map(node => ({node, spin: [speed, 0, 0]})), rest);
    winding.setHingeSpring(0, springLaw);
    const s = winding.hingeSpring(0);
    const expected = line.split(",").map(Number);
    assert.equal(expected.length, 6);
    const actual = [i + 1, speed, s.angle, s.deformation, s.speed, s.torque];
    assert.ok(actual.every((x, j) => Math.abs(x - expected[j]) < 1e-11));
    if (i === 39) {
        assert.ok(Math.abs(s.angle + 10) < 1e-12);
        winding.hingeSpringJacobians(0);
        assert.deepEqual(winding.hingeSpring(0), s);
        for (const bad of [null, [], {stiffness: -1}, {damping: -1}, {stiffness: Number.MAX_VALUE},
            {restAngle: NaN}, {actuatorTorque: Infinity}, {damping: "0"}, {stiff: true}]) {
            assert.throws(() => winding.setHingeSpring(0, bad), RangeError);
            assert.deepEqual(winding.hingeSpring(0), s);
        }
        for (const id of [-1, 1, .5, 2**32]) {
            assert.throws(() => winding.hingeSpring(id), RangeError);
            assert.throws(() => winding.hingeSpringStiff(id), RangeError);
            assert.throws(() => winding.hingeSpringJacobians(id), RangeError);
            assert.throws(() => winding.setHingeSpringStiff(id, true), RangeError);
            assert.throws(() => winding.setHingeSpring(id, {}), RangeError);
        }
    }
    winding.setHingeSpring(0, {});
    assert.ok(winding.hingeSpring(0).torque === 0);
}

// At rest only differential Z spin/rotation generates torque. A new
// prescribed speed affects the other node on this step only in stiff mode.
for (const stiff of [false, true]) {
    const m = await createEulerFrame(source, {
        nodes: common.nodes.slice(0, 4), members: common.members.slice(0, 2),
        fixed: [0, 1, 3], hinges: [{nodes: [0, 2]}],
    });
    m.setHingeSpringStiff(0, true);
    m.setHingeSpringStiff(0, stiff);
    m.setHingeSpring(0, {stiffness: 64, damping: 1.5});
    for (const bad of [0, 1, null, "true"]) {
        assert.throws(() => m.setHingeSpringStiff(0, bad), RangeError);
    }
    assert.equal(m.hingeSpringStiff(0), stiff);
    const j = m.hingeSpringJacobians(0);
    const axis = [0, 0, -1, 0, 0, 1];
    for (const [i, a] of axis.entries()) {
        for (const [k, b] of axis.entries()) {
            assert.ok(Math.abs(j.stiffness[i][k] - 64*a*b) < 1e-10);
            assert.ok(Math.abs(j.damping[i][k] - 1.5*a*b) < 1e-10);
        }
    }
    const state = m.stepWithSupports(1/128, [{node: 0, spin: [0, 0, 1]}], rest);
    const spin = state.nodes[2].spin[2];
    assert.ok(stiff ? spin > 0 && spin < 1 : spin === 0);
}

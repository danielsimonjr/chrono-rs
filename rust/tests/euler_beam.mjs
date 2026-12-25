import assert from "node:assert/strict";
import {readFile} from "node:fs/promises";
import {createEulerBeam, createGenericEulerBeam} from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = [];
for (const file of ["euler-beam.csv", "euler-beam-offset.csv", "euler-beam-rayleigh.csv", "euler-beam-tangent.csv"]) {
    const data = await readFile(new URL(file, import.meta.url), "utf8");
    rows.push(...data.trim().split("\n").map(line => line.split(",").map(Number)));
}
const stations = (await readFile(new URL("euler-beam-sections.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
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
const rayleigh = {...generic, transverseInertiaPerLength: [.0001, .00015, -.00003]};
const defaults = {corotate: true, geometricStiffness: true, symmetricStiffness: false, numericalTangent: false,
    inertiaDamping: true, inertiaStiffness: true, numericalInertia: false};
const cases = [circle, rect, {...rect, ...offsets}, generic, ...Array(5).fill(rayleigh)];
for (const [trial, setup] of cases.entries()) {
    const build = trial >= 3 ? createGenericEulerBeam : createEulerBeam;
    const beam = await build(source, setup);
    if (trial >= 5) {
        for (let i = 0; i < setup.elements; ++i) {
            const mode = trial === 8 ? 5 + i : trial;
            const options = mode === 5 ? {corotate: false} :
                mode === 6 ? {geometricStiffness: false, symmetricStiffness: true} : {numericalTangent: true};
            assert.deepEqual(beam.memberOptions(i), defaults);
            beam.setMemberOptions(i, options);
            assert.deepEqual(beam.memberOptions(i), {...defaults, ...options});
        }
    }
    const peak = Array(9).fill(0);
    for (let step = 0; step <= 96; ++step) {
        const tip = step <= 48
            ? {force: [1, 2, -1], torque: [.2, -.05, .125]}
            : {force: [-2, -1, .25], torque: [-.125, .25, 0]};
        const loads = [{}, {}, {}, tip];
        if (trial >= 4) {
            const point = beam.pointLoad(1, -.375, {force: [-.75, .5, -1.25], torque: [.125, .25, -.0625]});
            const line = beam.distributedLoad(2, {force: [2, -4, .5], torque: [-.25, .375, .125]});
            loads[1] = point[0];
            for (const key of ["force", "torque"]) {
                loads[2][key] = point[1][key].map((x, i) => x + line[0][key][i]);
                loads[3][key] = tip[key].map((x, i) => x + line[1][key][i]);
            }
        }
        const state = step ? beam.step(1/512, undefined, loads) : beam.state();
        if (trial <= 4 && step % 48 === 0) {
            for (let e = 0; e < setup.elements; ++e) {
                for (const eta of [-1, -.375, 0, .65, 1]) {
                    const values = stations.shift();
                    assert.equal(values.length, 23);
                    assert.deepEqual(values.slice(0, 4), [trial, step, e, eta]);
                    const s = beam.station(e, eta);
                    const actual = [...s.displacement, ...s.rotationVector, ...s.position,
                        ...s.rotation, ...s.force, ...s.torque];
                    assert.equal(actual.length, 19);
                    actual.forEach((x, i) => {
                        const tol = i < 13 ? 1e-12 : i < 16 ? 3e-10 : 1e-11;
                        assert.ok(Math.abs(x - values[i + 4]) < tol,
                            `case ${trial} step ${step} element ${e} eta ${eta} field ${i}`);
                    });
                }
            }
        }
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
        if (trial >= 5) {
            const tangent = beam.memberTangent(1, 1/512);
            assert.ok(tangent.length === 12 && tangent.every(r => r.length === 12));
            check(8, tangent.flat());
        }
        assert.equal(i, row.length);
    }
    // The last two cases use forward differences of the internal loads.
    const limits = trial >= 7 ?
        [1e-11, 5e-11, 5e-10, 1e-8, 1e-7, 3e-9, 2e-8, 1e-9, 5e-11] :
        [1e-13, 1e-13, 2e-12, 1e-11, 3e-10, 1e-12, 3e-10, 1e-11, 1e-12];
    assert.ok(peak.every((x, i) => x < limits[i]), "peak errors " + peak);
    const last = beam.state();
    for (const load of [{force: [1, 2]}, {torque: [Infinity, 0, 0]}, {torque: [Number.MAX_VALUE, 0, 0]}, {moment: [1, 0, 0]}]) {
        assert.throws(() => beam.step(1/512, undefined, [{}, {}, {}, load]), RangeError);
    }
    assert.throws(() => beam.step(0), RangeError);
    assert.throws(() => beam.step(1/512, undefined, [{}]), RangeError);
    for (const [e,u] of [[3,0], [2**32,0], [.5,0], [-1,0], [0,Infinity], [0,1.01], [0,"0"]]) {
        assert.throws(() => beam.station(e,u), RangeError);
        assert.throws(() => beam.pointLoad(e,u,{}), RangeError);
    }
    assert.throws(() => beam.distributedLoad(0,{force: [NaN,0,0]}), RangeError);
    assert.throws(() => beam.pointLoad(0,0,{torque: [0,1]}), RangeError);
    assert.deepEqual(beam.state(), last);
    assert.ok(beam.step(1/512).time > last.time);
}
assert.equal(rows.length, 0);
assert.equal(stations.length, 0);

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
    {transverseInertiaPerLength: [.0001, .0001, 0]},
    {transverseInertiaPerLength: [.0001, .00015, -.0002]},
    {transverseInertiaPerLength: [.0001, .00015]},
    {transverseInertiaPerLength: [.0001, .00015, NaN]},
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

// Prescribe a chord parallel to both nodal Y axes. Switching back to
// corotation is invalid until the chord has moved away.
const preview = await createEulerBeam(source, {...circle, end: [1,0,0], elements: 1, fixed: [0,1]});
const dt = 1/128;
const area = Math.PI * circle.diameter**2 / 4;
const h = preview.memberTangent(0, dt);
assert.ok(Math.abs(h[0][0] - area*(500 + dt*dt*circle.young)) < 1e-13);
assert.ok(Math.abs(h[0][6] + area*dt*dt*circle.young) < 1e-13);
preview.setMemberOptions(0, {corotate: false});
const locked = preview.stepWithSupports(dt, [{node: 1, velocity: [-128,128,0]}], [0,0,0]);
const frames = preview.memberFrames(0);
assert.deepEqual(frames.reference, frames.current);
for (const bad of [null, [], 1, {corotate: 1}, {numericalTangent: undefined}, {extra: false}, {}]) {
    assert.throws(() => preview.setMemberOptions(0, bad), RangeError);
}
for (const id of [-1, 1, .5, 2**32]) {
    assert.throws(() => preview.setMemberOptions(id, {}), RangeError);
    assert.throws(() => preview.memberOptions(id), RangeError);
    assert.throws(() => preview.memberTangent(id, dt), RangeError);
}
for (const bad of [NaN, "1", 0, -1, Infinity, Number.MAX_VALUE]) {
    assert.throws(() => preview.memberTangent(0, bad), RangeError);
}
assert.deepEqual(preview.memberOptions(0), {...defaults, corotate: false});
assert.deepEqual(preview.state(), locked);
preview.stepWithSupports(dt, [{node: 1, velocity: [128,-128,0]}], [0,0,0]);
preview.setMemberOptions(0, {});
assert.deepEqual(preview.memberOptions(0), defaults);

const oblique = await createEulerBeam(source, {...rect, elements: 1});
for (let i = 0; i < 8; ++i) oblique.step(1/512);
const original = oblique.memberTangent(0, 1/512);
const symmetric = {geometricStiffness: false, symmetricStiffness: true};
oblique.setMemberOptions(0, symmetric);
const mirrored = oblique.memberTangent(0, 1/512);
assert.notDeepEqual(mirrored, original);
// Inertial terms added after mirroring can affect the two diagonal blocks.
for (let i = 0; i < 6; ++i) {
    for (let j = 6; j < 12; ++j) assert.equal(mirrored[i][j], mirrored[j][i]);
}
oblique.setMemberOptions(0, {...symmetric, numericalTangent: true});
const numerical = oblique.memberTangent(0, 1/512);
assert.notDeepEqual(numerical, mirrored);
oblique.setMemberOptions(0, {numericalTangent: true});
assert.deepEqual(oblique.memberTangent(0, 1/512), numerical);

import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

// The generator of this scene uses no envelope unless a case sets one.
function addSharp(world, spec = {}) {
    const id = world.addBody(spec);
    world.setCollisionEnvelope(id, 0);
    return id;
}

const wasm = new WebAssembly.Module(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("mesh-grazing.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const dt = 1/1024;
const load = [.5, .25, -1.5], arm = [.25, -.125, .125];
const shape = vertices => ({ vertices, triangles: [[0, 1, 2]], sweepRadius: 1/32 });
const plate = { fixed: true, mass: 5, inertia: [1.5, 2, 2.25], inertiaXY: [-.125, .25, .0625],
    mesh: shape([[-2, -2, 0], [2, -2, 0], [0, 2, 0]]) };
const rotor = { mass: 3, inertia: [1.25, 1.5, 2], inertiaXY: [.125, .0625, -.125],
    mesh: shape([[0, 0, -.125], [-.09, .1, .075], [.09, .1, .075]]) };
const add = (a, b) => a.map((x, i) => x+b[i]);
const sub = (a, b) => a.map((x, i) => x-b[i]);
const scale = (a, k) => a.map(x => x*k);
const cross = ([a, b, c], [x, y, z]) => [b*z-c*y, c*x-a*z, a*y-b*x];

function setup(w, reverse, sign, scenario) {
    w.reset([0, 0, 0]);
    w.setMeshContactMode("scalar");
    w.setJointSolver("bb-contact");
    w.setNsc({ friction: .0625, restitution: 0, recovery: 1, maxRecoverySpeed: .02 });
    for (const body of reverse ? [rotor, plate] : [plate, rotor]) addSharp(w, body);
    const halfAngle = -sign * (scenario === 2 ? .8 : .625) * 16 * dt;
    w.setReferenceToWorld(1 - reverse, { position: [0, 0, .1875 - [4e-6, -4e-6, 1.25e-6][scenario]],
        rotation: [Math.cos(halfAngle), 0, Math.sin(halfAngle), 0] });
    w.setAngularVelocity(1 - reverse, [0, 32*sign, 0]);
}
function check(w, tip, r) {
    const { position, orientation, velocity, angularVelocity } = w.referenceFrame(tip);
    const { force, torque } = w.contactLoad(tip);
    const reports = w.contactReports();
    const values = [w.time, reports.length, ...position, ...orientation, ...velocity, ...angularVelocity, ...force, ...torque];
    assert.equal(reports.length, r[7]);
    if (reports.length) {
        const [{ b, depth, normal, pointA, pointB }] = reports;
        values.push(depth, ...(b === tip ? normal : scale(normal, -1)),
            ...(b === tip ? pointA : pointB), ...(b === tip ? pointB : pointA));
    } else values.push(...Array(10).fill(0));
    assert.equal(values.length, 31);
    values.forEach((value, i) => {
        const col = i + 6;
        assert.ok(Math.abs(value - r[col]) < (col >= 21 && col < 27 ? 1e-8 : 1e-11),
            `column ${col}: ${value} vs ${r[col]}`);
    });
}
const ordinary = await createSystem(wasm), grouped = await createSystem(wasm);
let n = 0;
for (const reverse of [0, 1]) for (const sign of [1, -1])
    for (const [scenario, steps] of [[0, 2], [1, 1], [2, 3]]) {
        const tip = 1 - reverse;
        setup(grouped, reverse, sign, scenario);
        const apply = w => w.applyForceAt(tip, load, add(w.state(tip).position, arm));
        apply(grouped);
        if (steps > 1) {
            const saved = grouped.checkpoint();
            assert.throws(() => grouped.stepLoadedMeshGroup(dt, dt, steps - 1), { code: "MESH_STEP_BUDGET" });
            assert.deepEqual(grouped.checkpoint(), saved);
        }
        const result = grouped.stepLoadedMeshGroup(dt, dt, steps);
        assert.equal(result.steps, steps);
        assert.equal(result.impulses.length, +(steps > 1));
        for (const coarse of [1, 0]) {
            setup(ordinary, reverse, sign, scenario);
            for (let k = 1; k <= (coarse ? 1 : steps); ++k) {
                const r = rows[n++], h = r[5];
                assert.equal(r.length, 37);
                assert.deepEqual(r.slice(0, 5), [reverse, sign, scenario, coarse, k]);
                assert.equal(r[7], +(!coarse && steps > 1 && k === steps));
                const before = ordinary.state(tip);
                apply(ordinary);
                ordinary.step(h);
                check(ordinary, tip, r);
                if (r[7]) {
                    const [{ bodies, time, impulse }] = result.impulses;
                    assert.deepEqual(bodies, [0, 1]);
                    assert.equal(time, dt - h);
                    const j = scale(impulse, reverse ? -1 : 1);
                    const change = scale(sub(ordinary.state(tip).velocity, before.velocity), 3);
                    assert.ok(Math.hypot(...sub(change, add(j, scale(load, h)))) < 1e-11);
                    const lever = sub(r.slice(34, 37), before.position);
                    assert.ok(Math.hypot(...sub(cross(lever, j), scale(r.slice(24, 27), h))) < 1e-11);
                }
                if (!coarse && k === steps) check(grouped, tip, r);
            }
            if (!coarse) assert.deepEqual(grouped.checkpoint(), ordinary.checkpoint());
        }
    }
assert.equal(n, 36);
assert.equal(rows.length, n);
setup(ordinary, 0, 1, 0);
ordinary.setCollisionFilter(1, 0, 0);
assert.deepEqual(ordinary.stepLoadedMeshGroup(dt, dt, 1), {steps:1, impulses:[]});

// Starting spin alone predicts a graze. The downward load changes the
// drift enough to keep the tip in contact at the end of the interval.
setup(ordinary, 0, 1, 0);
ordinary.setSpeedLimits(1, { linear: 0, angular: 64 });
ordinary.applyForce(1, [0, 0, -24]);
assert.deepEqual(ordinary.stepLoadedMeshGroup(dt, dt, 1), {steps:1, impulses:[]});
assert.ok(ordinary.state(1).velocity.every(x => x === 0));
assert.equal(ordinary.contacts().length, 1);

ordinary.reset([0, 0, 0]);
ordinary.setMeshContactMode("scalar");
ordinary.setJointSolver("bb-contact");
ordinary.setNsc({});
addSharp(ordinary, plate);
const tiny = addSharp(ordinary, {mass:3, position:[0, 0, 2], inertia:[1, 1, 1],
    mesh:shape([[0, 0, 0], [-1e-7, 0, 0], [0, 1e-7, 0]])});
ordinary.setAngularVelocity(tiny, [0, 0, 1025*2*Math.PI/dt]);
ordinary.applyForceAt(tiny, load, add([0, 0, 2], arm));
const saved = ordinary.checkpoint();
assert.throws(() => ordinary.stepLoadedMeshGroup(dt, dt, 4), RangeError);
assert.deepEqual(ordinary.checkpoint(), saved);
assert.deepEqual(ordinary.stepLoadedMeshGroup(dt, dt/2, 2), {steps:2, impulses:[]});
assert.ok(Math.hypot(...sub(ordinary.state(tiny).velocity, scale(load, dt/3))) < 1e-15);

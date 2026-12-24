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
const rows = (await readFile(new URL("mesh-torque.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 192);
const dt = 1 / 1024;
const shape = vertices => ({ vertices, triangles: [[0,1,2]], sweepRadius: 1/32 });
const plateBody = { mass: 5, inertia: [1.5, 2, 2.25], inertiaXY: [-.125, .25, .0625],
    mesh: shape([[-2,-2,0], [2,-2,0], [0,2,0]]) };
const tipBody = { mass: 3, inertia: [1.25, 1.5, 2], inertiaXY: new Float64Array([.125, .0625, -.125]),
    position: [-.0625, 0, .0625-dt], mesh: shape([[.0625,0,0], [-.2,.2,.25], [.2,.2,.25]]) };

async function setup(reverse) {
    const world = await createSystem(wasm);
    world.setMeshContactMode("scalar");
    world.setJointSolver("bb-contact");
    world.setNsc({ friction: .0625, restitution: 0, recovery: 1, maxRecoverySpeed: .002 });
    for (const lower of [!reverse, reverse]) {
        const id = addSharp(world, lower ? plateBody : tipBody);
        world.setVelocity(id, lower ? [-.05,.1,0] : [.1,.02,-.125]);
        world.setAngularVelocity(id, lower ? [-.125,.25,-.5] : [.5,1,2]);
    }
    return world;
}

for (const reverse of [0, 1]) {
    const tip = 1 - reverse, plate = reverse;
    const world = await setup(reverse);
    const grouped = await setup(reverse);
    function apply(w, row) {
        w.applyForce(tip, [0,0,-row[4]]);
        w.applyForce(plate, [0,0,row[4]]);
        w.applyTorque(tip, row.slice(5,8));
        w.applyTorque(plate, row.slice(8,11));
    }
    for (let k = 0; k < 96; k += 4) {
        const start = reverse * 96 + k;
        apply(grouped, rows[start]);
        if (k === 44) {
            const saved = grouped.checkpoint(), reports = grouped.contactReports();
            assert.throws(() => grouped.stepLoadedMeshGroup(4*dt,dt,3), { code: "MESH_STEP_BUDGET" });
            assert.deepEqual(grouped.checkpoint(), saved);
            assert.deepEqual(grouped.contactReports(), reports);
        }
        const { steps, impulses } = grouped.stepLoadedMeshGroup(4*dt,dt,4);
        assert.equal(steps, 4);
        assert.equal(impulses.length, 4);
        for (const [substep, j] of impulses.entries()) {
            const row = rows[start+substep];
            assert.deepEqual(row.slice(0, 2), [reverse, k+substep+1]);
            assert.equal(row.length, 62);
            apply(world, row);
            world.step(dt);
            const reports = world.contactReports();
            assert.equal(reports.length, 1);
            assert.equal(world.time, row[2]);
            assert.equal(reports.length, row[3]);
            const values = [];
            for (const id of [tip, plate]) {
                const { position, orientation, velocity, angularVelocity } = world.referenceFrame(id);
                const load = world.contactLoadAt(id, position);
                values.push(...position, ...orientation, ...velocity, ...angularVelocity, ...load.force, ...load.torque);
            }
            const [{ a, normal, pointA, pointB, depth, force }] = reports;
            const onTip = v => a === plate ? v : v.map(x => -x);
            values.push(depth, ...onTip(normal), ...(a === plate ? pointA : pointB),
                ...(a === plate ? pointB : pointA), ...onTip(force));
            assert.equal(values.length, 51);
            values.forEach((x, i) => {
                const col = i + 11;
                const tol = (col >= 24 && col < 30) || (col >= 43 && col < 49) || col >= 59 ? 1e-8 : 1e-11;
                assert.ok(Math.abs(x - row[col]) < tol,
                    `order ${reverse} step ${row[1]} column ${col}: ${x} vs ${row[col]}`);
            });
            assert.deepEqual(j.bodies, [0,1]);
            assert.equal(j.time, substep * dt);
            j.impulse.forEach((x, i) => assert.ok(Math.abs(x - row[59+i]*(reverse ? -dt : dt)) < 1e-11));
        }
        assert.deepEqual(grouped.checkpoint(), world.checkpoint());
        if (k === 44) grouped.restore(grouped.checkpoint());
    }
}

const world = await createSystem(wasm);
const before = world.checkpoint();
for (const bad of [{ inertiaXY: [0,0,0] }, { mesh: tipBody.mesh, inertiaXY: [0,0,0] },
    ...[[0,0], [0,0,0,0], [0,NaN,0], [0,0,5], null].map(inertiaXY => ({ ...tipBody, inertiaXY }))]) {
    assert.throws(() => addSharp(world, bad), RangeError);
    assert.deepEqual(world.checkpoint(), before);
}
assert.equal(addSharp(world, tipBody), 0);
assert.equal(addSharp(world, { ...plateBody, fixed: true }), 1);
world.setJointSolver("bb-contact");
world.setMeshContactMode("scalar");
world.setNsc({});
world.setReferenceToWorld(0, { position: [0,0,10] });
world.applyTorque(0, [0,0,600]);
const saved = world.checkpoint();
assert.throws(() => world.stepLoadedMeshGroup(.02,.02,1), { code: "MESH_STEP_BUDGET" });
assert.deepEqual(world.checkpoint(), saved);
const result = world.stepLoadedMeshGroup(.02,.02,128);
assert.ok(result.steps > 1);
assert.deepEqual(result.impulses, []);
assert.ok(world.state(0).angularVelocity[2] > 5);

// A single capped outgoing speed can conceal a large positional correction.
const capped = await setup(1);
capped.setNsc({ friction: 0, restitution: 0, recovery: 1, maxRecoverySpeed: 16 });
capped.setFixed(1, true);
capped.setReferenceToWorld(0, { position: [-.0625, 0, .01] });
capped.setVelocity(0, [0, 0, 0]);
capped.setAngularVelocity(0, [0, 0, 0]);
capped.applyTorque(0, [.001, 0, 0]);
capped.setSpeedLimits(0, { linear: .01, angular: .1 });
const prior = capped.checkpoint();
assert.throws(() => capped.stepLoadedMeshGroup(.01,.01,1), { code: "MESH_STEP_TRAVEL" });
assert.deepEqual(capped.checkpoint(), prior);
assert.ok(capped.stepLoadedMeshGroup(.01,.00025,128).steps >= 40);

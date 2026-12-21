import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const wasm = new WebAssembly.Module(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("mesh-balance.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const dt = 1/1024, gravity = [0, 0, -9.81];
const shapes = [
    { inertia: [1.5,2,2.25], inertiaXY: [-.125,.25,.0625], v: [-.0005,.001,.1], w: [-.00125,.0025,-.005],
        vertices: [[-1,-1,0],[1,-1,0],[0,1,0]] },
    { inertia: [1.5,1.875,2], inertiaXY: [.125,-.0625,.125], v: [.0008,-.0004,0], w: [.00125,-.00125,.005],
        vertices: [[.0625,0,-.125],[-.2,.2,0],[.2,.2,0],[-.5,-.5,.125],[.5,-.5,.125],[0,.5,.125]] },
    { inertia: [1.25,1.5,2], inertiaXY: [.125,.0625,-.125], v: [.001,.0002,-.125], w: [.005,.01,.02],
        vertices: [[-.0625,0,0],[-.2,.2,.25],[.2,.2,.25]] },
];
async function setup(order) {
    const world = await createSystem(wasm, gravity);
    world.setMeshContactMode("scalar");
    world.setJointSolver("bb-contact");
    world.setNsc({ friction: .0625, restitution: 0, recovery: 1, maxRecoverySpeed: .002 });
    for (const i of order) {
        const { inertia, inertiaXY, v, w, vertices } = shapes[i];
        const triangles = i === 1 ? [[0,1,2],[3,4,5]] : [[0,1,2]];
        const id = world.addBody({ mass: 5-i, inertia, inertiaXY, position: [0,0,i*(.1875-dt)],
            mesh: { vertices, triangles, sweepRadius: 1/32 } });
        world.setVelocity(id, v);
        world.setAngularVelocity(id, w);
        world.setContactResistance(id, { rolling: 1/128, spinning: 1/256 });
    }
    return world;
}

const scale = (a, k) => a.map(x => x*k);
const add = (a, b) => a.map((x,i) => x + b[i]);
const sub = (a, b) => a.map((x,i) => x - b[i]);
const cross = ([x,y,z], [a,b,c]) => [y*c-z*b, z*a-x*c, x*b-y*a];
const load = (role, push) => scale([push/8,-push/16,push], 1-role);
function apply(world, order, push) {
    for (const i of [0,2]) {
        const id = order.indexOf(i);
        world.applyForceAt(id, load(i,push), add(world.state(id).position, scale([.125,-.0625,0], 1-i)));
    }
}
function close(actual, expected, tol = 1e-11) {
    assert.equal(actual.length, expected.length);
    actual.forEach((x,i) => assert.ok(Math.abs(x-expected[i]) < tol, `${x} != ${expected[i]}`));
}

assert.equal(rows.length, 96);
const permutations = new Set();
for (let start = 0; start < rows.length; start += 16) {
    // order maps each body ID to its physical role (bottom, middle, top).
    const order = rows[start].slice(0,3);
    assert.deepEqual([...order].sort(), [0,1,2]);
    permutations.add(order.join(""));
    const world = await setup(order);
    const group = await setup(order);
    for (let t = 0; t < 16; t += 4) {
        const push = rows[start+t][4];
        const initial = order.map((_,id) => group.state(id).velocity);
        apply(group, order, push);
        if (t === 4) {
            const before = group.checkpoint(), reports = group.contactReports();
            assert.throws(() => group.stepLoadedMeshGroupWithBalance(4*dt,dt,3), { code: "MESH_STEP_BUDGET" });
            assert.deepEqual(group.checkpoint(), before);
            assert.deepEqual(group.contactReports(), reports);
        }
        const { steps, impulses, bodyImpulses } = group.stepLoadedMeshGroupWithBalance(4*dt,dt,4);
        assert.equal(steps, 4);
        assert.equal(impulses.length, 8);
        assert.equal(bodyImpulses.length, 3);
        const totals = order.map(() => ({ linear: [0,0,0], angular: [0,0,0] }));
        for (let k = 0; k < 4; ++k) {
            const row = rows[start+t+k];
            assert.equal(row.length, 76);
            assert.deepEqual(row.slice(0,5), [...order,t+k+1,push]);
            const centers = order.map((_,id) => world.state(id).position);
            apply(world,order,push);
            world.step(dt);
            const reports = world.contactReports();
            assert.equal(reports.length, 2);
            for (const [id,role] of order.entries()) {
                const { position, orientation, velocity, angularVelocity } = world.referenceFrame(id);
                close([...position,...orientation,...velocity,...angularVelocity], row.slice(5+13*role,18+13*role));
            }
            for (const i of [0,1]) {
                const c = 44 + 16*i;
                const vec = j => row.slice(c+j,c+j+3);
                const lo = order.indexOf(i), hi = order.indexOf(i+1);
                const report = reports.find(r => (r.a === lo && r.b === hi) || (r.a === hi && r.b === lo));
                const sign = report.a === lo ? 1 : -1;
                const [p,q] = sign === 1 ? [report.pointA,report.pointB] : [report.pointB,report.pointA];
                close([report.depth,...scale(report.normal,sign),...p,...q], row.slice(c,c+10));
                close(scale(report.force,sign), vec(10), 1e-8);
                close(scale(report.torque,sign), vec(13), 1e-8);

                const pair = impulses.find(j => j.time === k*dt &&
                    j.bodies[0] === Math.min(lo,hi) && j.bodies[1] === Math.max(lo,hi));
                close(pair.impulse, scale(vec(10), hi > lo ? dt : -dt));
                // Sum each C++ force and its moment at the pre-step COM,
                // using the distinct witness on each side of a contact.
                for (const [id,point,h] of [[lo,vec(4),-dt],[hi,vec(7),dt]]) {
                    const moment = add(cross(sub(point,centers[id]), vec(10)), vec(13));
                    totals[id].linear = add(totals[id].linear,scale(vec(10),h));
                    totals[id].angular = add(totals[id].angular,scale(moment,h));
                }
            }
        }
        close(bodyImpulses.map(j => j.linear).reduce(add), [0,0,0]);
        for (const [id,role] of order.entries()) {
            const mass = 5-role;
            const delta = scale(sub(group.state(id).velocity,initial[id]),mass);
            const external = add(load(role,push),scale(gravity,mass));
            close(bodyImpulses[id].linear, sub(delta,scale(external,4*dt)));
            close(bodyImpulses[id].linear, totals[id].linear);
            close(bodyImpulses[id].angular, totals[id].angular);
            const frame = group.referenceFrame(id);
            close([...frame.position,...frame.orientation,...frame.velocity,...frame.angularVelocity],
                rows[start+t+3].slice(5+13*role,18+13*role));
        }
        if (t === 4) group.restore(group.checkpoint());
    }
}
assert.equal(permutations.size, 6);

// Invalid resistance cannot overwrite valid coefficients or pending forces.
const order = [0,1,2], world = await setup(order);
apply(world, order, 64);
const saved = world.checkpoint();
for (const key of ["rolling","spinning"]) {
    for (const value of [-1, NaN, Infinity, -Infinity, null, "0"]) {
        assert.throws(() => world.setContactResistance(0, { [key]: value }), RangeError);
        assert.deepEqual(world.checkpoint(), saved);
    }
}
const full = world.stepLoadedMeshGroupWithBalance(dt,dt,1);
const after = world.checkpoint();
world.restore(saved);
assert.deepEqual(world.stepLoadedMeshGroup(dt,dt,1), { steps: 1, impulses: full.impulses });
assert.deepEqual(world.checkpoint(), after);

const support = await setup(order);
support.setFixed(0, true);
support.setVelocity(0, [0,0,0]);
support.setAngularVelocity(0, [0,0,0]);
support.setVelocity(1, [0,0,-.1]);
support.setReferenceToWorld(2, { position: [0,0,2] });
const { bodyImpulses: [base,middle,free] } = support.stepLoadedMeshGroupWithBalance(dt,dt,1);
assert.ok(base.linear[2] < 0);
close(base.linear, scale(middle.linear,-1));
close(base.angular, scale(support.contactLoad(0).torque,dt));
assert.ok(Math.hypot(...base.angular) > 0);
assert.deepEqual(free, { linear: [0,0,0], angular: [0,0,0] });

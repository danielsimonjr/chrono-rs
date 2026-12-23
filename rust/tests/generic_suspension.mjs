// Replays generic-suspension.csv through the browser API, as generic_suspension.rs does natively: addSuspension with a
// steering link and the beams of addBalancer, suspensionQuery, suspensionTorques, suspensionInertia, suspensionGetter,
// suspensionAntirollBodies, suspensionShapes and suspensionViolations on the HMMWV and UAZBUS replicas and on
// generic-suspension.json. The tolerances are the same. Usage: node generic_suspension.mjs [chrono_rs.wasm]
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShaftCoupledSystem } from "../web/chrono.mjs";

const here = new URL(".", import.meta.url);
const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? new URL("../../target/wasm32-unknown-unknown/release/chrono_rs.wasm", here)));
const ASSEMBLY = 1e-9, ASSEMBLY_FORCE = 1e-6, POSITION = 3e-7, VELOCITY = 5e-5, FORCE = 0.1, TORQUE = 1.5e-3, INERTIA = 2e-5;
const read = path => readFile(path.includes("/") ? new URL(`../../data/vehicle/${path}`, here) : new URL(path, here), "utf8");
const bushing = `"Pin Direction": [1, 4, 0.5], "Bushing Data": { "Stiffness Linear": 7e6, "Stiffness Rotational": 1e5,
    "Damping Linear": 3e3, "Damping Rotational": 1e2, "DOF": { "Stiffness Linear": 0, "Stiffness Rotational": 500,
    "Damping Linear": 0, "Damping Rotational": 20 } }`;
const pin = '"Pin Direction":  [0, 1, 0]';
const plain = await read("mtv/chassis/MTV_Balancer.json");
assert.ok(plain.includes(pin));
const balancer = plain.replace(pin, bushing);
const cases = await Promise.all([
    ["hmmwv/suspension/HMMWV_DoubleWishboneFront_replica.json", "hmmwv/steering/HMMWV_PitmanArm.json"],
    ["uaz/suspension/UAZBUS_FrontSAELeafspringAxle_replica.json", "uaz/steering/UAZBUS_RotaryArm.json"],
    ["generic-suspension.json", "hmmwv/steering/HMMWV_PitmanArm.json"],
].map(files => Promise.all(files.map(read))));
const table = (await readFile(new URL("generic-suspension.csv", here), "utf8")).trim().split("\n").map(l => l.split(","));

const norm = v => Math.sqrt(v.reduce((sum, x) => sum + x * x, 0));
const gap = (a, b) => norm(a.map((x, k) => x - b[k]));
const qmul = (a, b) => [
    a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3], a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
    a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1], a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0]];
const qaxis = (axis, angle) => [Math.cos(angle / 2), ...axis.map(v => v * Math.sin(angle / 2))];
const turned = (q, v) => qmul(qmul(q, [0, ...v]), [q[0], -q[1], -q[2], -q[3]]).slice(1);
const position = [0.7, -0.4, 0.3];
const rotation = qmul(qmul(qaxis([0, 0, 1], 0.4), qaxis([0, 1, 0], -0.05)), qaxis([1, 0, 0], 0.05));
const location = [1.3, 0, 0.05];
const sideOf = text => (text === "-1" ? 2 : Number(text));

async function stand(i) {
    const system = await createShaftCoupledSystem(module, [0, 0, -9.81]);
    const { world } = system;
    world.setJointSolver("bb");
    const chassis = world.addBody({ mass: 2000, position, fixed: true });
    world.setOrientation(chassis, rotation);
    const [suspension, steering] = cases[i], mount = [1.5, 0.1, 0.1];
    const { link } = i === 1 ? world.addRotaryArm(chassis, steering, mount) : world.addPitmanArm(chassis, steering, mount);
    const subchassis = i === 2 ? system.addBalancer(chassis, balancer, [1.3, 0, 0.4], { compiledQuirks: true }).beams : undefined;
    const part = system.addSuspension(chassis, suspension, location, [4, -6], link, { subchassis });
    return { system, world, part, handle: part.handle, link };
}
function bodyCount(world) {
    let n = 0;
    for (;;) {
        try { world.state(n); } catch (error) { assert.ok(error instanceof RangeError); return n; }
        n++;
    }
}


const worst = {};
const check = (name, error, bound, label) => {
    assert.ok(error <= bound, `${label}: ${name} ${error}`);
    worst[name] = Math.max(worst[name] ?? 0, error);
};
function compareStep(i, step, { system, world, part, handle }) {
    const rows = kind => table.filter(r => r[0] === String(i) && r[1] === kind && r[2] === String(step)).map(r => r.slice(3));
    const [tol, force, torque, velocity] = step === 0 ? [ASSEMBLY, ASSEMBLY_FORCE, ASSEMBLY_FORCE, ASSEMBLY]
        : [POSITION, FORCE, TORQUE, VELOCITY];
    const label = `case ${i} step ${step}`;
    for (const r of rows("2")) {
        const e = r.map(Number), p = system.suspensionInertia(handle, { position, rotation }, location);
        check("center", gap(p.com, e.slice(0, 3)), tol, label);
        p.inertia.flat().forEach((x, k) => check("inertia", Math.abs(x - e[3 + k]), step === 0 ? ASSEMBLY : INERTIA, label));
    }
    for (const side of [0, 1, 2]) {
        const of = kind => rows(kind).filter(r => sideOf(r[1]) === side);
        const springs = system.suspensionQuery(handle, side).tsdas, torsions = system.suspensionTorques(handle, side);
        assert.deepEqual([springs.length, torsions.length], [of("3").length, of("4").length]);
        for (const [name, , f, l, v] of of("3")) {
            const s = springs.find(t => t.name === name);
            check("force", Math.abs(s.force - f), force, label);
            check("length", Math.abs(s.length - l), tol, label);
            check("velocity", Math.abs(s.velocity - v), velocity, label);
        }
        for (const [name, , t, a, v] of of("4")) {
            const s = torsions.find(t => t.name === name);
            check("torque", Math.abs(s.torque - t), torque, label);
            check("angle", Math.abs(s.angle - a), tol, label);
            check("rate", Math.abs(s.velocity - v), velocity, label);
        }
    }
    for (const r of rows("5")) {
        const s = world.state(part.spindles[Number(r[0])]), e = r.slice(1).map(Number);
        check("spindle", gap(s.position, e.slice(0, 3)), tol, label);
        check("spindle", 1 - Math.abs(s.orientation.reduce((sum, x, k) => sum + x * e[3 + k], 0)), tol, label);
        check("velocity", gap(s.velocity, e.slice(7, 10)), velocity, label);
        check("rate", gap(s.angularVelocity, e.slice(10)), velocity, label);
    }
}

let shapes = 0, violations = 0;
for (let i = 0; i < cases.length; i++) {
    const rows = kind => table.filter(r => r[0] === String(i) && r[1] === kind).map(r => r.slice(2));
    const s = await stand(i), { system, world, part, handle } = s;
    const [head] = rows("0"), v = head.slice(3).map(Number);
    assert.deepEqual([part.template, part.steerable, part.independent], [head[0], head[1] === "1", head[2] === "1"]);
    check("mass", Math.abs(system.suspensionInertia(handle, { position, rotation }, location).mass - v[0]), ASSEMBLY, `case ${i}`);
    check("track", Math.abs(part.track - v[1]), ASSEMBLY, `case ${i}`);
    const get = name => system.suspensionGetter(handle, name);
    assert.deepEqual(["getSpindleMass", "getSpindleRadius", "getSpindleWidth", "getAxleInertia", "getCamberAngle", "getToeAngle"].map(get),
        [v[2], v[6], v[7], v[11], v[12], v[13]]);
    assert.deepEqual(get("getSpindleInertia"), v.slice(8, 11));
    // Every body of the assembly by center and mass.
    const bodies = Array.from({ length: bodyCount(world) }, (_, id) => world.state(id).position);
    for (const [name, side, mass, ...e] of rows("1")) {
        const errors = bodies.map(p => gap(p, e.slice(0, 3).map(Number)));
        check("body", Math.min(...errors), ASSEMBLY, `case ${i} ${name} ${side}`);
        assert.ok(Number(mass) > 0);
    }
    const ends = system.suspensionAntirollBodies(handle);
    rows("6").forEach((r, k) => check("antiroll", gap(world.state(ends[k]).position, r.slice(1).map(Number)), ASSEMBLY, `case ${i}`));
    const drawn = system.suspensionShapes(handle, { position, rotation }, location);
    const at = (body, p) => { const b = world.state(body); return turned(b.orientation, p).map((x, k) => x + b.position[k]); };
    const take = (list, error, label) => {
        const errors = list.map(error), best = errors.indexOf(Math.min(...errors));
        check("shape", errors[best], ASSEMBLY, `case ${i} ${label}`);
        list.splice(best, 1);
        shapes++;
    };
    const cylinders = drawn.cylinders.map(c => [...c.ends.map(p => at(c.body, p)), c.radius]);
    for (const e of rows("7").map(r => r.map(Number)))
        take(cylinders, ([p, q, r]) => Math.max(Math.abs(r - e[9]), Math.min(Math.max(gap(p, e.slice(3, 6)), gap(q, e.slice(6, 9))),
            Math.max(gap(q, e.slice(3, 6)), gap(p, e.slice(6, 9))))), "cylinder");
    const spheres = drawn.spheres.map(c => [at(c.body, c.center), c.radius]);
    for (const e of rows("8").map(r => r.map(Number)))
        take(spheres, ([p, r]) => Math.max(gap(p, e.slice(3, 6)), Math.abs(r - e[6])), "sphere");
    const boxes = drawn.boxes.map(b => [at(b.body, b.position), qmul(world.state(b.body).orientation, b.rotation), b.size]);
    for (const e of rows("9").map(r => r.map(Number)))
        take(boxes, ([p, q, size]) => Math.max(gap(p, e.slice(3, 6)), gap(size, e.slice(10)),
            1 - Math.abs(q.reduce((sum, x, k) => sum + x * e[6 + k], 0))), "box");
    const links = drawn.links.map(l => [l.type === "tsda" ? world.springState(l.id).length : null, JSON.stringify(l.coil)]);
    for (const e of rows("10").map(r => r.map(Number))) {
        const length = gap(e.slice(1, 4), e.slice(4, 7));
        const coil = JSON.stringify(e[0] === 1 ? null : { radius: e[7], resolution: e[8], turns: e[9] });
        const k = links.findIndex(([l, c]) => c === coil && (l === null || Math.abs(l - length) <= ASSEMBLY));
        assert.ok(k >= 0, `case ${i}: link shape ${e}`);
        links.splice(k, 1);
        shapes++;
    }
    assert.deepEqual([cylinders, spheres, boxes, links], [[], [], [], []]);
    for (let id = 1; id < bodies.length; id++) {
        const { position: p, orientation: q } = world.state(id);
        world.setVelocity(id, [1, 0, 0]);
        const a = 37 * p[0] + 11 * p[1] + 5 * p[2] + world.linearMomentum(id)[0];
        const w = [Math.cos(a), Math.cos(2 * a + 1), Math.cos(3 * a + 2)].map(x => 1e-2 * x), angle = norm(w);
        world.setReferenceToWorld(id, {
            position: [Math.sin(a), Math.sin(2 * a + 1), Math.sin(3 * a + 2)].map((x, k) => p[k] + 1e-3 * x),
            orientation: qmul(qaxis(w.map(x => x / angle), angle), q),
        });
    }
    for (const side of [0, 1]) {
        const ours = system.suspensionViolations(handle, side);
        for (const [, name, type, ...text] of rows("12").filter(r => Number(r[0]) === side)) {
            const e = text.map(Number), v = ours.find(o => o.name === name);
            const split = { distance: 1, Prismatic: 2, Cylindrical: 2 }[type] ?? 3;
            check("violation", Math.abs(v.position - norm(e.slice(0, split))), ASSEMBLY, `case ${i} ${name}`);
            check("violation", Math.abs(v.rotation - norm(e.slice(split))), ASSEMBLY, `case ${i} ${name}`);
            violations++;
        }
    }

    const run = await stand(i);
    compareStep(i, 0, run);
    let step = 0;
    for (const load of [0, 2000, -1000, 3500]) {
        for (let k = 0; k < 40; k++, step++) {
            for (const id of run.part.spindles) run.world.applyForce(id, [0, 0, load]);
            run.system.step(1e-3);
        }
        compareStep(i, step, run);
    }
}
assert.deepEqual([shapes, violations], [65, 38]);
{
    const { system, world, handle, link } = await stand(2);
    const bodies = bodyCount(world);
    // The spring needs beams; a bad beam and a template without a subchassis are refused.
    assert.throws(() => system.addSuspension(0, cases[2][0], location, [0, 0], link));
    assert.throws(() => system.addSuspension(0, cases[2][0], location, [0, 0], link, { subchassis: [1, 999] }));
    const rigid = await read("generic/suspension/RigidSuspension.json");
    assert.throws(() => system.addSuspension(0, rigid, location, [0, 0], undefined, { subchassis: [1, 2] }));
    assert.equal(bodyCount(world), bodies);
    assert.throws(() => system.suspensionTorques(handle, 3));
    assert.throws(() => system.suspensionTorques(handle + 1, 0));
    const raw = (await WebAssembly.instantiate(module, {})).exports;
    assert.equal(raw.suspension_add_on(0, 0, 0, 0, 0, 0, -1, -1, -1), -1);
    assert.equal(raw.suspension_rsdas(0, 0), -1);
}
console.log("generic suspension", Object.entries(worst).map(([k, v]) => `${k} ${v.toExponential(2)}`).join(", "));

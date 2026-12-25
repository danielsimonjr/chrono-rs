// Replays subsystem-reports.csv through the browser API, as subsystem_reports.rs does natively: subsystemReport on the
// steerings, the anti-roll bar, the balancer and the wheel brakes, and the swing of a balancer that addBalancer puts on
// compliant pins. The tolerances are the same. Usage: node subsystem_reports.mjs [chrono_rs.wasm]
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShaftCoupledSystem, createVehicleModels } from "../web/chrono.mjs";

const here = new URL(".", import.meta.url);
const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? new URL("../../target/wasm32-unknown-unknown/release/chrono_rs.wasm", here)));
const TOLERANCE = 1e-9, SWING = [1e-7, 1e-5];
const read = path => readFile(new URL(`../../data/vehicle/${path}`, here), "utf8");
const replaced = async (path, old, text) => {
    const source = await read(path);
    assert.ok(source.includes(old));
    return source.replace(old, text);
};
const column = (await createVehicleModels(module)).json("HMMWV_PitmanArmShafts");
const bushing = `"Pin Direction": [1, 4, 0.5], "Bushing Data": { "Stiffness Linear": 7e6, "Stiffness Rotational": 1e5,
    "Damping Linear": 3e3, "Damping Rotational": 1e2, "DOF": { "Stiffness Linear": 0, "Stiffness Rotational": 500,
    "Damping Linear": 0, "Damping Rotational": 20 } }`;
// Kind and text of each case, in the order of subsystem-reports.sh.
const cases = [
    ["rack", await read("generic/steering/RackPinion.json")], ["rack", await read("hmmwv/steering/HMMWV_RackPinion.json")],
    ["pitman", await read("generic/steering/PitmanArm.json")], ["pitman", await read("hmmwv/steering/HMMWV_PitmanArm.json")],
    ["pitman", await replaced("generic/steering/PitmanArm.json", '"Steering Link":', '"Vehicle-Frame Inertia": true, "Steering Link":')],
    ["rotary", await read("MAN/steering/MAN_5t_RotaryArm.json")],
    ["rotary", await replaced("MAN/steering/MAN_5t_RotaryArm.json", '"Pitman Arm":', '"Vehicle-Frame Inertia": true, "Pitman Arm":')],
    ["column", column, null], ["column", column, 1000],
    ["antiroll", await read("generic/antirollbar/AntirollBarRSD.json")],
    ["balancer", await read("mtv/chassis/MTV_Balancer.json")],
    ["balancer", await replaced("mtv/chassis/MTV_Balancer.json", '"Pin Direction":  [0, 1, 0]', bushing)],
    ["brakeShafts", await read("generic/brake/BrakeShafts.json")], ["brakeSimple", await read("generic/brake/BrakeSimple.json")],
];
const table = (await readFile(new URL("subsystem-reports.csv", here), "utf8")).trim().split("\n").map(l => l.split(","));
const wishbone = await read("generic/suspension/DoubleWishbone.json");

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

async function stand(i) {
    const [kind, json, stiffness] = cases[i];
    const system = await createShaftCoupledSystem(module, [0, 0, -9.81]);
    const { world } = system;
    world.setJointSolver("bb");
    const chassis = world.addBody({ mass: 2000, position, fixed: true });
    world.setOrientation(chassis, rotation);
    const mount = i < 9 ? { location: [0.9, 0.1, -0.05], rotation: qaxis([0, 0, 1], 0.2) } : { location, rotation: [1, 0, 0, 0] };
    const steer = [chassis, json, mount.location, mount.rotation];
    const suspension = () => system.addSuspension(chassis, wishbone, location);
    const ids = {
        rack: () => world.addSteering(...steer), pitman: () => world.addPitmanArm(...steer), rotary: () => world.addRotaryArm(...steer),
        column: () => system.addPitmanColumn(chassis, json, { stiffness }, mount.location, mount.rotation),
        antiroll: () => world.addAntirollBar(chassis, system.suspensionAntirollBodies(suspension().handle), json, location),
        balancer: () => system.addBalancer(chassis, json, location, { compiledQuirks: true }),
        brakeShafts: () => system.addBrake(chassis, suspension().shafts[0], json),
        brakeSimple: () => {
            const { handle } = suspension();
            const hub = system.suspensionViolations(handle, 0).find(v => v.name === "Spindle revolute").joint;
            return world.addSimpleBrake(hub, json);
        },
    }[kind]();
    const report = options => system.subsystemReport(kind, json, ids, { position, rotation }, mount, options);
    return { system, world, ids, kind, report };
}
function bodyCount(world) {
    let n = 0;
    for (;;) {
        try { world.state(n); } catch (error) { assert.ok(error instanceof RangeError); return n; }
        n++;
    }
}

const worst = { properties: 0, violations: 0, shapes: 0, pose: 0, swing: 0 };
const check = (name, error, bound, label) => {
    assert.ok(error <= bound, `${label}: ${name} ${error}`);
    worst[name] = Math.max(worst[name], error);
};
const seen = { shapes: 0, violations: 0 };
for (let i = 0; i < cases.length; i++) {
    const rows = kind => table.filter(r => r[0] === String(i) && r[1] === kind).map(r => r.slice(2));
    const { world, ids, kind, report } = await stand(i);
    const first = report({ compiledQuirks: true });
    const c = first.components;
    assert.deepEqual([c.bodies, c.shafts, c.joints, c.couples, c.bushings].map(l => l.length), rows("0")[0].map(Number));
    const cylinders = first.shapes.cylinders.map(s => {
        const { position: at, orientation: q } = world.state(s.body);
        return [at, ...s.ends.map(p => turned(q, p).map((x, k) => x + at[k])), s.radius];
    });
    for (const v of rows("2").map(r => r.map(Number))) {
        const [center, a, b] = [0, 3, 6].map(k => v.slice(k, k + 3));
        const errors = cylinders.map(([at, p, q, r]) => Math.max(gap(at, center), Math.abs(r - v[9]),
            Math.min(Math.max(gap(p, a), gap(q, b)), Math.max(gap(p, b), gap(q, a)))));
        const best = errors.indexOf(Math.min(...errors));
        check("shapes", errors[best], TOLERANCE, `case ${i}`);
        cylinders.splice(best, 1);
        seen.shapes++;
    }
    assert.equal(cylinders.length, 0);
    const boxes = rows("3").map(r => r.map(Number));
    assert.deepEqual(first.shapes.boxes.map(b => b.size), boxes.map(v => v.slice(7)));
    first.shapes.boxes.forEach((b, k) => check("shapes", gap(world.state(b.body).position, boxes[k]), TOLERANCE, `case ${i}`));
    assert.equal(first.shapes.segments.length, rows("4").length);
    if (first.shapes.segments.length) assert.deepEqual(first.shapes.segments, [ids.idler]);
    seen.shapes += boxes.length + first.shapes.segments.length;
    assert.deepEqual(report({ primitives: false }).shapes, { cylinders: [], boxes: [], segments: [] });
    if (kind.startsWith("brake")) { assert.equal(first.inertia, null); continue; }
    const properties = ({ inertia: p }) => [p.mass, ...p.com, ...p.inertia.flat(), ...p.transform.position, ...p.transform.rotation];
    const compare = (phase, r) => check("properties", Math.max(...properties(r)
        .map((x, k) => Math.abs(x - Number(rows("1")[phase][k + 1])))), TOLERANCE, `case ${i} phase ${phase}`);
    compare(0, first);
    for (let id = 1; id < bodyCount(world); id++) {
        const { position: p, orientation: q } = world.state(id);
        world.setVelocity(id, [1, 0, 0]);
        const a = 37 * p[0] + 11 * p[1] + 5 * p[2] + world.linearMomentum(id)[0];
        const w = [Math.cos(a), Math.cos(2 * a + 1), Math.cos(3 * a + 2)].map(x => 1e-2 * x), angle = norm(w);
        world.setReferenceToWorld(id, {
            position: [Math.sin(a), Math.sin(2 * a + 1), Math.sin(3 * a + 2)].map((x, k) => p[k] + 1e-3 * x),
            orientation: qmul(qaxis(w.map(x => x / angle), angle), q),
        });
    }
    const second = report({ compiledQuirks: true });
    compare(1, second);
    // The compiled rack and rotary arm keep the center of the installation.
    assert.equal(gap(report().inertia.com, second.inertia.com) > 1e-6, kind === "rack" || kind === "rotary");
    for (const [name, ...text] of rows("6")) {
        const v = second.violations.find(j => j.name === name), e = text.map(Number);
        const split = { Prismatic: 2, Universal: 3, Revolute: 3, "Chassis revolute": 3, "Central revolute": 3 }[name] ?? 1;
        const error = Math.max(Math.abs(v.position - norm(e.slice(0, split))), Math.abs(v.rotation - norm(e.slice(split))));
        check("violations", error, TOLERANCE, `case ${i} ${name}`);
        seen.violations++;
    }
}
assert.deepEqual(seen, { shapes: 43, violations: 20 });

{
    const { system, world, ids } = await stand(11);
    assert.deepEqual([ids.hinges, ids.limits, ids.bushings.length], [null, null, 2]);
    for (const id of ids.beams) world.setAngularVelocity(id, [0.4, 1.5, -0.3]);
    const rows = table.filter(r => r[1] === "7").map(r => r.slice(2).map(Number));
    let k = 0;
    for (let step = 1; step <= 60; step++) {
        system.step(1e-3);
        for (let side = 0; side < 2 && step % 10 === 0; side++) {
            const v = rows[k++], s = world.state(ids.beams[side]);
            assert.deepEqual(v.slice(0, 2), [step, side]);
            const pose = Math.max(gap(s.position, v.slice(2, 5)), gap(s.orientation, v.slice(5, 9)));
            const speed = Math.max(gap(s.velocity, v.slice(9, 12)), gap(s.angularVelocity, v.slice(12, 15)));
            check("pose", pose, SWING[0], `step ${step}`);
            check("swing", speed, SWING[1], `step ${step}`);
        }
    }
    assert.equal(k, rows.length);
}
{
    const { system, world, ids, report } = await stand(0);
    const json = cases[0][1];
    // A steered rack that has not moved is its whole travel away from the target.
    world.setSteering(ids.actuator, 0.5);
    const { target } = world.steeringState(ids.actuator);
    const { position: violation } = report().violations.find(v => v.name === "Actuator");
    assert.ok(Math.abs(target) > 1e-3 && Math.abs(violation - Math.abs(target)) < 1e-14);
    assert.throws(() => system.subsystemReport("wheel", json, ids));
    assert.throws(() => system.subsystemReport("rack", "{}", ids));
    assert.throws(() => system.subsystemReport("rack", json, { ...ids, link: 99 }));
    assert.throws(() => system.subsystemReport("rack", json, { ...ids, guide: -1 }));
    assert.throws(() => system.subsystemReport("rack", json, ids, { position, rotation: [0, 0, 0, 0] }));
    assert.throws(() => system.addBalancer(0, "{}", location));
    assert.throws(() => system.addBalancer(99, cases[10][1], location));
    const raw = (await WebAssembly.instantiate(module, {})).exports;
    assert.equal(raw.balancer_add(0, 0, 0, 0, false), 0);
    assert.equal(raw.subsystem_components(0), -1);
    assert.equal(raw.subsystem_components(4294967295), -1);
    assert.equal(raw.subsystem_report(0, true, true, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0), 0);
}
console.log("subsystem reports", Object.entries(worst).map(([k, v]) => `${k} ${v.toExponential(2)}`).join(", "));

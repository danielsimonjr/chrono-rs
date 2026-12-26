// addTrackedVehicleModel on the ground against the compiled wrapper Marder on a RigidTerrain: the table, the restarts and
// the tolerances of tracked_terrain.rs.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShaftCoupledSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(process.argv[2]));
const table = new Map();
for (const line of (await readFile(new URL("tracked-terrain.csv", import.meta.url), "utf8")).trim().split("\n")) {
    const r = line.split(",").map(Number), key = r.slice(0, 3).join();
    if (!table.has(key)) table.set(key, []);
    table.get(key).push(r);
}
const rows = (kind, c, n) => table.get([kind, c, n].join()) ?? [];

const DT = 5e-4;
// Case, state after the step, and ten times the changes of tracked_terrain.rs SENSITIVITY: positions (m), velocities
// (m/s), angular velocities (rad/s) and queries (relative above 1).
const LIMITS = new Map([["0,1", [3.9e-12, 7.8e-9, 1.1e-7, 4.0e-9]], ["1,401", [7.4e-13, 1.5e-9, 1.2e-8, 1.6e-9]],
    ["1,601", [7.8e-12, 1.6e-8, 1.6e-7, 1.4e-9]], ["1,602", [4.9e-9, 9.7e-6, 7.4e-5, 5.5e-7]]]
    .map(([key, limit]) => [key, limit.map(v => 10 * v)]));
const distance = (a, b) => Math.sqrt(a.reduce((sum, x, i) => sum + (x - b[i]) ** 2, 0));
// The vector part of the rotation between two unit quaternions, of either sign.
const turn = (a, b) => Math.min(distance(a, b), distance(a, b.map(x => -x)));

function errors(system, c, n) {
    const all = rows(1, c, n), worst = [0, 0, 0];
    assert.ok(all.length > 100);
    for (const r of all) {
        const s = system.world.state(r[3]);
        [Math.max(distance(s.position, r.slice(4, 7)), turn(s.orientation, r.slice(7, 11))),
            distance(s.velocity, r.slice(11, 14)), distance(s.angularVelocity, r.slice(14, 17))]
            .forEach((e, i) => { assert.ok(Number.isFinite(e)); worst[i] = Math.max(worst[i], e); });
    }
    return worst;
}

async function replay(c, start, steps) {
    const system = await createShaftCoupledSystem(module, [0, 0, -9.81]);
    system.world.setNsc({ bounceThreshold: 0.15, recovery: 1 });
    system.world.setJointSolver("chrono-bb");
    system.world.setBbContactSettings({ maxIterations: 150 });
    system.world.setMaxPenetrationRecoverySpeed(0.6);
    const car = system.addTrackedVehicleModel("Marder", { engine: "simpleMap", transmission: "automaticSimpleMap",
        position: [0, 0, rows(4, c, 0)[0][3]], compiledQuirks: true });
    const ground = system.world.addBody({ mass: 1, fixed: true });
    system.world.setMaterial(ground, { friction: Math.fround(0.9), restitution: Math.fround(0.01) });
    const synchronize = n => {
        const [, , , throttle, steering, braking] = rows(0, c, n)[0];
        car.synchronize({ throttle, steering, braking });
    };
    if (start > 0) {
        for (let n = start - 6; n <= start; n++) {
            car.axles.forEach((axle, i) => system.train.setShaftMotion(axle, { speed: rows(0, c, n)[0][6 + i] }));
            if (n < start) synchronize(n);
        }
        const [, , , left, leftBrake, right, rightBrake] = rows(5, c, start)[0];
        [left, right, leftBrake, rightBrake].forEach((speed, id) => system.train.setShaftMotion(id, { speed }));
        for (const r of rows(1, c, start)) {
            system.world.setMovingFrame(r[3], { position: r.slice(4, 7), orientation: r.slice(7, 11),
                velocity: r.slice(11, 14), angularVelocity: r.slice(14, 17), acceleration: [0, 0, 0],
                angularAcceleration: [0, 0, 0] });
        }
    }
    assert.ok(errors(system, c, start).every(e => e <= 1e-12));
    for (let n = start; n < start + steps; n++) {
        synchronize(n);
        const contacts = rows(2, c, n);
        assert.ok(contacts.some(r => r[4] === ground || r[3] === ground));
        for (const r of contacts) {
            system.world.addContact({ a: r[3], b: r[4], pointA: r.slice(5, 8), pointB: r.slice(8, 11),
                normal: r.slice(11, 14), depth: r[14], effectiveRadius: r[15] });
        }
        car.advance(DT);
        const s = car.state(), want = rows(3, c, n + 1)[0].slice(3);
        const own = [...s.axleSpeeds, ...s.sprocketTorques, s.driveshaftSpeed, s.powertrainTorque, s.motorSpeed, s.gear];
        const query = Math.max(...own.map((v, i) => Math.abs(v - want[i]) / Math.max(1, Math.abs(want[i]))));
        const found = [...errors(system, c, n + 1), query], limits = LIMITS.get(`${c},${n + 1}`);
        found.forEach((e, i) => assert.ok(e <= limits[i], `case ${c} state ${n + 1}: ${found}, limits ${limits}`));
        console.log(`tracked terrain case ${c} state ${n + 1}: ${contacts.length} contacts, errors ${
            found.map(e => e.toExponential(1)).join(", ")}`);
    }
}
await replay(0, 0, 1);
await replay(1, 400, 1);
await replay(1, 600, 2);

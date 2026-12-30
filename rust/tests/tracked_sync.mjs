// addTrackedVehicleModel against the compiled wrappers M113 and Marder: the table and the tolerances of tracked_sync.rs.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShaftCoupledSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(process.argv[2]));
const rows = (await readFile(new URL("tracked-sync.csv", import.meta.url), "utf8")).trim().split("\n")
    .map(line => line.split(",").map(Number));

const DT = 5e-4;
const map = { engine: "simpleMap", transmission: "automaticSimpleMap" };
const CASES = [
    ["M113", { speed: 5, aerodynamicDrag: [0.6, 6, 1.25] }],
    ["M113", { trackShoe: "doublePin", doublePinShoe: "oneConnector", chassisFixed: true, driveline: "bds", ...map }],
    ["Marder", { position: [1, -2, 1.5], rotation: [Math.cos(0.2), 0, 0, Math.sin(0.2)], createTrack: false }],
    ["M113", { gyration: true, engine: "simple", createTrack: false }],
    ["M113", { driveline: "bds", createTrack: false }],
    ["M113", { driveline: "bds", createTrack: false, motorBlockDirection: [0, 1, 0], ...map }],
    ["M113", { suspensionBushings: true, createTrack: false }],
    ["M113", { trackStiffness: true }],
    ["M113", { trackStiffness: true, trackShoe: "doublePin", doublePinShoe: "oneConnector" }],
    ["M113", { trackStiffness: true, trackBushings: true, trackShoe: "doublePin", doublePinShoe: "twoConnectors" }],
];
// The limits of tracked_sync.rs.
const LIMITS = [1e-9, 1.5e-9, 1e-10, 5e-11, 5e-11, 5e-11, 4e-6, 3e-10, 5e-10, 1e-5];
const GRAVITY = [0, 0, -9.81];

const inputs = n => {
    const k = Math.floor(n / 15);
    return { throttle: [0.8, 0.5, 0.1, 1][k], steering: [0.3, -0.6, 0.5, -0.2][k], braking: [0, 0.2, 0.9, 0][k] };
};
const distance = (a, b) => Math.sqrt(a.reduce((sum, x, i) => sum + (x - b[i]) ** 2, 0));
// The vector part of the rotation between two unit quaternions, of either sign.
const turn = (a, b) => Math.min(distance(a, b), distance(a, b.map(x => -x)));

function shoeForces(system, car, n) {
    return car.shoes.map((ids, side) => {
        const s = side === 0 ? 1 : -1;
        return ids.map((id, i) => {
            const p = system.world.state(id).position;
            return { point: [p[0] + 0.01, p[1] + 0.02 * s, p[2] - 0.03],
                force: [40 * (i % 3), 25 * s, 10 * (i % 7) + 2 * n], moment: [0.5 * (i % 5), -0.25 * n, s] };
        });
    });
}

async function replay(k) {
    const system = await createShaftCoupledSystem(module, GRAVITY);
    const car = system.addTrackedVehicleModel(CASES[k][0], { ...CASES[k][1], compiledQuirks: true });
    car.setDirectSolver();
    car.setLag(true);
    let before = [0, 0], worst = 0, force = 0, seen = 0;
    const mine = rows.filter(r => r[0] < 4 && r[1] === k), steps = k < 7 ? 60 : 20;
    const error = e => { assert.ok(Number.isFinite(e)); worst = Math.max(worst, e); };
    for (let n = 0; n <= steps; n++) {
        if (n > 0) {
            const step = n - 1;
            car.brakes.forEach((id, i) => {
                if (id !== null && before[i] !== 0 && Math.abs(before[i]) < 1e-9) system.world.setBrakeTie(id, -before[i]);
            });
            if ((k === 1 && step === 20) || (k === 4 && step === 40)) car.lockDifferential(true);
            if ((k === 1 || k === 2) && step === 45) car.disconnectDriveline();
            if (k === 3 && step === 30) car.setDriveMode("reverse");
            if (k >= 7 && step === 3) car.enableTrackBendingStiffness(0, false);
            if (k >= 7 && step === 10) [0, 1].forEach(side => car.enableTrackBendingStiffness(side, true));
            const forces = (k === 0 && !(step >= 25 && step < 35)) || k >= 7 ? shoeForces(system, car, step) : null;
            car.synchronize(inputs(step), forces);
            car.advance(DT);
        }
        for (const r of mine.filter(r => r[2] === n)) {
            seen++;
            if (r[0] === 0) {
                const q = car.state();
                const values = [...q.position, ...q.axleSpeeds, ...q.sprocketTorques, ...q.sprocketSpeeds,
                    ...q.brakeTorques, ...q.brakeSpeeds.map(v => v ?? -1), q.driveshaftSpeed, q.powertrainTorque,
                    q.motorSpeed, q.motorshaftTorque, q.motorshaftSpeed, q.gear];
                assert.equal(r.length, 5 + values.length);
                before = r.slice(-2);
                values.forEach((v, i) => error(Math.abs(v - r[3 + i]) / Math.max(1, Math.abs(r[3 + i]))));
            } else if (r[0] === 1) {
                const b = system.world.state(r[3]);
                error(distance(b.position, r.slice(5, 8)));
                error(turn(b.orientation, r.slice(8, 12)));
                error(distance(b.velocity, r.slice(12, 15)));
                error(distance(b.angularVelocity, r.slice(15, 18)));
            } else if (r[0] === 3) {
                const f = car.suspensionForces()[r[3]][r[4]];
                [f.springTorque, f.springDisplacement, f.springVelocity, f.shock, f.shockDisplacement, f.shockVelocity]
                    .forEach((v, i) => {
                        const e = Math.abs(v - r[5 + i]) / Math.max(1, Math.abs(r[5 + i]));
                        assert.ok(Number.isFinite(e));
                        force = Math.max(force, e);
                    });
            } else {
                const q = car.state();
                assert.ok(Math.abs(q.mass - r[3]) <= 1e-12 * r[3]);
                error(distance(q.com.position, r.slice(4, 7)));
                error(turn(q.com.rotation, r.slice(7, 11)));
                const largest = Math.max(...r.slice(11).map(Math.abs));
                q.inertia.flat().forEach((v, i) => error(Math.abs(v - r[11 + i]) / largest));
            }
        }
    }
    assert.equal(seen, mine.length);
    const q = car.state();
    assert.equal(q.driveMode, k === 3 ? "reverse" : "forward");
    assert.equal(q.disconnected, k === 1 || k === 2);
    console.log(`tracked sync case ${k}: largest error ${worst.toExponential(1)}, forces ${force.toExponential(1)}`);
    assert.ok(worst <= LIMITS[k] && force <= LIMITS[k], `case ${k}: ${worst} ${force}`);
}
const only = process.argv[3];
for (let k = 0; k < CASES.length; k++) if (only === undefined || Number(only) === k) await replay(k);

// The documented defaults: a brake stays within its maximum torque, and a disconnected driveline transmits none.
for (const [compiledQuirks, left] of [[false, 10000], [true, 15000]]) {
    const system = await createShaftCoupledSystem(module, GRAVITY);
    const car = system.addTrackedVehicleModel("M113", { driveline: "bds", createTrack: false, compiledQuirks });
    car.synchronize({ steering: 0.6, braking: 0.9 });
    const [l, r] = car.state().brakeTorques;
    assert.ok(Math.abs(l - left) < 1e-9 && Math.abs(r - 9000) < 1e-9, `${l} ${r}`);
    car.setDirectSolver();
    for (let n = 0; n < 5; n++) {
        car.synchronize(inputs(n));
        car.advance(DT);
    }
    const before = car.state().sprocketTorques;
    assert.ok(Math.abs(before[0]) > 1);
    car.disconnectDriveline();
    assert.deepEqual(car.state().sprocketTorques, compiledQuirks ? before : [0, 0]);
}

// Mixed shaft and map components share the tracked drive modes and gear convention.
for (const [engine, transmission] of [["shafts", "automaticSimpleMap"], ["simpleMap", "automaticShafts"]]) {
    const system = await createShaftCoupledSystem(module, GRAVITY);
    const car = system.addTrackedVehicleModel("M113", { createTrack: false, engine, transmission });
    car.setDirectSolver();
    for (const [mode, gear] of [["forward", 1], ["neutral", 0], ["reverse", -1]]) {
        car.setDriveMode(mode);
        car.synchronize(inputs(0));
        car.advance(DT);
        const state = car.state();
        assert.equal(state.gear, gear);
        assert.ok([state.motorSpeed, state.motorshaftTorque, state.powertrainTorque].every(Number.isFinite));
    }
}

// Rejections leave the system unchanged.
{
    const system = await createShaftCoupledSystem(module, GRAVITY);
    const bodies = system.checkpoint();
    for (const bad of [{ motorBlockDirection: [0, 0, 0] }, { axleDirection: [0, 2, 0] }, { axleDirection: [0, NaN, 1] },
        { engine: "shafts", transmission: "automaticSimpleMap", motorBlockDirection: [0, 0, 0] },
        { contactMethod: "dem" }, { nothing: 1 }]) {
        assert.throws(() => system.addTrackedVehicleModel("M113", { createTrack: false, ...bad }), RangeError,
            JSON.stringify(bad));
    }
    assert.throws(() => system.addTrackedVehicleModel("HMMWV_Full", {}), RangeError);
    assert.deepEqual(system.checkpoint(), bodies);
    const car = system.addTrackedVehicleModel("M113", { createTrack: false });
    const start = system.checkpoint();
    const f = { force: [0, 0, 1], point: [0, 0, 0], moment: [0, 0, 0] };
    for (const call of [
        () => system.addTrackedVehicleModel("M113", { createTrack: false }),
        () => car.synchronize({ throttle: NaN }), () => car.synchronize({}, [[f], []]), () => car.synchronize({}, [[]]),
        () => car.advance(0), () => car.advance(NaN), () => car.setDriveMode("park"), () => car.lockDifferential(true),
        () => car.setLag(1), () => car.enableTrackBendingStiffness(2, true), () => car.enableTrackBendingStiffness(0, 1),
    ]) assert.throws(call, RangeError, String(call));
    assert.deepEqual(system.checkpoint(), start);
    // A checkpoint does not hold the vehicle: a restore leaves none, and another one can be installed.
    system.restore(start);
    assert.throws(() => car.state(), RangeError);
    assert.throws(() => car.suspensionForces(), RangeError);
    assert.throws(() => car.enableTrackBendingStiffness(0, true), RangeError);
    assert.throws(() => car.advance(DT), RangeError);
}

// The memory of the instance that holds the largest vehicle.
{
    const system = await createShaftCoupledSystem(module, GRAVITY);
    const car = system.addTrackedVehicleModel("M113",
        { trackShoe: "doublePin", doublePinShoe: "twoConnectors", trackBushings: true });
    car.synchronize({ throttle: 1 }, shoeForces(system, car, 0));
    car.advance(DT);
    const used = system.memoryBytes() / 2 ** 20;
    assert.ok(car.shoes[0].length > 60 && used < 96, `${used} MiB`);
    console.log(`tracked sync memory ${used.toFixed(1)} MiB`);
}

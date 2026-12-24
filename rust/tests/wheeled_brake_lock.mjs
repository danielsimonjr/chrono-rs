// ChWheeledVehicle::EnableBrakeLocking with ChBrakeSimple through Wasm (enableBrakeLocking with compiledQuirks),
// against the same compiled table as rust/tests/wheeled_brake_lock.rs (wheeled-brake-lock.csv): the Sedan in the air
// with spinning wheels, the hubs locked at step 3, kept locked with locking disabled at step 8 and braking 0.5 from
// step 11, released when locking is enabled at step 14. ChSolverBB converged to 3000 iterations on both sides, with
// the declared bounds of the native replay; the brake torques compare exactly.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShaftCoupledSystem } from "../web/chrono.mjs";

const OMEGA = [10, 12, 8, 9];
const START = 1e-12;
// Positions and rotations, velocities, angular velocities, shaft angles, shaft speeds of every stepped row (the brake
// speeds are compared by the native replay). At the release step (row 15) the brakes take the sign of the compiled
// relative spin of the locked hubs, the last four columns of row 14, as the native replay does.
const STEPPED = [7.2e-14, 5.2e-12, 3.9e-11, 2.2e-13, 1.2e-10];
const RELEASE = 15;
const LOCKING = new Map([[0, true], [8, false], [14, true]]);
const braking = k => k >= 3 && k < 11 ? 1 : 0.5;
const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const read = file => readFile(new URL(`../../data/vehicle/sedan/${file}.json`, import.meta.url), "utf8");
const PARTS = ["chassis/Sedan_Chassis", "suspension/Sedan_DoubleWishbone", "steering/Sedan_RackPinion",
    "wheel/Sedan_Wheel", "brake/Sedan_BrakeSimple", "driveline/Sedan_Driveline2WD"];
const parts = Object.fromEntries(await Promise.all(PARTS.map(async p => [`sedan/${p}.json`, await read(p)])));
const [manifest, tire] = await Promise.all([read("vehicle/Sedan_Vehicle"), read("tire/Sedan_TMeasyTire")]);
const table = (await readFile(new URL("wheeled-brake-lock.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const layout = table[0];
const nBodies = layout[1];
const nShafts = layout[2 + 2 * nBodies];
const inertias = layout.slice(3 + 2 * nBodies);
assert.equal(inertias.length, nShafts);
// The compiled terrain body is the last one, fixed; the Rust system has no body for it.
assert.equal(layout[2 + 2 * (nBodies - 1) + 1], 1);
const fixed = 13 * (nBodies - 1);
const group = c => c >= fixed ? 3 + (c - fixed) % 2 : (c % 13 <= 6 ? 0 : c % 13 <= 9 ? 1 : 2);

async function scene(speed, options) {
    const system = await createShaftCoupledSystem(module, [0, 0, -9.81]);
    const { world } = system;
    world.setJointSolver("chrono-bb");
    world.setBbContactSettings({ maxIterations: 3000 });
    world.setMaxPenetrationRecoverySpeed(0.6);
    world.resetWheelTerrain(0, Math.fround(0.9));
    const car = system.addSyncedWheeledVehicle(manifest, parts, { position: [0, 0, 1], speed, ...options });
    for (const wheel of car.wheels) {
        world.fitTMeasy(wheel, tire);
        world.setTireForceLag(wheel, true);
    }
    return { system, car };
}

const rows = table.slice(1);
assert.equal(rows.length, 21);
const run = async quirks => {
    const { system, car } = await scene(0, { spin: OMEGA, compiledQuirks: true });
    const { world, train } = system;
    const states = () => Array.from({ length: nBodies - 1 }, (_, i) => world.state(i));
    const start = states();
    const map = [];
    for (let i = 0; i < nBodies - 1; i++) {
        const p = rows[0].slice(12 + 13 * i, 15 + 13 * i);
        const d = j => Math.sqrt(start[j].position.reduce((s, x, k) => s + (x - p[k]) ** 2, 0));
        map.push([...start.keys()].filter(j => !map.includes(j)).reduce((a, b) => d(a) <= d(b) ? a : b));
    }
    assert.deepEqual(Array.from({ length: nShafts }, (_, i) => train.shaftMotion(i).inertia), inertias);
    const out = [];
    for (let k = 0; k <= 20; k++) {
        if (LOCKING.has(k)) car.enableBrakeLocking(LOCKING.get(k), { compiledQuirks: quirks });
        const now = states();
        const values = map.flatMap(j => [...now[j].position, ...now[j].orientation, ...now[j].velocity,
            ...now[j].angularVelocity]);
        for (let i = 0; i < nShafts; i++) {
            const m = train.shaftMotion(i);
            values.push(m.angle, m.speed);
        }
        out.push({ values, brakes: car.brakes.map(b => world.brakeState(b)) });
        car.synchronize({ braking: braking(k) });
        // The slip of the port is minus the compiled relWvel.z on these hubs (see the native replay).
        if (k === RELEASE - 1) car.brakes.forEach((b, i) => world.setBrakeTie(b, -rows[k].at(-4 + i)));
        car.advance(1e-3);
    }
    return out;
};

const worst = [0, 0, 0, 0, 0];
for (const [k, step] of (await run(true)).entries()) {
    const r = rows[k];
    assert.equal(r[1], k);
    assert.equal(r[3], braking(k));
    const expected = [...r.slice(12, 12 + fixed), ...r.slice(12 + fixed + 13, -4)];
    assert.equal(step.values.length, expected.length);
    step.values.forEach((a, col) => {
        const error = Math.abs(a - expected[col]);
        const bound = k === 0 ? START : STEPPED[group(col)];
        if (k > 0) worst[group(col)] = Math.max(worst[group(col)], error);
        assert.ok(error <= bound, `step ${k} column ${col}: ${a} against ${expected[col]}`);
    });
    step.brakes.forEach((b, i) => {
        assert.equal(b.capacity, r[4 + 2 * i], `step ${k} brake ${i} torque`);
        assert.equal(b.locked, k >= 4 && k < 14, `step ${k} brake ${i} lock`);
    });
}
// Without the quirks disabling the locking releases the hubs at once.
for (const [k, step] of (await run(false)).entries()) {
    for (const b of step.brakes) assert.equal(b.locked, k >= 4 && k < 8, `step ${k}`);
}
console.log(`wheeled brake lock: largest stepped errors ${JSON.stringify(worst.map(e => +e.toPrecision(2)))}`);

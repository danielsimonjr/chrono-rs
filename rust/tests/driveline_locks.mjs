// The lock and disconnect rules of the shaft drivelines (driveline-locks.csv) through Wasm, as driveline_locks.rs does.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShaftCoupledSystem } from "../web/chrono.mjs";

const here = new URL(".", import.meta.url);
const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? new URL("../../target/wasm32-unknown-unknown/release/chrono_rs.wasm", here)));
// The bounds of the native replay.
// Declared before the comparison, with ChSolverBB as in the generator: measured 1.3e-12 rad/s and 2.2e-10 N m
// (variant 3), natively and through Wasm.
const SPEED = 1e-11, TORQUE = 2e-9, DT = 1e-3;
const data = path => readFile(new URL(`../../data/vehicle/${path}`, here), "utf8");
const rows = (await readFile(new URL("driveline-locks.csv", here), "utf8")).trim().split("\n")
    .map(line => line.split(",").map(Number));
const rigid = await data("generic/suspension/RigidSuspension.json");
const lines = [await data("hmmwv/driveline/HMMWV_Driveline2WD.json"), await data("hmmwv/driveline/HMMWV_Driveline4WD.json")];

async function bench(variant, compiledQuirks) {
    const system = await createShaftCoupledSystem(module, [0, 0, 0]);
    // The generator solves with ChSolverBB; the default of a new system is the PSOR sweep.
    system.world.setJointSolver("chrono-bb");
    const chassis = system.world.addBody({ mass: 2000, position: [0, 0, 0.5], fixed: true });
    const axles = [];
    for (let i = 0; i <= variant; i++)
        axles.push(...system.addRigidAxle(chassis, rigid, [1.5 - 1.2 * i, 0, 0], [3 + 2 * i, 5 + i]).shafts);
    const line = variant < 2
        ? system.addDrivelineJSON(chassis, axles, lines[variant], { compiledQuirks })
        : system.addDriveline("mrole", chassis, axles, { compiledQuirks });
    return { system, axles, line };
}

// JS must reject indices that would wrap to -1, 0 or 1 at the Wasm boundary.
// Use a separate 8WD bench to observe all four axle and three central clutches.
{
    const { system, line } = await bench(3, true);
    const modulations = () => line.locks.map(id => system.train.clutchState(id).modulation);
    for (const locked of [false, true]) {
        system.lockDrivelineAxle(line, -1, locked);
        system.lockDrivelineCentral(line, -1, locked);
        const expected = Array(7).fill(Number(locked));
        assert.deepEqual(modulations(), expected);
        for (const index of [0x80000000, 0xffffffff, 0x100000000, 0x100000001]) {
            assert.throws(() => system.lockDrivelineAxle(line, index, !locked), RangeError);
            assert.deepEqual(modulations(), expected);
            assert.throws(() => system.lockDrivelineCentral(line, index, !locked), RangeError);
            assert.deepEqual(modulations(), expected);
        }
    }
}

const worst = [0, 0];
for (let variant = 0; variant < 4; variant++) {
    const { system, axles, line } = await bench(variant, true);
    const n = variant + 1;
    const table = rows.filter(r => r[0] === variant);
    const central = [[], [line.locks[0]], [line.hangOn, line.locks[0]], [line.locks[1], line.locks[2], line.locks[0]]][variant];
    const clutches = [...central, ...line.locks.slice(-n)];
    // The kept calls throw a RangeError where the driveline refuses; refused calls change nothing.
    const accepted = call => {
        try {
            call();
            return true;
        } catch (e) {
            if (e instanceof RangeError) return false;
            throw e;
        }
    };
    // The bench drives the vehicle axles 0 to n - 1: the vehicle axle is the index among the driven axles.
    const lockAxle = (axle, lock) => accepted(() => system.lockDrivelineAxle(line, axle ?? -1, lock));
    const lockCentral = (which, lock) => accepted(() => system.lockDrivelineCentral(line, which ?? -1, lock));
    // One driven axle has no longitudinal differential, two ignore the index.
    const valid = which => variant === 1 || which < [0, 0, 2, 3][variant];
    const commands = {
        30: () => assert.ok(lockAxle(variant, true)),
        60: () => assert.equal(lockCentral(0, true), valid(0)),
        90: () => assert.equal(lockCentral(1, true), valid(1)),
        120: () => assert.equal(lockCentral(2, true), valid(2)),
        150: () => assert.ok(lockAxle(null, true)),
        180: () => assert.equal(lockCentral(null, false), variant > 0),
        200: () => assert.ok(lockAxle(null, false)),
        210: () => lockCentral(null, true),
        220: () => lockCentral(null, false),
        230: () => { assert.equal(lockAxle(9, true), variant === 0); assert.equal(lockCentral(7, true), variant === 1); },
        250: () => {
            assert.equal(system.disconnectShaftDriveline(line).length, 2 * n);
            assert.equal(accepted(() => system.disconnectShaftDriveline(line)), false);
        },
    };
    for (let k = 0; k < 300; k++) {
        commands[k]?.();
        system.train.setTorque(line.drive, 60);
        system.step(DT);
        if (k % 5) continue;
        const r = table[k / 5].slice(2);
        // The locks of the row are 0 or 1; a disabled clutch keeps its modulation.
        assert.deepEqual(clutches.map(id => system.train.clutchState(id).modulation), r.slice(0, clutches.length));
        const speeds = [...axles, line.drive].map(id => system.train.state(id).speed);
        const want = r.slice(clutches.length);
        speeds.forEach((v, i) => {
            worst[0] = Math.max(worst[0], Math.abs(v - want[i]));
            assert.ok(Math.abs(v - want[i]) <= SPEED, `variant ${variant}, step ${k}: ${v} ${want[i]}`);
        });
        if (k < 5 || k >= 250) continue;
        system.drivelineSpindleTorques(line).forEach((v, i) => {
            const b = want[4 * n + 1 + i];
            worst[1] = Math.max(worst[1], Math.abs(v - b));
            assert.ok(Math.abs(v - b) <= TORQUE, `variant ${variant}, step ${k}: torque ${v} ${b}`);
        });
    }
    assert.throws(() => system.lockDrivelineAxle(line, 0, 1), RangeError);
    assert.throws(() => system.lockDrivelineAxle(line, -2, true), RangeError);
    assert.throws(() => system.lockDrivelineCentral(line, 0.5, true), RangeError);
}
console.log(`driveline_locks.mjs: ok, speed ${worst[0]}, torque ${worst[1]}`);

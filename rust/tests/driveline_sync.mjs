// Replays driveline-sync.csv through the browser API, as driveline_sync.rs does natively: drivelineInfo,
// synchronizeDriveline, lockDrivelineAxle, lockDrivelineCentral, disconnectShaftDriveline and drivelineSpindleTorques
// on the 2WD, 4WD, 6WD and 8WD shaft drivelines. Usage: node driveline_sync.mjs [chrono_rs.wasm]
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShaftCoupledSystem } from "../web/chrono.mjs";

const here = new URL(".", import.meta.url);
const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? new URL("../../target/wasm32-unknown-unknown/release/chrono_rs.wasm", here)));
// Tolerances, relative to the largest magnitude of the row (at least 1), as in driveline_sync.rs.
const SPEED = 1e-8;
const TORQUE = 1e-7;
const DT = 1e-3;
const data = path => readFile(new URL(`../../data/vehicle/${path}`, here), "utf8");
const table = (await readFile(new URL("driveline-sync.csv", here), "utf8")).trim().split("\n").map(l => l.split(","));
const rigid = await data("generic/suspension/RigidSuspension.json");
const files = [await data("hmmwv/driveline/HMMWV_Driveline2WD.json"), await data("hmmwv/driveline/HMMWV_Driveline4WD.json")];

async function bench(variant) {
    const system = await createShaftCoupledSystem(module, [0, 0, 0]);
    const chassis = system.world.addBody({ mass: 2000, position: [0, 0, 0.5], fixed: true });
    const axles = [];
    for (let i = 0; i <= variant; i++)
        axles.push(...system.addRigidAxle(chassis, rigid, [1.5 - 1.2 * i, 0, 0], [3 + 2 * i, 5 + i]).shafts);
    const line = variant < 2
        ? system.addDrivelineJSON(chassis, axles, files[variant], { compiledQuirks: true })
        : system.addDriveline("mrole", chassis, axles, { compiledQuirks: true });
    return { system, axles, line };
}
const worst = (actual, expected) => {
    assert.equal(actual.length, expected.length);
    const scale = Math.max(1, ...expected.map(Math.abs));
    return Math.max(...actual.map((a, k) => Math.abs(a - expected[k]) / scale));
};

const largest = [0, 0];
for (let variant = 0; variant < 4; variant++) {
    const rows = table.filter(r => r[0] === String(variant));
    const n = variant + 1;
    const { system, axles, line } = await bench(variant);
    assert.equal(system.drivelineInfo(line).template, rows[0][1]);
    let k = 1;
    let frozen = null;
    for (let step = 0; step < 400; step++) {
        if (step === 100) {
            system.lockDrivelineAxle(line, 0, true);
            if (n > 1) system.lockDrivelineCentral(line, 0, true);
        }
        if (step === 200) {
            system.lockDrivelineAxle(line, 0, false);
            if (n > 1) system.lockDrivelineCentral(line, 0, false);
            system.lockDrivelineAxle(line, -1, true);
        }
        if (step === 300) {
            frozen = system.disconnectShaftDriveline(line);
            assert.ok(system.drivelineSpindleTorques(line).every(t => t === 0));
        }
        system.synchronizeDriveline(line, step < 100 ? 300 : step < 200 ? -200 : 400);
        system.step(DT);
        if ((step + 1) % 20) continue;
        const row = rows[k++].map(Number);
        const info = system.drivelineInfo(line);
        assert.equal(row[1], step + 1);
        assert.equal(row[2], info.numDrivenAxles);
        const torques = frozen ?? system.drivelineSpindleTorques(line, { compiledQuirks: true });
        const speeds = [info.outputDriveshaftSpeed, ...axles.map(id => system.train.state(id).speed)];
        const expectedSpeeds = [row[3]], expectedTorques = [];
        for (let i = 0; i < n; i++) {
            expectedSpeeds.push(row[4 + 4 * i], row[5 + 4 * i]);
            expectedTorques.push(row[6 + 4 * i], row[7 + 4 * i]);
        }
        const [es, et] = [worst(speeds, expectedSpeeds), worst(torques, expectedTorques)];
        assert.ok(es <= SPEED, `variant ${variant} step ${step + 1}: speed ${es}`);
        assert.ok(et <= TORQUE, `variant ${variant} step ${step + 1}: torque ${et}`);
        largest[0] = Math.max(largest[0], es);
        largest[1] = Math.max(largest[1], et);
    }
    assert.equal(k, rows.length);
    // Rejections: a 2WD driveline has no central differential; an axle past the driven ones; a non-finite torque.
    if (n === 1) assert.throws(() => system.lockDrivelineCentral(line, 0, true));
    if (n > 1) assert.throws(() => system.lockDrivelineAxle(line, n, true));
    assert.throws(() => system.synchronizeDriveline(line, NaN));
    assert.throws(() => system.drivelineInfo({}));
}
const raw = (await WebAssembly.instantiate(module, {})).exports;
assert.equal(raw.driveline_info(0), 0);
assert.equal(raw.driveline_synchronize(4294967295, 1), 0);
assert.equal(raw.driveline_lock(0, true, -2, true), 0);
assert.equal(raw.driveline_disconnect(0), 0);
assert.equal(raw.driveline_handle(), -1);
console.log(`driveline sync: speed ${largest[0].toExponential(2)}, torque ${largest[1].toExponential(2)}`);

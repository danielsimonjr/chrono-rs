// Replays driveline-simple.csv through the browser API, as driveline_simple.rs does natively: addSimpleDriveline with
// synchronize, setZeroTorqueBand, disconnect and info. Usage: node driveline_simple.mjs [chrono_rs.wasm]
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShaftCoupledSystem } from "../web/chrono.mjs";

const here = new URL(".", import.meta.url);
const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? new URL("../../target/wasm32-unknown-unknown/release/chrono_rs.wasm", here)));
// Tolerances, relative to the largest magnitude of the row (at least 1), as in driveline_simple.rs.
const SPEED = 1e-12;
const SPLIT = 1e-13;
const TORQUE = 2.8e-10;
const data = path => readFile(new URL(`../../data/vehicle/${path}`, here), "utf8");
const table = (await readFile(new URL("driveline-simple.csv", here), "utf8")).trim().split("\n").map(l => l.split(","));
const rigid = await data("generic/suspension/RigidSuspension.json");
const files = await Promise.all(["hmmwv/driveline/HMMWV_DrivelineSimple", "MAN/driveline/MAN_5t_DrivelineSimple",
    "MAN/driveline/MAN_5t_DrivelineSimpleXWD"].map(f => data(`${f}.json`)));
const worst = (actual, expected) => {
    assert.equal(actual.length, expected.length);
    const scale = Math.max(1, ...expected.map(Math.abs));
    return Math.max(...actual.map((a, k) => Math.abs(a - expected[k]) / scale));
};

const largest = [0, 0];
for (let variant = 0; variant < 6; variant++) {
    const rows = table.filter(r => r[0] === String(variant));
    const n = variant < 2 ? 2 : variant - 1;
    const system = await createShaftCoupledSystem(module, [0, 0, 0]);
    const chassis = system.world.addBody({ mass: 2000, position: [0, 0, 0.5], fixed: true });
    const axles = [];
    for (let i = 0; i < n; i++)
        axles.push(...system.addRigidAxle(chassis, rigid, [1.5 - 1.2 * i, 0, 0], [3 + 2 * i, 5 + i]).shafts);
    const line = system.addSimpleDriveline(axles, files[Math.min(variant, 2)]);
    assert.equal(line.info().template, rows[0][1]);
    // The probes with imposed speeds, on free shafts.
    let k = 1;
    for (; Number(rows[k][1]) < 0; k++) {
        const row = rows[k].map(Number);
        const bench = await createShaftCoupledSystem(module, [0, 0, 0]);
        const shafts = [], torques = [];
        for (let i = 0; i < n; i++) {
            for (let j = 0; j < 2; j++) shafts.push(bench.train.addShaft({ speed: row[4 + 4 * i + j] }));
            torques.push(row[6 + 4 * i], row[7 + 4 * i]);
        }
        const probe = bench.addSimpleDriveline(shafts, files[Math.min(variant, 2)]);
        probe.synchronize((k - 1) & 2 ? -240 : 240);
        const errors = [worst([probe.info().outputDriveshaftSpeed], [row[3]]), worst(probe.info().spindleTorques, torques)];
        assert.ok(errors[0] <= SPEED && errors[1] <= SPLIT, `variant ${variant} probe ${k}: ${errors}`);
        errors.forEach((e, i) => { largest[i] = Math.max(largest[i], e); });
    }
    assert.equal(k, 9);
    for (let step = 0; step < 200; step++) {
        if (step === 65) variant < 2 ? line.setZeroTorqueBand(10) : assert.throws(() => line.setZeroTorqueBand(10));
        if (step === 170) line.disconnect({ compiledQuirks: true });
        line.synchronize(step < 50 ? 300 : step < 80 ? 15 : step < 150 ? 200 : 400);
        system.step(1e-3);
        if ((step + 1) % 5) continue;
        const row = rows[k++].map(Number);
        const info = line.info();
        assert.equal(row[1], step + 1);
        assert.equal(row[2], info.numDrivenAxles);
        assert.deepEqual(row.slice(4 + 4 * n), info.maxBias);
        const speeds = [info.outputDriveshaftSpeed, ...axles.map(id => system.train.state(id).speed)];
        const expected = [[row[3]], []];
        for (let i = 0; i < n; i++) {
            expected[0].push(row[4 + 4 * i], row[5 + 4 * i]);
            expected[1].push(row[6 + 4 * i], row[7 + 4 * i]);
        }
        const errors = [worst(speeds, expected[0]), worst(info.spindleTorques, expected[1])];
        assert.ok(errors[0] <= SPEED && errors[1] <= TORQUE, `variant ${variant} step ${step + 1}: ${errors}`);
        errors.forEach((e, i) => { largest[i] = Math.max(largest[i], e); });
    }
    assert.equal(k, rows.length);
    // By default Disconnect removes the loads; refused calls throw.
    const free = system.addSimpleDriveline(axles, files[Math.min(variant, 2)]);
    free.synchronize(300);
    assert.ok(free.info().spindleTorques.every(t => t > 0));
    free.disconnect();
    assert.ok(axles.every(id => system.train.shaftMotion(id).torque === 0));
    assert.throws(() => free.synchronize(NaN));
    assert.throws(() => system.addSimpleDriveline(axles.slice(1), files[2]));
    assert.throws(() => system.addSimpleDriveline([axles[0], axles[0]], files[2]));
    assert.throws(() => system.addSimpleDriveline(axles, "{}"));
}
const raw = (await WebAssembly.instantiate(module, {})).exports;
assert.equal(raw.simple_line_add(), -1);
assert.equal(raw.simple_line_info(0), 0);
assert.equal(raw.simple_line_synchronize(4294967295, 1), 0);
assert.equal(raw.simple_line_band(0, 1), 0);
assert.equal(raw.simple_line_disconnect(0, true), 0);
console.log(`simple drivelines: speed ${largest[0].toExponential(2)}, torque ${largest[1].toExponential(2)}`);

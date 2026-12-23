// Replays vehicle-cosim-wheeled.csv through the browser API, as vehicle_cosim_wheeled.rs does natively: rank 0 of the
// compiled co-simulation (ChVehicleCosimWheeledVehicleNode with the JSON HMMWV) run open loop inside
// ChVehicleCosimWheeledMBSNode in five cases (no driver, a ChDataDriver, three drawbar-pull rigs).
// Usage: node vehicle_cosim_wheeled.mjs [chrono_rs.wasm]
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createCosimWheeledVehicle } from "../web/chrono.mjs";

const here = new URL(".", import.meta.url);
const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? new URL("../../target/wasm32-unknown-unknown/release/chrono_rs.wasm", here)));
// Tolerances, declared before the comparison, as in vehicle_cosim_wheeled.rs, which explains them.
const MASS = 1e-12;
// Per case: motion, traffic sent by rank 0 (it sends no forces), and the rig (carrier position and speed, slip, raw and
// filtered drawbar pull).
const BOUNDS = [
    { position: 0.00072, rotation: 0.00061, speed: 0.002, omega: 0.039, engine: 0.049, torque: 3.1 },
    { position: 0.0034, rotation: 0.0047, speed: 0.013, omega: 3.5, engine: 0.051, torque: 320 },
    { position: 5.9e-05, rotation: 8.3e-05, speed: 0.018, omega: 0.085, engine: 0.0081, torque: 2.2 },
    { position: 0.00012, rotation: 0.00025, speed: 0.047, omega: 0.12, engine: 0.0077, torque: 3.7 },
    { position: 3.9e-05, rotation: 6.7e-05, speed: 0.0035, omega: 0.096, engine: 0.0074, torque: 2.9 },
];
const TRAFFIC = [
    { pose: 0.00087, velocity: 0.37, force: 0, other: 2e-05 },
    { pose: 0.034, velocity: 6.2, force: 0, other: 0.00016 },
    { pose: 0.0005, velocity: 0.36, force: 0, other: 2.9e-05 },
    { pose: 0.00033, velocity: 0.74, force: 0, other: 2.2e-05 },
    { pose: 0.00032, velocity: 0.39, force: 0, other: 4.7e-06 },
];
const DBP = [[0, 0, 0, 0], [0, 0, 0, 0], [0.009, 0.0032, 110000, 3200], [0.023, 0.013, 190000, 6300], [0.0034, 0.0018, 0, 0]];
const DT = 1e-3;
const PARTS = ["chassis/HMMWV_Chassis", "steering/HMMWV_PitmanArm", "suspension/HMMWV_DoubleWishboneFront",
    "suspension/HMMWV_DoubleWishboneRear", "wheel/HMMWV_Wheel", "brake/HMMWV_BrakeSimple_Front",
    "brake/HMMWV_BrakeSimple_Rear", "driveline/HMMWV_Driveline4WD"];
const data = path => readFile(new URL(`../../data/vehicle/hmmwv/${path}.json`, here), "utf8");
const parts = {};
for (const p of PARTS) parts[`hmmwv/${p}.json`] = await data(p);
const [manifest, engine, transmission] = await Promise.all(
    ["vehicle/HMMWV_Vehicle_4WD", "powertrain/HMMWV_EngineShafts", "powertrain/HMMWV_AutomaticTransmissionShafts"].map(data));
// The ChDataDriver entries of case 1 (time, steering, throttle, braking, clutch) and the rigs of cases 2 to 4.
const ENTRIES = [[0, 0, 0, 0, 0], [0.05, 0.4, 0.9, 0, 0], [0.12, -0.6, 0.3, 0, 0.5], [0.2, -0.2, 0, 0.7, 0], [0.26, 0.3, 0.6, 0.1, 0]];
const WINDOWS = { dbpWindow: 0.02, slipWindow: 0.05, delay: 0.05, ramp: 0.1, compiledQuirks: true };
const RIGS = [undefined, undefined,
    { kind: "slip", actuation: "SET_ANG_VEL", baseVel: 6, slip: 0.2, ...WINDOWS },
    { kind: "slip", actuation: "SET_LIN_VEL", baseVel: 2, slip: -0.1, ...WINDOWS },
    { kind: "angvel", angVel: 4, forceRate: 4000, ...WINDOWS }];

const cases = [];
for (const line of (await readFile(new URL("vehicle-cosim-wheeled.csv", here), "utf8")).trim().split("\n")) {
    const [kind, ...rest] = line.split(",");
    if (kind === "C") cases.push({ trace: [], header: null, states: [], dbp: new Map() });
    const c = cases.at(-1);
    if (kind === "M" || kind === "D") c.trace.push(line);
    if (kind === "D") c.dbp.set(Number(rest[0]), rest.slice(1).map(Number));
    if (kind === "H") c.header = rest.map(Number);
    if (kind === "S") c.states.push(rest.map(Number));
}
assert.equal(cases.length, 5);

const rotationError = (a, b) => {
    // 2 |vector part of conj(a) * b|
    const [w1, x1, y1, z1] = a, [w2, x2, y2, z2] = b;
    const x = w1 * x2 - x1 * w2 - y1 * z2 + z1 * y2;
    const y = w1 * y2 + x1 * z2 - y1 * w2 - z1 * x2;
    const z = w1 * z2 - x1 * y2 + y1 * x2 - z1 * w2;
    return 2 * Math.hypot(x, y, z);
};

const node = await createCosimWheeledVehicle(module, manifest, parts,
    { engine, transmission, initLoc: [3, 0, 0.45], initYaw: 0.3 });
node.setCompiledQuirks(true);
// Rejected: no entry, a bad entry, more than 2^18 entries; the node keeps no driver.
assert.throws(() => node.setDriver([]));
assert.throws(() => node.setDriver([[0, NaN, 0, 0, 0]]));
assert.throws(() => node.setDriver(Array(2 ** 18 + 1).fill([0, 0, 0, 0, 0])));
// Rejected: a trace above 8 MiB (RangeError), a malformed trace, an unknown rig.
assert.throws(() => node.replay("M,0".padEnd(8 * 2 ** 20 + 1, " ")), RangeError);
assert.throws(() => node.replay("M,0,0,9\n"));
assert.throws(() => node.replay(cases[0].trace.join("\n"), { rig: { kind: "other" } }));
for (const [index, c] of cases.entries()) {
    const worst = { position: 0, rotation: 0, speed: 0, omega: 0, engine: 0, torque: 0 };
    const worstDbp = [0, 0, 0, 0];
    if (index === 1) node.setDriver(ENTRIES);
    if (index === 2) node.setDriver(ENTRIES.slice(0, 1));
    const run = node.replay(c.trace.join("\n"), { stepSize: DT, sendEvery: 10, rig: RIGS[index] });
    let s = run.state();
    const h = c.header;
    assert.ok(Math.abs(4 * s.spindleLoad - h[0]) <= MASS * h[0]);
    for (const row of c.states) {
        run.advance(row[0] - s.steps);
        s = run.state();
        assert.equal(s.steps, row[0]);
        const errors = {
            position: Math.max(Math.hypot(...s.position.map((v, i) => v - row[2 + i])),
                ...s.spindles.map((sp, i) => Math.abs(sp.position[2] - row[10 + 3 * i]))),
            rotation: rotationError(s.rotation, row.slice(5, 9)),
            speed: Math.abs(s.speed - row[9]),
            omega: Math.max(...s.spindles.map((sp, i) => Math.abs(sp.velocity[0] - row[11 + 3 * i])),
                ...s.spindleOmegas.map((o, i) => Math.abs(o - row[12 + 3 * i]))),
            engine: Math.abs(s.engineSpeed - row[23]),
            torque: Math.abs(s.outputTorque - row[24]),
        };
        assert.equal(s.gear, row[22], `case ${index} step ${row[0]}: gear`);
        for (const [name, e] of Object.entries(errors)) worst[name] = Math.max(worst[name], e);
        const d = c.dbp.get(row[0] - 1);
        assert.equal(d !== undefined, RIGS[index] !== undefined);
        if (d) {
            // time, location, lin_vel, ang_vel, slip, filtered_slip, dbp, filtered_dbp
            const r = run.dbp();
            assert.equal(r.angVel, d[3]);
            worstDbp[0] = Math.max(worstDbp[0], Math.abs(r.location - d[1]), Math.abs(r.linVel - d[2]));
            worstDbp[1] = Math.max(worstDbp[1], Math.abs(r.slip - d[4]), Math.abs(r.filteredSlip - d[5]));
            worstDbp[2] = Math.max(worstDbp[2], Math.abs(r.dbp - d[6]));
            worstDbp[3] = Math.max(worstDbp[3], Math.abs(r.filteredDbp - d[7]));
        }
    }
    const e = run.error();
    assert.equal(e.call, undefined, `case ${index}: call ${e.call} differs`);
    console.log(`case ${index}: motion ${JSON.stringify(worst)} traffic ${JSON.stringify(e)} rig ${JSON.stringify(worstDbp)}`);
    for (const [name, x] of Object.entries(worst)) assert.ok(x <= BOUNDS[index][name], `case ${index}: ${name} error ${x} above ${BOUNDS[index][name]}`);
    for (const [name, x] of Object.entries(e)) assert.ok(x <= TRAFFIC[index][name], `case ${index}: traffic ${name} error ${x} above ${TRAFFIC[index][name]}`);
    worstDbp.forEach((x, i) => assert.ok(x <= DBP[index][i], `case ${index}: rig value ${i} error ${x} above ${DBP[index][i]}`));
}
// The largest accepted trace: case 0 repeated up to 8 MiB, padded with blank lines; the memory stays below 96 MiB.
{
    const one = cases[0].trace.join("\n") + "\n";
    let big = one.repeat(Math.floor(8 * 2 ** 20 / one.length));
    big = big.padEnd(8 * 2 ** 20, "\n");
    assert.equal(new TextEncoder().encode(big).length, 8 * 2 ** 20);
    node.replay(big, { stepSize: DT, sendEvery: 10 }).advance(10);
    assert.ok(node.memoryBytes() <= 96 * 2 ** 20, `${node.memoryBytes()}`);
    assert.throws(() => node.replay(big + "\n"), RangeError);
}
// A replay of an initialized node is refused; the per-node interface stays usable.
assert.equal(node.initialize(0), 4);
assert.throws(() => node.replay(cases[0].trace.join("\n")));
assert.ok(node.memoryBytes() <= 96 * 2 ** 20);
console.log("cosim wheeled vehicle node: five cases within their bounds");

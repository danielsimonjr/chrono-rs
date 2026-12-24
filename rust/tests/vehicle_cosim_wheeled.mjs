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
    { position: 0.00072, rotation: 0.00061, speed: 0.0031, omega: 0.053, engine: 0.049, torque: 5.1 },
    { position: 0.00064, rotation: 0.00012, speed: 0.0058, omega: 0.76, engine: 0.051, torque: 6.0 },
    { position: 5.3e-05, rotation: 8.3e-05, speed: 0.025, omega: 0.22, engine: 0.0063, torque: 4.1 },
    { position: 8.8e-05, rotation: 0.00022, speed: 0.048, omega: 0.15, engine: 0.0079, torque: 3.8 },
    { position: 4.2e-05, rotation: 0.00012, speed: 0.0052, omega: 0.074, engine: 0.0052, torque: 3.6 },
];
// Case 1 is compared up to step 120, before the brake input turns on.
const BRAKE_FREE_STEPS = 120;
const BEFORE_BRAKING = { position: 0.00064, rotation: 0.00012, speed: 0.0058, omega: 0.76, engine: 0.051, torque: 6.0 };
const TRAFFIC = [
    { pose: 0.0018, velocity: 0.34, force: 0, other: 2e-05 },
    { pose: 0.018, velocity: 3.4, force: 0, other: 9.9e-05 },
    { pose: 0.00037, velocity: 1.1, force: 0, other: 2.2e-05 },
    { pose: 0.00034, velocity: 0.66, force: 0, other: 3.9e-05 },
    { pose: 0.0003, velocity: 0.39, force: 0, other: 5.6e-06 },
];
const DBP = [[0, 0, 0, 0], [0, 0, 0, 0], [0.013, 0.0046, 140000, 4200], [0.025, 0.014, 180000, 9500], [0.0056, 0.003, 0, 0]];
// The records of OutputData (steps 150 and 300) read back from the frame files (6 significant digits): position (m),
// rotation (rad), velocity (m/s), twice the quaternion derivative (rad/s).
const OUTPUT = [
    [0.00099, 0.0039, 0.019, 0.094],
    [0.0082, 0.067, 0.15, 1.8],
    [0.00027, 0.0017, 0.049, 0.38],
    [5.5e-05, 0.00021, 0.053, 0.3],
    [5.4e-05, 0.00036, 0.032, 0.24],
];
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
    if (kind === "C") cases.push({ trace: [], header: null, states: [], dbp: new Map(), outputs: [], results: [], frames: [], dbpLines: [] });
    const c = cases.at(-1);
    if (kind === "M" || kind === "D") c.trace.push(line);
    if (kind === "D") c.dbp.set(Number(rest[0]), rest.slice(1).map(Number));
    if (kind === "H") c.header = rest.map(Number);
    if (kind === "S") c.states.push(rest.map(Number));
    if (kind === "B") c.outputs.push(rest.map(Number));
    // The tokens of the output files, with the C++ delimiters (see vehicle_cosim_wheeled.rs).
    if (kind === "R") c.results.push(rest.join("  "));
    if (kind === "F") c.frames.push([Number(rest[0]), rest.slice(1).join(" ") + " "]);
    if (kind === "P") c.dbpLines.push(rest.join("  ") + "  ");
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
    const worstOutput = [0, 0, 0, 0];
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
        if (index === 1 && row[0] === BRAKE_FREE_STEPS) {
            console.log(`case 1 before braking: ${JSON.stringify(worst)}`);
            for (const [name, x] of Object.entries(worst)) assert.ok(x <= BEFORE_BRAKING[name], `case 1 before braking: ${name} error ${x} above ${BEFORE_BRAKING[name]}`);
            // The free run of case 1 ends where braking starts (BRAKE_FREE_STEPS of vehicle_cosim_wheeled.rs).
            break;
        }
        if (row[0] % 150 === 0) {
            const f = row[0] / 150 - 1, b = c.outputs[f];
            const o = run.output([1e-3, 0, 0, 0]);
            const results = o.results.split("\n");
            assert.equal(results.length, 8);
            assert.equal(results[0], c.results[6 * f]);
            assert.equal(results[6], "1.0000000e-03  0.0000000e+00  0.0000000e+00  0.0000000e+00");
            const frame = o.frame.split("\n");
            const theirs = c.frames.filter(([n]) => n === f + 1).map(([, l]) => l);
            assert.equal(frame.length, 8);
            assert.deepEqual(frame.slice(0, 2), theirs.slice(0, 2));
            for (let k = 0; k < 5; k++) {
                const v = frame[2 + k].trim().split(" ").map(Number), r = b.slice(9 + 14 * k, 23 + 14 * k);
                assert.equal(v.length, 14);
                const norm = (x, y) => Math.hypot(...x.map((a, i) => a - y[i]));
                worstOutput[0] = Math.max(worstOutput[0], norm(v.slice(0, 3), r.slice(0, 3)));
                worstOutput[1] = Math.max(worstOutput[1], rotationError(v.slice(3, 7), r.slice(3, 7)));
                worstOutput[2] = Math.max(worstOutput[2], norm(v.slice(7, 10), r.slice(7, 10)));
                worstOutput[3] = Math.max(worstOutput[3], 2 * norm(v.slice(10, 14), r.slice(10, 14)));
            }
            const p = c.dbpLines[f];
            assert.equal(o.dbp === null, p === undefined);
            if (p !== undefined) {
                const [ours, compiled] = [o.dbp.trim().split("  "), p.trim().split("  ")];
                assert.equal(ours.length, 7);
                // Time and nominal wheel speed exact; carrier speed, slips and drawbar pulls within the rig bounds.
                assert.deepEqual([ours[0], ours[2]], [compiled[0], compiled[2]]);
                const diff = i => Math.abs(Number(ours[i]) - Number(compiled[i]));
                assert.ok(diff(1) <= DBP[index][0] && diff(3) <= DBP[index][1] && diff(4) <= DBP[index][1]);
                assert.ok(diff(5) <= DBP[index][2] && diff(6) <= DBP[index][3]);
            }
        }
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
    console.log(`case ${index}: motion ${JSON.stringify(worst)} traffic ${JSON.stringify(e)} rig ${JSON.stringify(worstDbp)} output ${JSON.stringify(worstOutput)}`);
    worstOutput.forEach((x, i) => assert.ok(x <= OUTPUT[index][i], `case ${index}: output record value ${i} error ${x} above ${OUTPUT[index][i]}`));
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
// The raw export bounds the work of one advance: a node step of 1e-9 s and replay steps of 1 ms ask for 10^6 vehicle
// substeps in one call (minutes), which the export refuses at once with the replay unchanged.
{
    const raw = (await WebAssembly.instantiate(module)).exports;
    const put = bytes => {
        const at = raw.input_buffer(bytes.length) >>> 0;
        new Uint8Array(raw.memory.buffer, at, bytes.length).set(bytes);
    };
    const fields = [manifest, engine, transmission, ...Object.entries(parts).flat()];
    put(new TextEncoder().encode(fields.join("\0")));
    assert.equal(raw.cosim_wheeled_new(3, 0, 0.45, 0.3), 1);
    put(new TextEncoder().encode(cases[0].trace.join("\n")));
    assert.equal(raw.cosim_wheeled_replay_open(1e-9, 10, 0, 0, 0, 0, 0.1, 0.1, 0.2, 0.5, 0), 1);
    // The state with the steps taken, the last value.
    const state = () => {
        const n = raw.cosim_wheeled_replay_state();
        return Array.from(new Float64Array(raw.memory.buffer, raw.output_buffer() >>> 0, n));
    };
    const before = state();
    assert.equal(before.at(-1), 0);
    const start = performance.now();
    assert.equal(raw.cosim_wheeled_replay_advance(1, DT), -3);
    assert.equal(raw.cosim_wheeled_replay_advance(2 ** 20, 1e-9), -3);
    assert.ok(performance.now() - start < 1000, `${performance.now() - start} ms`);
    assert.deepEqual(state(), before);
    assert.equal(raw.cosim_wheeled_replay_error(0), 0);
    // 64 substeps per step stay within the bound.
    put(new TextEncoder().encode(cases[0].trace.join("\n")));
    assert.equal(raw.cosim_wheeled_replay_open(DT / 64, 10, 0, 0, 0, 0, 0.1, 0.1, 0.2, 0.5, 0), 1);
    assert.equal(raw.cosim_wheeled_replay_advance(1, DT), 0);
    assert.equal(state().at(-1), 1);
}
// A replay of an initialized node is refused; the per-node interface stays usable.
assert.equal(node.initialize(0), 4);
assert.throws(() => node.replay(cases[0].trace.join("\n")));
assert.ok(node.memoryBytes() <= 96 * 2 ** 20);
console.log("cosim wheeled vehicle node: five cases within their bounds");

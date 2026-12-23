// Replays vehicle-cosim-wheeled.csv through the browser API, as vehicle_cosim_wheeled.rs does natively.
// Usage: node vehicle_cosim_wheeled.mjs [chrono_rs.wasm]
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createCosimWheeledVehicle } from "../web/chrono.mjs";

const here = new URL(".", import.meta.url);
const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? new URL("../../target/wasm32-unknown-unknown/release/chrono_rs.wasm", here)));
// Tolerances, declared before the comparison, as in vehicle_cosim_wheeled.rs, which explains them: the larger of 1.5
// times the difference between Chrono runs with 100 and 150, 200 or 300 solver sweeps and 1.25 times the measured
// departure of the port, which exceeds that difference for the pose and the engine speed.
const MASS = 1e-12;
const EARLY = 300;
const EARLY_BOUNDS = { position: 4e-5, rotation: 9e-5, speed: 5e-4, omega: 1.9e-2, engine: 1.1e-2, torque: 3.1 };
const LATE_BOUNDS = { position: 9e-3, rotation: 6.5e-3, speed: 6e-3, omega: 5.3e-2, engine: 4.5e-2, torque: 21 };
const DT = 1e-3, HEIGHT = 0.1, RADIUS = 0.47;
const PARTS = ["chassis/HMMWV_Chassis", "steering/HMMWV_PitmanArm", "suspension/HMMWV_DoubleWishboneFront",
    "suspension/HMMWV_DoubleWishboneRear", "wheel/HMMWV_Wheel", "brake/HMMWV_BrakeSimple_Front",
    "brake/HMMWV_BrakeSimple_Rear", "driveline/HMMWV_Driveline4WD"];
const data = path => readFile(new URL(`../../data/vehicle/hmmwv/${path}.json`, here), "utf8");
const parts = {};
for (const p of PARTS) parts[`hmmwv/${p}.json`] = await data(p);
const [manifest, engine, transmission] = await Promise.all(
    ["vehicle/HMMWV_Vehicle_4WD", "powertrain/HMMWV_EngineShafts", "powertrain/HMMWV_AutomaticTransmissionShafts"].map(data));
// The kind letter (H header, S step) becomes 0 or 1, so that the columns keep the generator's numbering.
const rows = (await readFile(new URL("vehicle-cosim-wheeled.csv", here), "utf8")).trim().split("\n")
    .map(line => line.split(",").map((v, i) => i ? Number(v) : ({ H: 0, S: 1 })[v]));
assert.ok(rows.every(r => r.every(Number.isFinite)));

const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
// The stand-in terrain law of the generator.
function contact(s) {
    const f = { point: s.position, force: [0, 0, 0], moment: [0, 0, 0] };
    const depth = RADIUS - (s.position[2] - HEIGHT);
    if (depth <= 0) return f;
    const fz = Math.max(0, 2e5 * depth - 4e3 * s.velocity[2]);
    const arm = [0, 0, -RADIUS];
    const w = cross(s.angularVelocity, arm);
    const slip = s.velocity.map((v, i) => v + w[i]);
    f.force = [-0.8 * fz * Math.tanh(slip[0] / 1), -0.8 * fz * Math.tanh(slip[1] / 1), fz];
    f.moment = cross(arm, f.force);
    return f;
}
const rotationError = (a, b) => {
    // 2 |vector part of conj(a) * b|
    const [w1, x1, y1, z1] = a, [w2, x2, y2, z2] = b;
    const x = w1 * x2 - x1 * w2 - y1 * z2 + z1 * y2;
    const y = w1 * y2 + x1 * z2 - y1 * w2 - z1 * x2;
    const z = w1 * z2 - x1 * y2 + y1 * x2 - z1 * w2;
    return 2 * Math.hypot(x, y, z);
};

const node = await createCosimWheeledVehicle(module, manifest, parts,
    { engine, transmission, initLoc: [0, 0, 0.55], initYaw: 0.3 });
assert.throws(() => node.state());
assert.equal(node.initialize(HEIGHT), 4);
const header = rows[0];
let s = node.state();
assert.ok(Math.abs(s.mass - header[1]) <= MASS * header[1]);
assert.ok(Math.abs(s.spindleLoad - header[2]) <= MASS * header[2]);
// Rejected tire information leaves the spindles unchanged.
assert.throws(() => node.applyTireInfo([[40, RADIUS, 0.25]]));
assert.throws(() => node.applyTireInfo(Array(4).fill([0, RADIUS, 0.25])));
assert.deepEqual(node.state().spindles, s.spindles);
node.applyTireInfo(Array(4).fill([40, RADIUS, 0.25]));
const worst = { position: 0, rotation: 0, speed: 0, omega: 0, engine: 0, torque: 0 };
let k = 0;
for (const row of rows.slice(1)) {
    while (k < row[1]) {
        const state = node.state();
        node.step(state.spindles.map(contact), DT);
        k++;
    }
    s = node.state();
    const errors = {
        position: Math.max(Math.hypot(...s.position.map((v, i) => v - row[3 + i])),
            ...s.spindles.map((sp, i) => Math.abs(sp.position[2] - row[11 + 3 * i]))),
        rotation: rotationError(s.rotation, row.slice(6, 10)),
        speed: Math.abs(s.speed - row[10]),
        omega: Math.max(...s.spindles.map((sp, i) => Math.abs(sp.velocity[0] - row[12 + 3 * i])),
            ...s.spindleOmegas.map((o, i) => Math.abs(o - row[13 + 3 * i]))),
        engine: Math.abs(s.engineSpeed - row[24]),
        torque: Math.abs(s.outputTorque - row[25]),
    };
    assert.equal(s.gear, row[23], `step ${k}: gear`);
    const bounds = k <= EARLY ? EARLY_BOUNDS : LATE_BOUNDS;
    for (const [name, e] of Object.entries(errors)) {
        assert.ok(e <= bounds[name], `step ${k}: ${name} error ${e} above ${bounds[name]}`);
        worst[name] = Math.max(worst[name], e);
    }
}
// A non-finite force or step is rejected with the node unchanged.
const before = node.state();
assert.throws(() => node.step(before.spindles.map(() => ({ point: [0, 0, 0], force: [NaN, 0, 0], moment: [0, 0, 0] })), DT));
assert.throws(() => node.step(before.spindles.map(contact), 0));
assert.deepEqual(node.state(), before);
assert.ok(node.memoryBytes() <= 96 * 2 ** 20);
console.log(`cosim wheeled vehicle node: largest errors ${JSON.stringify(worst)}`);

// Replays driveline-initial.csv through the browser API, as driveline_initial.rs does natively.
// Usage: node driveline_initial.mjs [chrono_rs.wasm]
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShaftCoupledSystem } from "../web/chrono.mjs";

const here = new URL(".", import.meta.url);
const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? new URL("../../target/wasm32-unknown-unknown/release/chrono_rs.wasm", here)));
// Tolerances: the compiled initial speeds come from the same arithmetic; after one step both sides solve the same linear
// velocity problem (relative to the largest speed of the row); the consistent start keeps each wheel's sign.
const INITIAL = 1e-12;
const STEP = 1e-9;
const DT = 1e-3;
const data = path => readFile(new URL(`../../data/vehicle/${path}`, here), "utf8");
const rows = (await readFile(new URL("driveline-initial.csv", here), "utf8")).trim().split("\n")
    .map(line => line.split(",").map(Number));
assert.equal(rows.length, 12);
const rigid = await data("generic/suspension/RigidSuspension.json");
const lines = [await data("hmmwv/driveline/HMMWV_Driveline2WD.json"), await data("hmmwv/driveline/HMMWV_Driveline4WD.json")];

async function bench(variant, compiledQuirks) {
    const system = await createShaftCoupledSystem(module, [0, 0, 0]);
    const chassis = system.world.addBody({ mass: 2000, position: [0, 0, 0.5], fixed: true });
    const axles = [];
    for (let i = 0; i <= variant; i++)
        axles.push(...system.addRigidAxle(chassis, rigid, [1.5 - 1.2 * i, 0, 0], [3 + 2 * i, 5 + i]).shafts);
    const line = variant < 2
        ? system.addDrivelineJSON(chassis, axles, lines[variant], { compiledQuirks })
        : system.addDriveline("mrole", chassis, axles, { compiledQuirks });
    return { system, axles, line };
}

function speeds({ system, axles, line }) {
    const branches = line.carriers.length > 1 ? line.branches : [];
    return [...axles, line.drive, ...branches, ...line.carriers, ...line.groups].map(id => system.train.state(id).speed);
}

const largest = (actual, expected, scale) => {
    assert.equal(actual.length, expected.length);
    return Math.max(...actual.map((a, k) => Math.abs(a - expected[k]) / scale));
};

let worst = 0;
for (let variant = 0; variant < 4; variant++) {
    const [initial, stepped] = [rows[3 * variant], rows[3 * variant + 1]];
    const quirks = await bench(variant, true);
    assert.ok(largest(speeds(quirks), initial.slice(3), 1) <= INITIAL, `variant ${variant}: initial`);
    quirks.system.step(DT);
    const scale = Math.max(...stepped.slice(3).map(Math.abs));
    const error = largest(speeds(quirks), stepped.slice(3), scale);
    assert.ok(error <= STEP, `variant ${variant}: step error ${error}`);
    worst = Math.max(worst, error);
    // The default start keeps every wheel turning the same way; Chrono reverses some.
    const plain = await bench(variant, false);
    plain.system.step(DT);
    const n = 2 * (variant + 1);
    assert.ok(speeds(plain).slice(0, n).every(v => v < 0), `variant ${variant}: wheels reversed`);
    assert.ok(stepped.slice(3, 3 + n).some(v => v > 0));
}

// Rejections leave the train unchanged.
const { system, axles } = await bench(1, false);
const before = axles.map(id => system.train.state(id).speed);
assert.throws(() => system.addDriveline("mrole", 0, axles, { compiledQuirks: 1 }));
assert.throws(() => system.addDrivelineJSON(0, axles, lines[1], { compiledQuirks: "yes" }));
assert.throws(() => system.addDrivelineJSON(0, axles.slice(0, 3), lines[1], { compiledQuirks: true }));
assert.deepEqual(axles.map(id => system.train.state(id).speed), before);
console.log(`driveline initial speeds: largest step error ${worst.toExponential(2)}`);

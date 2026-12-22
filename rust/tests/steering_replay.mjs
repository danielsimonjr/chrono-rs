// Replay the chrono_vehicle steering tables of steering-assembly.sh through WebAssembly: ChRackPinion, ChPitmanArm and
// ChRotaryArm read with ReadSteeringJSON, mounted on a fixed, tilted chassis at a rotated steering frame, then 160 steps
// of 1 ms with a ramping steering input and a force at a point of the steering link. The native test (steering_replay.rs)
// also checks the joints and the inertia; the browser API reports the body states, which this file compares.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShaftCoupledSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const [ASSEMBLY, DT] = [1e-12, 1e-3];
// Declared before the comparison: the bounds of the native replay of each family.
const bounds = {
    rack: { position: 1e-11, velocity: 1e-9 },
    pitman: { position: 2e-6, velocity: 3e-3 },
    rotary: { position: 2e-6, velocity: 3e-3 },
};
const LOADS = [0, 400, -250, 600];
const MOUNT = [0.9, 0.1, -0.05], MOUNT_ANGLE = 0.2;

const families = {
    rack: ["generic/steering/RackPinion.json", "hmmwv/steering/HMMWV_RackPinion.json", "citybus/steering/CityBus_RackPinion.json",
        "sedan/steering/Sedan_RackPinion.json", "audi/json/audi_RackPinion.json", "gator/json/Gator_RackPinion.json",
        "VW_microbus/json/van_RackPinion.json"],
    pitman: ["generic/steering/PitmanArm.json", "hmmwv/steering/HMMWV_PitmanArm.json", "Nissan_Patrol/json/suv_PitmanArm.json",
        "Polaris/Polaris_PitmanArm.json", "fmi/wheeled_vehicle/PitmanArm.json"],
    rotary: ["MAN/steering/MAN_10t_RotaryArm2.json", "MAN/steering/MAN_5t_RotaryArm.json", "citybus/steering/CityBus_RotaryArm.json",
        "duro/steering/duro_steering.json", "gclass/steering/G500_RotaryArm.json", "mtv/steering/FMTV_RotaryArm.json",
        "uaz/steering/UAZ469_RotaryArm.json", "uaz/steering/UAZBUS_RotaryArm.json"],
};
const tables = { rack: "steering-rack.csv", pitman: "steering-pitman.csv", rotary: "steering-rotary.csv" };
const adders = { rack: "addSteering", pitman: "addPitmanArm", rotary: "addRotaryArm" };

const qmul = (a, b) => [
    a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3], a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
    a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1], a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0]];
const qaxis = (axis, angle) => [Math.cos(angle / 2), ...axis.map(v => v * Math.sin(angle / 2))];
const qconj = q => [q[0], -q[1], -q[2], -q[3]];
const qrot = (q, v) => qmul(qmul(q, [0, ...v]), qconj(q)).slice(1);
const rotationError = (a, b) => {
    const d = qmul(a, qconj(b));
    return 2 * Math.hypot(d[1], d[2], d[3]);
};
const norm = v => Math.hypot(...v);
const sub = (a, b) => a.map((x, i) => x - b[i]);
const position = [0.7, -0.4, 0.3];
const orientation = qmul(qmul(qaxis([0, 0, 1], 0.4), qaxis([0, 1, 0], -0.05)), qaxis([1, 0, 0], 0.05));
const mountRotation = qaxis([0, 0, 1], MOUNT_ANGLE);

const worst = {};
let context = "";
function check(name, error, tolerance) {
    assert.ok(error <= tolerance, `${context}: ${name}: error ${error} above ${tolerance}`);
    worst[name] = Math.max(worst[name] ?? 0, error);
}

// The steering input of step k (1 to 40) of a phase: the ramp, hold, full lock and return of the generator.
function inputAt(phase, k) {
    const f = k / 40;
    return [0.5 * f, 0.5, 0.5 - 1.5 * f, -1 + f][phase];
}

async function stand(family, file) {
    const json = await readFile(new URL("../../data/vehicle/" + file, import.meta.url), "utf8");
    const system = await createShaftCoupledSystem(module, [0, 0, -9.81]);
    const { world } = system;
    world.setJointSolver("bb");
    const chassis = world.addBody({ mass: 2000, position, fixed: true });
    world.setOrientation(chassis, orientation);
    const steering = world[adders[family]](chassis, json, MOUNT, mountRotation);
    // Chrono clamps the correction of a constraint error at 0.6 m/s.
    if (family === "rack") world.setRackSpeedLimit(steering.actuator, 0.6);
    const ids = family === "pitman" ? [steering.link, steering.arm] : [steering.link];
    // The frame of each Rust body differs from the Chrono frame by a constant rotation (principal axes of the inertia).
    const chrono = qmul(orientation, mountRotation);
    const offsets = ids.map(id => qmul(qconj(world.state(id).orientation), chrono));
    return { system, world, steering, ids, offsets, family };
}

function compareSample(row, { world, ids, offsets, family }, position_tolerance) {
    ids.forEach((id, k) => {
        const b = row.slice(6 + 13 * k, 19 + 13 * k);
        const s = world.state(id);
        check("body position", norm(sub(s.position, b.slice(0, 3))), position_tolerance);
        check("body rotation", rotationError(qmul(s.orientation, offsets[k]), b.slice(3, 7)), position_tolerance);
        const velocity = Math.max(bounds[family].velocity, position_tolerance);
        check("body velocity", norm(sub(s.velocity, b.slice(7, 10))), velocity);
        check("body angular velocity", norm(sub(s.angularVelocity, b.slice(10, 13))), velocity);
    });
}

async function replay(family, files) {
    const table = (await readFile(new URL(tables[family], import.meta.url), "utf8"))
        .trim().split("\n").map(line => line.split(",").map(Number));
    assert.equal(table.at(-1)[0] + 1, files.length);
    for (const [index, file] of files.entries()) {
        const rows = table.filter(r => r[0] === index);
        const s = await stand(family, file);
        context = file;
        const summary = rows.find(r => r[1] === 0);
        assert.equal(s.ids.length, summary[2], `${file}: bodies`);
        const samples = rows.filter(r => r[1] === 5)[Symbol.iterator]();
        context = `${file} step 0`;
        compareSample(samples.next().value, s, ASSEMBLY);
        for (const [phase, load] of LOADS.entries()) {
            for (let k = 1; k <= 40; k++) {
                const input = inputAt(phase, k);
                s.world.setSteering(s.steering.actuator, input);
                const force = qrot(orientation, [0.2 * load, load, 0.4 * load]);
                const link = s.world.state(s.ids[0]);
                const local = qrot(qmul(link.orientation, s.offsets[0]), [0.05, 0.1, 0.02]);
                s.world.applyForceAt(s.ids[0], force, link.position.map((v, j) => v + local[j]));
                s.system.step(DT);
                if (![1, 10, 40].includes(k)) continue;
                const row = samples.next().value;
                assert.equal(row[4], input);
                assert.equal(row[5], load);
                context = `${file} step ${row[2]} load ${load}`;
                compareSample(row, s, bounds[family].position);
            }
        }
        assert.ok(samples.next().done);
    }
    return table.length;
}

let total = 0;
for (const [family, files] of Object.entries(families)) total += await replay(family, files);
console.log(`Replayed ${total} rows of ${Object.keys(families).length} steering families`);
for (const [name, error] of Object.entries(worst)) console.log(`  ${name}: largest error ${error.toExponential(2)}`);

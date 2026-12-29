// Replay the chrono_vehicle steering tables of steering-assembly.sh through WebAssembly: ChRackPinion, ChPitmanArm and
// ChRotaryArm read with ReadSteeringJSON, and HMMWV_PitmanArmShafts, mounted on a fixed, tilted chassis at a rotated steering frame, then 160 steps
// of 1 ms with a ramping steering input and a force at a point of the steering link. The native test (steering_replay.rs)
// also checks the joints and the inertia; the browser API reports the body states, which this file compares.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShaftCoupledSystem, createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const [ASSEMBLY, DT] = [1e-12, 1e-3];
// Declared before the comparison: the bounds of the native replay.
const bounds = { position: 1e-11, velocity: 1e-9 };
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
    shafts: ["rigid", "compliant"],
};
// The same racks without ChSystem::Update before each step: the actuator loads the residual of the last Update.
families["rack-stale"] = families.rack;
// The columns without that Update. ChShaftsMotorPosition evaluates its residual afresh; the ChLoadBodyForce on the link
// applies the load of the previous step, which only the compliant column feels.
families["shafts-stale"] = families.shafts;
families["shafts-legacy"] = families.shafts;
families["shafts-legacy-stale"] = families.shafts;
const tables = { "shafts-legacy": "steering-shafts-legacy.csv", "shafts-legacy-stale": "steering-shafts-legacy-stale.csv",
    rack: "steering-rack.csv", pitman: "steering-pitman.csv", rotary: "steering-rotary.csv",
    shafts: "steering-shafts.csv", "rack-stale": "steering-rack-stale.csv", "shafts-stale": "steering-shafts-stale.csv" };
const adders = { rack: "addSteering", pitman: "addPitmanArm", rotary: "addRotaryArm", "rack-stale": "addSteering" };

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

async function stand(family, file, standalone) {
    const column = family.startsWith("shafts");
    const path = column ? "hmmwv/steering/HMMWV_PitmanArm.json" : file;
    let json = await readFile(new URL("../../data/vehicle/" + path, import.meta.url), "utf8");
    const create = standalone ? createSystem : createShaftCoupledSystem;
    const system = await create(module, [0, 0, -9.81]);
    const world = standalone ? system : system.world;
    world.setJointSolver("bb");
    const chassis = world.addBody({ mass: 2000, position, fixed: true });
    world.setOrientation(chassis, orientation);
    if (column) {
        // The data file rounds the mass of the class.
        const arm = JSON.parse(json);
        arm["Steering Link"].Mass = 3.6814844109;
        json = JSON.stringify(arm);
    }
    const steering = column
        ? system.addPitmanColumn(chassis, json, { stiffness: file === "rigid" ? null : 360 / Math.PI }, MOUNT, mountRotation)
        : world[adders[family]](chassis, json, MOUNT, mountRotation);
    // Chrono clamps the correction of a constraint error at 0.6 m/s.
    if (family.startsWith("rack")) world.setRackSpeedLimit(steering.actuator, 0.6);
    if (family === "rack-stale") world.setStaleResidual(steering.actuator, true);
    // steering-assembly.sh runs ChSystem::Update between Synchronize and DoStepDynamics: the angle motors load the
    // residual of the new setpoint, so switch off the residual of the last Update, which is the default.
    if (!family.startsWith("rack") && !column) world.setStaleResidual(steering.actuator, false);
    const ids = steering.arm === undefined ? [steering.link] : [steering.link, steering.arm];
    // The frame of each Rust body differs from the Chrono frame by a constant rotation (principal axes of the inertia).
    const chrono = qmul(orientation, mountRotation);
    const offsets = ids.map(id => qmul(qconj(world.state(id).orientation), chrono));
    // Reproduce the old world-space input only for archived traces.
    if (family.startsWith("shafts-legacy")) system.setShaftDirection(steering.coupling, qrot(offsets[1], qrot(chrono, [0, 0, 1])));
    return { system, world, steering, ids, offsets, column };
}

function compareSample(row, { system, world, steering, ids, offsets, column }, position_tolerance) {
    ids.forEach((id, k) => {
        const b = row.slice(6 + 13 * k, 19 + 13 * k);
        const s = world.state(id);
        check("body position", norm(sub(s.position, b.slice(0, 3))), position_tolerance);
        check("body rotation", rotationError(qmul(s.orientation, offsets[k]), b.slice(3, 7)), position_tolerance);
        const velocity = Math.max(bounds.velocity, position_tolerance);
        check("body velocity", norm(sub(s.velocity, b.slice(7, 10))), velocity);
        check("body angular velocity", norm(sub(s.angularVelocity, b.slice(10, 13))), velocity);
    });
    if (!column) return;
    const velocity = Math.max(bounds.velocity, position_tolerance);
    steering.shafts.forEach((id, k) => {
        const s = system.train.state(id);
        check("shaft angle", Math.abs(s.angle - row[35 + k]), position_tolerance);
        check("shaft speed", Math.abs(s.speed - row[39 + k]), velocity);
    });
    const motor = system.train.drivenMotorState(steering.motor);
    check("shaft command", Math.abs(motor.command[0] - row[33]), 1e-14);
    check("shaft motor violation", Math.abs(motor.violation - row[44]), position_tolerance);
}

function compareRack({ world, steering }, row, step) {
    // Checkpoints restore the dynamics but omit link names. Identify the actuator
    // by the same handle after every restore before reading its ASCII record.
    world.setItemName({ kind: "joint", index: steering.actuator }, "rack actuator");
    assert.equal(row.length, 15);
    assert.equal(row[1], step);
    world.openOutput({ format: "ascii" });
    assert.equal(world.writeOutput(step), true);
    const text = world.finishOutput();
    assert.equal(text.match(/^Joint /gm)?.length, 2);
    const joint = text.split(/Joint \d+ 'rack actuator'/);
    assert.equal(joint.length, 2);
    const values = [];
    for (const label of ["REACTION FORCE 1/2:", "REACTION TORQUE 1/2:", "VIOLATIONS:"]) {
        const line = joint[1].split(label)[1].split("\n")[0];
        values.push(...line.trim().split(/\s+/).filter(v => v !== "|").map(Number));
    }
    assert.equal(values.length, 13);
    for (const [i, actual] of values.entries()) {
        const expected = row[i + 2];
        // Six significant digits in the ASCII database. The compiled CSV keeps seventeen.
        const bound = i < 6 ? 2e-6 : i < 12 ? 1e-10 : 1e-12;
        check(i < 6 ? "rack force" : i < 12 ? "rack torque" : "rack violation",
            Math.abs(actual - expected), bound + 5e-6 * Math.abs(expected));
    }
}

async function replay(family, files, outputFile) {
    const output = outputFile ? (await readFile(new URL(outputFile, import.meta.url), "utf8"))
        .trim().split("\n").map(line => line.split(",").map(Number)) : null;
    if (output) assert.equal(output.length, files.length * 13);
    const table = (await readFile(new URL(tables[family], import.meta.url), "utf8"))
        .trim().split("\n").map(line => line.split(",").map(Number));
    assert.equal(table.at(-1)[0] + 1, files.length);
    for (const [index, file] of files.entries()) {
        const rows = table.filter(r => r[0] === index);
        if (family === "shafts" || family === "shafts-stale") {
            for (const row of rows.filter(r => r[1] === 5)) assert.ok(Math.abs(row[42] - row.at(-1)) < 1e-9);
        }
        const s = await stand(family, file, !!output);
        const records = output?.filter(r => r[0] === index)[Symbol.iterator]();
        context = file;
        const summary = rows.find(r => r[1] === 0);
        assert.equal(s.ids.length, summary[2], `${file}: bodies`);
        const samples = rows.filter(r => r[1] === 5)[Symbol.iterator]();
        context = `${file} step 0`;
        compareSample(samples.next().value, s, ASSEMBLY);
        if (records) compareRack(s, records.next().value, 0);
        let previous = 0;
        for (const [phase, load] of LOADS.entries()) {
            for (let k = 1; k <= 40; k++) {
                const input = inputAt(phase, k);
                if (s.column) s.system.setColumnSteering(s.steering, input);
                else s.world.setSteering(s.steering.actuator, input);
                // ChLoad::Update computes the load of the ChLoadBodyForce: without ChSystem::Update before the step the
                // families *-stale apply the load of the previous step.
                const applied = family.endsWith("-stale") ? previous : load;
                previous = load;
                const force = qrot(orientation, [0.2 * applied, applied, 0.4 * applied]);
                const link = s.world.state(s.ids[0]);
                const local = qrot(qmul(link.orientation, s.offsets[0]), [0.05, 0.1, 0.02]);
                s.world.applyForceAt(s.ids[0], force, link.position.map((v, j) => v + local[j]));
                s.system.step(DT);
                // A checkpoint keeps the input of the last Update of a stale rack (drive tag 17): the replay goes on
                // from the restored state.
                if (family.endsWith("-stale")) s.system.restore(s.system.checkpoint());
                if (![1, 10, 40].includes(k)) continue;
                const row = samples.next().value;
                assert.equal(row[4], input);
                assert.equal(row[5], load);
                context = `${file} step ${row[2]} load ${load}`;
                compareSample(row, s, bounds.position);
                if (records) compareRack(s, records.next().value, row[2]);
            }
        }
        assert.ok(samples.next().done);
        if (records) assert.ok(records.next().done);
    }
    return output?.length ?? table.length;
}

let total = 0;
for (const [family, files] of Object.entries(families)) total += await replay(family, files);
// WriteOutput is a standalone system method. Keep the coupled replays above as separate controls.
total += await replay("rack", families.rack, "steering-rack-output.csv");
total += await replay("rack-stale", families["rack-stale"], "steering-rack-stale-output.csv");
console.log(`Replayed ${total} rows of ${Object.keys(families).length} steering families`);
for (const [name, error] of Object.entries(worst)) console.log(`  ${name}: largest error ${error.toExponential(2)}`);

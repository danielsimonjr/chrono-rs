// Compare the two HMMWV front suspensions in separate zero-gravity scenes.
// Apply a direct spindle load to each bare-rim vehicle during a steering sweep.
import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { basename, join } from "node:path";
import { createShaftCoupledSystem } from "./chrono.mjs";
import { steeringLaw } from "./steering-law.mjs";

const bytes = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const read = path => readFile(process.argv[4] ? join(process.argv[4], path)
    : new URL(basename(path), import.meta.url), "utf8");
const parts = {};
for (const name of ["chassis/HMMWV_Chassis", "steering/HMMWV_PitmanArm", "wheel/HMMWV_Wheel",
    "suspension/HMMWV_DoubleWishboneFront", "suspension/HMMWV_DoubleWishboneFront_replica",
    "suspension/HMMWV_DoubleWishboneRear", "brake/HMMWV_BrakeSimple_Front", "brake/HMMWV_BrakeSimple_Rear",
    "driveline/HMMWV_Driveline2WD"]) {
    const key = "hmmwv/" + name + ".json";
    parts[key] = await read(key);
}

async function rig(file) {
    const scene = await createShaftCoupledSystem(bytes);
    scene.world.setJointSolver("bb");
    const json = await read("hmmwv/vehicle/" + file);
    const { front, steering, chassis, driven } = scene.addWheeledVehicle(json, parts);
    assert.deepEqual(driven, [1]);
    // Generic TSDAs follow the JSON order, with both sides of each element
    // together. The stock template has separate spring and shock arrays.
    const shock = front.shocks?.[0] ?? front.springs[2];
    return { scene, front, steering, chassis, shock };
}
function near(actual, expected, tolerance) {
    assert.ok(Math.abs(actual - expected) < tolerance, `expected ${expected}, got ${actual}`);
}
const replica = await rig("HMMWV_Vehicle_replica.json");
const stock = await rig("HMMWV_Vehicle.json");
const { front } = replica;
assert.deepEqual(front.antiroll, front.bodies.slice(4, 6));
near(front.track, 1.82, 1e-12);
near(front.track, stock.front.track, 1e-12);
const reference = [...stock.front.spindles, ...stock.front.uprights, ...stock.front.upper, ...stock.front.lower];
for (const [i, id] of [...front.spindles, ...front.bodies].entries()) {
    const xyz = replica.scene.world.state(id).position;
    const other = stock.scene.world.state(reference[i]).position;
    xyz.forEach((x, j) => near(x, other[j], 1e-12));
}

function advance({ scene, front, steering }, input, load) {
    scene.world.setSteering(steering.actuator, input);
    scene.world.applyForce(front.spindles[0], [0, 0, load]);
    scene.step(0.0002);
}
function sample({ scene: { world }, front, steering, chassis, shock }) {
    near(world.steeringState(steering.actuator).displacement, law.angle, 1e-9);
    // Measure spindle height difference and left wheel heading in chassis axes.
    const [left, right] = front.spindles.map(id => world.pointToLocal(chassis.body, world.state(id).position)[2]);
    const axle = world.directionToWorld(front.spindles[0], [0, 1, 0]);
    const [x, y] = world.directionToLocal(chassis.body, axle);
    const a = world.springState(front.springs[0]), b = world.springState(shock);
    near(b.force, -19015.5692 * b.velocity, 1e-7);
    return [1000 * (left - right), Math.atan2(-x, y) * 180 / Math.PI, 1000 * a.length, a.force, b.force];
}

const law = steeringLaw(-Math.PI / 6, 0.0002);
let replay;
console.log("time_s,input,left_load_N,replica_delta_z_mm,replica_yaw_deg,replica_spring_mm,replica_spring_N," +
    "replica_shock_N,stock_delta_z_mm,stock_yaw_deg,stock_spring_mm,stock_spring_N,stock_shock_N");
for (let i = 0; i <= 120; i++) {
    const input = 0.04 * Math.sin(Math.PI * i / 120) ** 2;
    const load = i > 24 && i <= 90 ? 9000 : 0;
    if (i) {
        advance(replica, input, load);
        advance(stock, input, load);
        law.step(input);
    }
    if (replay) advance(replay, input, load);
    if (i === 48) {
        const saved = replica.scene.checkpoint();
        if (process.argv[3]) await writeFile(process.argv[3], saved, { flag: "wx" });
        replay = { ...replica, scene: await createShaftCoupledSystem(bytes) };
        replay.scene.restore(saved);
    }
    if (i % 3 !== 0) continue;
    const a = sample(replica), b = sample(stock);
    // The replica stores the joint orientations as rounded quaternions.
    const tolerance = [1e-5, 1e-5, 1e-5, 0.01, 0.01];
    a.forEach((x, j) => near(x, b[j], i === 0 ? 1e-7 : tolerance[j]));
    if (i === 0) {
        // Interpolate the preload between the 80 and 100 mm compression knots.
        const length = Math.hypot(7, 33, 244);
        near(a[2], length, 1e-10);
        near(a[3], 31840.681 + (52791.592 - 31840.681) * (339 - length - 80) / 20, 1e-7);
    }
    if (i === 60) assert.ok(a[1] > 0.5);
    if (i === 90) assert.ok(a[0] > 5);
    if (replay) assert.deepEqual(replica.scene.checkpoint(), replay.scene.checkpoint());
    console.log([replica.scene.world.time, input, load, ...a, ...b].map(x => x.toFixed(10)).join(","));
}

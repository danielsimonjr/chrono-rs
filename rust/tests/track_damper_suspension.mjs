// Track damper suspension laws and arm placement, replayed through Wasm from Chrono's functors and Construct.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const TOLERANCE = 1e-12;
const world = await createSystem(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("track-damper-suspension.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const m113 = await readFile(new URL(
    "../../data/vehicle/M113/suspension/M113_TranslationalDamperSuspension_Left.json", import.meta.url), "utf8");
const original = world.checkpoint();
let worst = 0;
function near(actual, expected, context) {
    const error = Math.abs(actual - expected) / Math.max(1, Math.abs(expected));
    worst = Math.max(worst, error);
    assert.ok(error < TOLERANCE, `${context}: ${actual} vs ${expected}`);
}
const rotational = text => text.replaceAll("TranslationalDamperSuspension", "RotationalDamperSuspension");
const curve = kind => `"Curve Data": ${JSON.stringify(rows.filter(r => r[0] === 0 && r[1] === kind).map(r => [r[3], r[4]]))}`;
const shockCoefficient = `"Damping Coefficient":        1e2`;
const springCoefficient = `"Spring Constant":            2.5e4`;
const withRest = text => text.replace(`"Free Angle":                 0`, `"Free Angle": 0.05`);
const json = {
    0: withRest(m113),
    1: withRest(m113.replace(springCoefficient, curve(1))),
    2: rotational(m113).replace(shockCoefficient, `"Damping Coefficient": 500`),
    3: rotational(m113).replace(shockCoefficient, curve(3)),
    4: m113,
    5: m113.replace(shockCoefficient, curve(5)),
};
let laws = 0;
for (const r of rows.filter(r => r[0] === 1)) {
    const [, kind, , , rest, x, v, value] = r;
    const loads = kind < 2 ? world.trackDamperLoads(json[kind], rest + x, 0, 0)
        : kind < 4 ? world.trackDamperLoads(json[kind], 0, v, 0) : world.trackDamperLoads(json[kind], 0, 0, v);
    near(kind < 2 ? loads.springTorque : loads.shock, value, `kind ${kind} x ${x} v ${v}`);
    laws++;
}
assert.equal(laws, 76);

let placements = 0;
const frames = [0, 0];
for (const r of rows.filter(r => r[0] === 2)) {
    const translational = r[1] === 1;
    const text = translational ? m113 : rotational(m113);
    const chassis = { position: r.slice(2, 5), orientation: r.slice(5, 9) };
    const s = world.trackDamperSuspension(text, chassis, r.slice(9, 12));
    const context = `topology ${r[1]} case ${frames[r[1]]++}`;
    assert.equal(s.template, translational ? "TranslationalDamperSuspension" : "RotationalDamperSuspension");
    [...s.arm.position, ...s.arm.orientation].forEach((v, k) => near(v, r[12 + k], `${context} arm ${k}`));
    s.chassisPin.forEach((v, k) => near(v, r[19 + k], `${context} chassis pin`));
    s.wheelPin.forEach((v, k) => near(v, r[22 + k], `${context} wheel pin`));
    s.joint.orientation.forEach((v, k) => near(v, r[25 + k], `${context} joint`));
    if (translational) {
        [...s.shock.chassis, ...s.shock.arm].forEach((v, k) => near(v, r[29 + k], `${context} shock`));
        near(s.shock.length, Math.hypot(...s.shock.chassis.map((v, k) => s.shock.arm[k] - v)), context);
    } else {
        assert.equal(s.shock, null);
    }
    placements++;
}
assert.equal(placements, 40);
console.log(`damper suspension: ${laws} law samples, ${placements} placements, largest relative error ${worst.toExponential(3)}`);

const info = world.trackDamperSuspension(m113, { position: [0, 0, 0], orientation: [1, 0, 0, 0] }, [0, 0, 0]);
assert.deepEqual([info.armMass, info.armInertia, info.restAngle, info.preload], [75.26, [0.37, 0.77, 0.77], 0, -1e4]);
const chassis = { position: [0, 0, 0], orientation: [1, 0, 0, 0] };
for (const bad of ["", "{}", m113.replace("Suspension Arm", "Arm"), m113.replace("75.26", "0"),
    m113.replace("TranslationalDamperSuspension", "Other"), m113.replace(springCoefficient, `"Curve Data": []`)]) {
    assert.throws(() => world.trackDamperSuspension(bad, chassis, [0, 0, 0]));
    assert.throws(() => world.trackDamperLoads(bad, 0));
}
assert.throws(() => world.trackDamperSuspension(m113, chassis, [0, 0, Infinity]));
assert.throws(() => world.trackDamperSuspension(m113, { position: [0, 0, NaN] }, [0, 0, 0]));
assert.throws(() => world.trackDamperSuspension(m113, { orientation: [2, 0, 0, 0] }, [0, 0, 0]));
// An arm along the suspension Y axis has no direction.
assert.throws(() => world.trackDamperSuspension(
    m113.replace(`"Location Wheel":             [0, -0.12, 0]`, `"Location Wheel":             [0.288, 0.5, 0.134]`), chassis, [0, 0, 0]));
assert.throws(() => world.trackDamperLoads(m113, NaN));
assert.deepEqual(world.checkpoint(), original);

// Track idler carrier placement, distance ramp and tensioner force, replayed through Wasm from Chrono's
// DistanceIdlerFunction, spring-damper functors and Construct methods.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const TOLERANCE = 1e-12;
const world = await createSystem(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("track-idler.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const data = name => readFile(new URL(`../../data/vehicle/${name}`, import.meta.url), "utf8");
const translational = await data("M113_RS/idler/M113_DoubleIdler_Translational_Left.json");
const distance = await data("M113_RS/idler/M113_DoubleIdler_Distance_Left.json");
const original = world.checkpoint();
let worst = 0;
function near(actual, expected, context) {
    const error = Math.abs(actual - expected) / Math.max(1, Math.abs(expected));
    worst = Math.max(worst, error);
    assert.ok(error < TOLERANCE, `${context}: ${actual} vs ${expected}`);
}
const curve = kind => `"${kind === 1 ? "Spring" : "Damper"} Curve Data": ${JSON.stringify(
    rows.filter(r => r[0] === 0 && r[1] === kind).map(r => [r[3], r[4]]))}`;
const curved = translational.replace(`"Spring Coefficient": 1e6,`, `${curve(1)},`)
    .replace(`"Damping Coefficient": 1.4e4`, curve(3));

let forces = 0;
for (const r of rows.filter(r => r[0] === 1)) {
    const [, kind, , , , , length, rate, force] = r;
    near(world.trackIdlerTension(kind === 0 ? translational : curved, length, rate), force, `kind ${kind} length ${length} rate ${rate}`);
    forces++;
}
assert.equal(forces, 84);

let ramps = 0;
for (const r of rows.filter(r => r[0] === 3)) {
    near(world.trackIdlerExtension(distance, r[2], r[4]), r[5], `ramp ${r[4]}`);
    ramps++;
}
assert.equal(ramps, 8);

let placements = 0;
const cases = [0, 0];
for (const r of rows.filter(r => r[0] === 2)) {
    const spring = r[1] === 1;
    const text = (spring ? translational : distance).replace(`"Pitch Angle": 0`, `"Pitch Angle": ${r[2]}`);
    const chassis = { position: r.slice(3, 6), orientation: r.slice(6, 10) };
    const s = world.trackIdler(text, chassis, r.slice(10, 13));
    const context = `topology ${r[1]} case ${cases[r[1]]++}`;
    assert.equal(s.template, spring ? "TranslationalIdler" : "DistanceIdler");
    [...s.carrier.position, ...s.carrier.orientation].forEach((v, k) => near(v, r[13 + k], `${context} carrier ${k}`));
    s.joint.position.forEach((v, k) => near(v, r[20 + k], `${context} chassis point`));
    s.wheel.forEach((v, k) => near(v, r[23 + k], `${context} wheel point`));
    s.joint.orientation.forEach((v, k) => near(v, r[26 + k], `${context} joint`));
    s.tensioner.points[0].forEach((v, k) => near(v, r[30 + k], `${context} tensioner first`));
    s.tensioner.points[1].forEach((v, k) => near(v, r[33 + k], `${context} tensioner second`));
    near(s.tensioner.length, r[36], context);
    if (!spring) near(world.trackIdlerExtension(text, s.tensioner.length, 0), r[37], context);
    placements++;
}
assert.deepEqual(cases, [16, 48]);
assert.equal(placements, 64);
console.log(`idler: ${forces} force samples, ${ramps} ramp samples, ${placements} placements, largest relative error ${worst.toExponential(3)}`);

const info = world.trackIdler(translational, { position: [0, 0, 0], orientation: [1, 0, 0, 0] }, [0, 0, 0]);
assert.deepEqual([info.carrierMass, info.carrierInertia, info.pitchAngle], [10, [0.04, 0.04, 0.04], 0]);
assert.deepEqual([info.tensioner.freeLength, info.tensioner.preload], [0.75, 2e4]);
const ramp = world.trackIdler(distance, { position: [0, 0, 0], orientation: [1, 0, 0, 0] }, [0, 0, 0]);
assert.deepEqual([ramp.tensioner.time, ramp.tensioner.distance], [0.3, 0.35]);
const chassis = { position: [0, 0, 0], orientation: [1, 0, 0, 0] };
for (const bad of ["", "{}", translational.replace("TranslationalIdler", "Other"), translational.replace(`"Mass": 10.0`, `"Mass": 0`),
    translational.replace(`"Preload": 2e4,`, ""), curved.replace(`"Damper Curve Data"`, `"Other"`)]) {
    assert.throws(() => world.trackIdler(bad, chassis, [0, 0, 0]));
    assert.throws(() => world.trackIdlerTension(bad, 0.75));
}
// A distance idler has no spring and a translational idler has no actuator.
assert.throws(() => world.trackIdlerTension(distance, 0.75));
assert.throws(() => world.trackIdlerExtension(translational, 0.2, 0.1));
assert.throws(() => world.trackIdler(translational, chassis, [0, 0, Infinity]));
assert.throws(() => world.trackIdler(translational, { position: [0, 0, NaN] }, [0, 0, 0]));
assert.throws(() => world.trackIdler(translational, { orientation: [2, 0, 0, 0] }, [0, 0, 0]));
assert.throws(() => world.trackIdlerTension(translational, NaN));
assert.deepEqual(world.checkpoint(), original);

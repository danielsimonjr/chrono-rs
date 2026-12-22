// Track wheel placement and contact cylinders, replayed through Wasm from Chrono's ChTrackWheel::Initialize
// and the Construct methods of ChDoubleTrackWheel and ChSingleTrackWheel.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const TOLERANCE = 1e-12;
const world = await createSystem(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("track-wheel.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const road = await readFile(new URL(
    "../../data/vehicle/M113/road_wheel/M113_DoubleRoadWheel_Left.json", import.meta.url), "utf8");
const original = world.checkpoint();
let worst = 0;
function near(actual, expected, context) {
    const error = Math.abs(actual - expected) / Math.max(1, Math.abs(expected));
    worst = Math.max(worst, error);
    assert.ok(error < TOLERANCE, `${context}: ${actual} vs ${expected}`);
}
const wheelJson = (double, radius, width, gap) => JSON.stringify({
    Name: "wheel", Type: "TrackWheel", Template: double ? "DoubleTrackWheel" : "SingleTrackWheel",
    Wheel: { Radius: radius, Width: width, ...(double ? { Gap: gap } : {}), Mass: 10, Inertia: [1, 2, 1] },
    "Contact Material": { "Coefficient of Friction": 0.4, "Coefficient of Restitution": 0.75 } });

let wheels = 0, shapes = 0;
for (const [n, r] of rows.entries()) {
    if (r[0] !== 0) continue;
    const double = r[1] === 1;
    const w = world.trackWheel(wheelJson(double, r[2], r[3], r[4]),
        { position: r.slice(5, 8), orientation: r.slice(8, 12) }, r.slice(12, 15));
    const context = `wheel ${wheels}`;
    assert.equal(w.template, double ? "DoubleTrackWheel" : "SingleTrackWheel");
    [...w.wheel.position, ...w.wheel.orientation].forEach((v, k) => near(v, r[15 + k], `${context} pose ${k}`));
    assert.deepEqual(w.joint.position, w.wheel.position);
    w.joint.orientation.forEach((v, k) => near(v, r[22 + k], `${context} joint ${k}`));
    assert.equal(w.cylinders.length, r[26]);
    w.cylinders.forEach((c, i) => {
        const s = rows[n + 1 + i];
        assert.deepEqual([s[0], s[1], s[2], s[3]], [1, r[1], wheels, i]);
        [...c.position, ...c.orientation].forEach((v, k) => near(v, s[11 + k], `${context} shape ${i} world ${k}`));
        near(c.radius, s[18], context);
        near(c.height, s[19], context);
        shapes++;
    });
    wheels++;
}
assert.equal(wheels, 72);
assert.equal(shapes, 120);
console.log(`track wheels: ${wheels} wheels, ${shapes} cylinders, largest relative error ${worst.toExponential(3)}`);

const chassis = { position: [0, 0, 0], orientation: [1, 0, 0, 0] };
const m113 = world.trackWheel(road, chassis, [0, 0, 0]);
assert.deepEqual([m113.radius, m113.width, m113.gap, m113.mass, m113.inertia], [0.305, 0.181, 0.051, 35.56, [1.14, 2.16, 1.14]]);
assert.deepEqual([m113.friction, m113.restitution], [0.4, 0.75]);
assert.equal(m113.cylinders.length, 2);
for (const bad of ["", "{}", road.replace("DoubleTrackWheel", "Other"), road.replace(/"Radius":\s*0.305/, `"Radius": 0`),
    road.replace(/"Gap":\s*0.051/, `"Gap": 0.181`), road.replace("Contact Material", "Material"),
    wheelJson(true, 0.3, 0.18, -0.01), wheelJson(false, 0.3, 0, 0)]) {
    assert.throws(() => world.trackWheel(bad, chassis, [0, 0, 0]));
}
assert.throws(() => world.trackWheel(road, chassis, [0, 0, Infinity]));
assert.throws(() => world.trackWheel(road, { position: [0, 0, NaN] }, [0, 0, 0]));
assert.throws(() => world.trackWheel(road, { orientation: [2, 0, 0, 0] }, [0, 0, 0]));
assert.deepEqual(world.checkpoint(), original);

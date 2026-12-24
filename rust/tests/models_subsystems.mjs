// FMTV_AntirollBarRSD, MTV_Balancer, Generic_AntirollBarRSD and FEDA_AntirollBarRSD against the descriptions that createVehicleModels returns through Wasm:
// the same CSV as models_subsystems.rs. Generator: src/tests/rust/models-subsystems.sh.
// The anti-roll bar is installed by addAntirollBar between two support bodies of a fixed chassis; its two arms,
// with their centers at half the arm length on each side of the bar frame, give the composite of antirollInertia.
// The balancer is placed by placeBalancer on MTV_ChassisRear: each beam takes the beam mass and inertia, the pin
// point and direction and the pitch limits of the class, and the left beam its COM.
// Tolerance, declared before the comparison: 1e-12 relative to max(1, |value|).
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem, createVehicleModels, placeBalancer } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const models = await createVehicleModels(module);
const rows = (await readFile(new URL("models-subsystems.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 4);
let worst = 0, count = 0;
const close = (actual, expected, label) => {
    const error = Math.abs(actual - expected) / Math.max(1, Math.abs(expected));
    worst = Math.max(worst, error);
    assert.ok(error < 1e-12, `${label}: ${actual} against ${expected}`);
    count++;
};

// Variants 0, 2 and 3 (FMTV, Generic, FEDA): arm mass, inertia, length, width, radius, droplink height, spring and
// damping coefficients.
for (const [row, name] of [[0, "FMTV_AntirollBarRSD"], [2, "Generic_AntirollBarRSD"], [3, "FEDA_AntirollBarRSD"]]) {
    const [variant, kind, mass, ix, iy, iz, length] = rows[row];
    assert.deepEqual([variant, kind], [row, 0]);
    const json = models.json(name), d = JSON.parse(json);
    rows[row].slice(2, 12).forEach((x, i) => close([d.Arm.Mass, ...d.Arm.Inertia, d.Arm.Length, d.Arm.Width,
        d.Arm.Radius, d.Droplink.Height, d.RSD["Spring Coefficient"], d.RSD["Damping Coefficient"]][i], x, `bar ${i}`));
    const world = await createSystem(module, [0, 0, 0]);
    const chassis = world.addBody({ fixed: true });
    const supports = [world.addBody({ mass: 1, position: [0, 1, 0] }), world.addBody({ mass: 1, position: [0, -1, 0] })];
    const bar = world.addAntirollBar(chassis, supports, json, [1, 0, 0.5]);
    const c = world.antirollInertia(bar, chassis, [1, 0, 0.5]);
    const offset = mass * length * length / 2;
    close(c.mass, 2 * mass, "bar mass");
    c.com.forEach((x, k) => close(x, 0, `bar com ${k}`));
    [2 * ix + offset, 2 * iy, 2 * iz + offset].forEach((x, k) => close(c.inertia[k][k], x, `bar inertia ${k}`));
}
// Variant 1: beam mass, COM, inertia, size, pin location and direction, maximum pitch.
{
    const [variant, kind, mass, ...v] = rows[1];
    assert.deepEqual([variant, kind], [1, 1]);
    const json = models.json("MTV_Balancer"), d = JSON.parse(json), b = d.Beam;
    [mass, ...v.slice(0, 16)].forEach((x, i) => close([b.Mass, ...b.COM, ...b.Inertia, ...b.Size,
        ...b["Pin Location"], ...b["Pin Direction"], d["Maximum Pitch"]][i], x, `balancer ${i}`));
    assert.ok(v.slice(16).every(x => x === 0));
    const location = [-4.1, 0, 0.3];
    const [left, right] = await placeBalancer(module, models.json("MTV_ChassisRear"), json, { location });
    for (const [side, beam] of [[1, left], [-1, right]]) {
        close(beam.mass, mass, "beam mass");
        beam.inertia.forEach((x, k) => close(x, v[3 + k], `beam inertia ${k}`));
        beam.hingePoint.forEach((x, k) => close(x, location[k] + (k === 1 ? side : 1) * v[9 + k], `hinge ${k}`));
        beam.hingeAxis.forEach((x, k) => close(x, (k === 1 ? side : 1) * v[12 + k], `hinge axis ${k}`));
        close(beam.pitchLimits[0], -v[15], "lower pitch");
        close(beam.pitchLimits[1], v[15], "upper pitch");
    }
    left.position.forEach((x, k) => close(x, location[k] + v[k], `left beam ${k}`));
}
console.log(`${count} values, largest relative error ${worst.toExponential(2)}`);

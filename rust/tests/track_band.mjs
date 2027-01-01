// Band track parts replayed through Wasm from the real Chrono classes: the TrackShoeBandBushing description with the
// tooth arcs, profile points and contact boxes of ChTrackShoeBand, the ChSprocketBand::GetProfile outline and the
// segmented track bending spring. The CSV is the file that the native test reads. Tolerance: 1e-13 relative to
// max(1, |value|); the bending torque is plain arithmetic and compares to 1e-15.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const world = await createSystem(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("track-band.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const SHOE = await readFile(new URL("../../data/vehicle/M113/track_shoe/M113_TrackShoeBandBushing.json", import.meta.url), "utf8");
const SPROCKET = await readFile(new URL("../../data/vehicle/M113/sprocket/M113_SprocketBand_Left.json", import.meta.url), "utf8");

// Replace the number after `key`, searching from `after`.
function replace(text, after, key, value) {
    const start = text.indexOf(after);
    const at = text.indexOf(`"${key}"`, start);
    const colon = text.indexOf(":", at) + 1;
    const begin = colon + text.slice(colon).search(/\S/);
    const end = begin + text.slice(begin).search(/[,\n}]/);
    assert.ok(start >= 0 && at >= 0, key);
    return `${text.slice(0, begin)}${value}${text.slice(end)}`;
}
const shoeText = v => [["Tread", "Tooth Base Length"], ["Tread", "Tooth Tip Length"], ["Tread", "Tooth Height"],
    ["Web", "Thickness"], ["Tread", "Tooth Arc Radius"]]
    .reduce((t, [section, key], i) => replace(t, `"${section}"`, key, v[i]), SHOE);
const sprocketText = v => [["Profile", "Outer Radius"], ["Profile", "Base Width"], ["Profile", "Tip Width"],
    ["Profile", "Tooth Depth"], ["Profile", "Arc Radius"]]
    .reduce((t, [section, key], i) => replace(t, `"${section}"`, key, v[i + 1]),
        replace(SPROCKET, "{", "Number Teeth", v[0]));

let worst = 0;
function near(actual, expected, tolerance, context) {
    const error = Math.abs(actual - expected) / Math.max(1, Math.abs(expected));
    worst = Math.max(worst, error);
    assert.ok(error <= tolerance, `${context}: ${actual} vs ${expected}`);
}
const flat = pieces => pieces.flatMap(p => p.type === "segment"
    ? [0, ...p.start, ...p.end, 0] : [1, ...p.origin, p.radius, p.angle1, p.angle2, Number(p.counterclockwise)]);

const counts = [0, 0, 0];
for (const r of rows) {
    const [group, index] = r;
    const context = `group ${group} case ${index}`;
    counts[group]++;
    if (group === 0) {
        const shoe = world.trackBandShoe(shoeText(r.slice(2, 7)));
        assert.equal(shoe.numbers.length, r.length - 7, context);
        shoe.numbers.forEach((a, k) => near(a, r[7 + k], 1e-13, `${context} number ${k}`));
        assert.equal(shoe.arcs !== null, shoe.numbers[52] === 1);
    } else if (group === 1) {
        let pieces = null;
        try {
            pieces = world.trackBandProfile(sprocketText(r.slice(2, 8)));
        } catch {
            pieces = null;
        }
        assert.equal(pieces !== null, r[8] === 1, `${context}: profile flag`);
        if (pieces) {
            assert.equal(pieces.length, r[9], context);
            const actual = flat(pieces);
            assert.equal(actual.length, r.length - 10, context);
            actual.forEach((a, k) => near(a, r[10 + k], 1e-13, `${context} number ${k}`));
        }
    } else {
        const [, , stiffness, damping, preload, angle, rate, compiled] = r;
        const torque = world.trackBendingTorque(stiffness, damping, preload, angle, rate);
        if (angle >= -Math.PI) near(torque, compiled, 1e-15, context);
        else {
            // Historical rows: before #1038 the C++ wrapped with 2 pi - angle and then subtracted 2 pi: -angle.
            near(compiled, preload + stiffness * angle - damping * rate, 1e-15, context);
            near(torque, preload - stiffness * (angle + 2 * Math.PI) - damping * rate, 1e-15, context);
            assert.ok(Math.abs(torque - compiled) > 1e-6 * Math.max(1, stiffness), `${context}: no defect`);
        }
    }
}
assert.deepEqual(counts, [10, 8, 336]);
console.log(`track band: ${counts} rows, largest relative error ${worst.toExponential(3)}`);

// Rejections.
for (const bad of ["", "{}", SHOE.replace("TrackShoeBandBushing", "TrackShoeBandANCF"), SHOE.replace("Bushing Data", "Bushings"),
    SHOE.replace('"Belt Width": 0.3175', '"Belt Width": 0')]) {
    assert.throws(() => world.trackBandShoe(bad), bad.slice(0, 30));
}
for (const bad of ["{}", SPROCKET.replace("SprocketBand", "SprocketSinglePin"), sprocketText([17, 0.24, 0.6, 0.0133, 0.0402, 0.264])]) {
    assert.throws(() => world.trackBandProfile(bad), bad.slice(0, 30));
}
assert.throws(() => world.trackBendingTorque(-1, 1, 0, 0, 0));
assert.throws(() => world.trackBendingTorque(1, 1, 0, Number.NaN, 0));
assert.equal(world.trackBendingTorque(1000, 10, 5, 0.5, 0), 5 - 500);
console.log("track band: rejections ok");

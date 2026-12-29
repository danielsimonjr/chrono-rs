// Contacts of the band sprocket with a tread through Wasm: the table of the native test (track_band_sprocket.rs), 600
// poses run through the callback that ChSprocketBand registers. Tolerance 1e-12.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const world = await createSystem(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const data = path => readFile(new URL(`../../data/vehicle/${path}`, import.meta.url), "utf8");
const table = async name => (await readFile(new URL(name, import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));

const sprocket = await data("M113/sprocket/M113_SprocketBand_Left.json");
const shoe = await data("M113/track_shoe/M113_TrackShoeBandBushing.json");
for (const compiledQuirks of [false, true]) {
    const rows = await table(compiledQuirks ? "track-band-sprocket-legacy.csv" : "track-band-sprocket.csv");
    const frame = r => ({ position: r.slice(0, 3), rotation: r.slice(3, 7) });
    let worst = 0, count = 0;
    const kinds = {};
    const poses = rows.filter(r => r[0] === 0);
    assert.equal(poses.length, compiledQuirks ? 600 : 601);
    for (const r of poses) {
        const hits = world.bandSprocketContacts(sprocket, shoe, frame(r.slice(2, 9)), frame(r.slice(9, 16)),
            { compiledQuirks });
        const want = rows.filter(c => c[0] === 1 && c[1] === r[1]);
        assert.equal(hits.length, want.length, `case ${r[1]}`);
        hits.forEach((h, i) => {
            kinds[h.feature] = (kinds[h.feature] ?? 0) + 1;
            [...h.pointA, ...h.pointB, ...h.normal, h.distance].forEach((v, k) => {
                worst = Math.max(worst, Math.abs(v - want[i][2 + k]));
            });
        });
        count += hits.length;
    }
    assert.ok(worst <= 1e-12, `${worst}`);
    assert.ok(Object.values(kinds).length === 4 && Object.values(kinds).every(n => n > 50));
    assert.equal(poses.length + count, rows.length);
    console.log(`band sprocket legacy=${compiledQuirks} contacts=${count} worst=${worst}`);
}
// The documented tip starts at the web: a tip 1 mm inside the outer circle between two gear teeth touches by
// 1 mm, and the archived one, 1.612 mm lower, does not.
const half = Math.PI / 17, tip = 0.04004 + 0.019552 / 2, reach = 0.24 - 1e-3 + tip;
const turn = Math.atan2(-Math.cos(half), -Math.sin(half));
const gear = { position: [0, 0, 0], rotation: [1, 0, 0, 0] };
const tread = { position: [reach * Math.cos(half), 0, reach * Math.sin(half)],
    rotation: [Math.cos(turn / 2), 0, Math.sin(turn / 2), 0] };
const find = o => world.bandSprocketContacts(sprocket, shoe, gear, tread, o).find(h => h.feature === "tip");
assert.ok(Math.abs(find().distance + 1e-3) < 1e-13);
assert.equal(find({ compiledQuirks: true }), undefined);
// A side offset beyond the backlash of 20 mm brings the guide pin, unless lateral is off. The pin, 47 mm above the tread
// centre, must lie inside the outer circle, so the tread sits 10 mm deeper.
const deep = reach - 0.01;
const side = { ...tread, position: [deep * Math.cos(half), 0.03, deep * Math.sin(half)] };
assert.ok(world.bandSprocketContacts(sprocket, shoe, gear, side).some(h => h.feature === "guidePin"));
assert.ok(!world.bandSprocketContacts(sprocket, shoe, gear, side, { lateral: false })
    .some(h => h.feature === "guidePin"));
// Rejections: a rotation that is not a unit quaternion, a point that is not finite, another sprocket.
assert.throws(() => world.bandSprocketContacts(sprocket, shoe, { ...gear, rotation: [2, 0, 0, 0] }, tread));
assert.throws(() => world.bandSprocketContacts(sprocket, shoe, gear, { ...tread, position: [0, NaN, 0] }));
const other = await data("M113/sprocket/M113_SprocketDoublePin_Left.json");
assert.throws(() => world.bandSprocketContacts(other, shoe, gear, tread));

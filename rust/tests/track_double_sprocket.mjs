// Gear outline and contacts of a double-pin sprocket, replayed through Wasm from the C++ callback.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const TOLERANCE = 1e-12;
const world = await createSystem(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("track-double-sprocket.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const original = world.checkpoint();
let worst = 0;
function near(actual, expected, context) {
    const error = Math.abs(actual - expected);
    worst = Math.max(worst, error);
    assert.ok(error < TOLERANCE, `${context}: ${actual} vs ${expected}`);
}

const profile = world.doublePinSprocketProfile("m113");
const outline = rows.filter(r => r[0] === 2);
assert.equal(outline.length, 70);
assert.equal(profile.length, 70);
outline.forEach((r, k) => {
    assert.equal(r[1], k);
    const piece = profile[k];
    if (r[2] === 0) {
        assert.equal(piece.type, "segment");
        [...piece.start, ...piece.end].forEach((v, i) => near(v, r[3 + i], `piece ${k}`));
    } else {
        assert.equal(piece.type, "arc");
        [...piece.origin, piece.radius, piece.angle1, piece.angle2]
            .forEach((v, i) => near(v, r[3 + i], `piece ${k}`));
        assert.equal(Number(piece.counterclockwise), r[9]);
    }
});

const features = ["arcLeft", "arcRight", "segmentLeft", "segmentRight", "segmentBottom", "guidePin"];
const totals = Array(6).fill(0);
let zeroGapGuides = 0, lostRightArcs = 0, cases = 0;
const pose = (r, j) => ({ position: r.slice(j, j + 3), orientation: r.slice(j + 3, j + 7) });
for (const r of rows.filter(r => r[0] !== 2)) {
    const shipped = r[0] === 1;
    const shoe = { topology: r[2] === 0 ? "oneConnector" : "twoConnectors", width: 0.2781,
        connectorLength: 0.054, connectorRadius: 0.02, guidePin: [0.045, 0, 0.0375] };
    const bodies = { shoe: pose(r, 11), connectorLeft: pose(r, 18), connectorRight: pose(r, 25) };
    const all = world.doublePinSprocketContacts("m113", shoe, pose(r, 4), bodies, r[3] !== 0);
    const kept = all.filter(h => !shipped || h.feature !== "arcRight");
    assert.equal(kept.length, r[32], `variant ${r[0]} case ${r[1]}`);
    assert.equal(r.length, 33 + 12 * kept.length);
    kept.forEach((hit, j) => {
        const values = [Number(hit.guide), hit.depth, ...hit.normal, ...hit.pointA, ...hit.pointB, hit.effectiveRadius];
        values.forEach((v, k) => near(v, r[33 + 12 * j + k], `variant ${r[0]} case ${r[1]} hit ${j} field ${k}`));
        if (!shipped) {
            totals[features.indexOf(hit.feature)]++;
            if (hit.guide && hit.depth === 0) zeroGapGuides++;
        }
    });
    if (shipped) lostRightArcs += all.length - kept.length;
    else cases++;
}
assert.equal(cases, 530);
assert.deepEqual(totals, [279, 278, 118, 150, 291, 117]);
assert.equal(zeroGapGuides, 2);
assert.equal(lostRightArcs, totals[1]);
console.log(`double-pin sprocket: ${cases} cases, largest error ${worst.toExponential(3)}, features ${totals}`);

// Invalid sprockets, shoes, poses and unknown fields are rejected.
const shoe = "m113", gear = {}, bodies = { shoe: {}, connectorLeft: {} };
assert.ok(Array.isArray(world.doublePinSprocketContacts("m113", shoe, gear, bodies)));
const m113 = { teeth: 10, outerRadius: 0.2715, arcRadius: 0.0223, arcCenterHeight: 0.2371,
    arcCenterOffset: 0.0464, assemblyRadius: 0.242, backlash: 0.02 };
for (const bad of [{ ...m113, teeth: 2 }, { ...m113, arcRadius: -1 }, { ...m113, arcCenterOffset: 0.0223 },
    { ...m113, extra: 1 }, { ...m113, outerRadius: Infinity }, null]) {
    assert.throws(() => world.doublePinSprocketContacts(bad, shoe, gear, bodies));
    assert.throws(() => world.doublePinSprocketProfile(bad));
}
for (const bad of [{ topology: "none", width: 0.2, connectorLength: 0.05, connectorRadius: 0.02, guidePin: [0, 0, 0] },
    { topology: "oneConnector", width: 0.2, connectorLength: 0, connectorRadius: 0.02, guidePin: [0, 0, 0] },
    { topology: "oneConnector", width: 0.2, connectorLength: 0.05, connectorRadius: 0.02, guidePin: [0, 0] }]) {
    assert.throws(() => world.doublePinSprocketContacts("m113", bad, gear, bodies));
}
for (const invalid of [{ position: [0, 0, Infinity] }, { rotation: [2, 0, 0, 0] }, { orientation: [2, 0, 0, 0] }]) {
    assert.throws(() => world.doublePinSprocketContacts("m113", shoe, invalid, bodies));
    assert.throws(() => world.doublePinSprocketContacts("m113", shoe, gear, { ...bodies, shoe: invalid }));
}
assert.throws(() => world.doublePinSprocketContacts("m113", shoe, gear, bodies, 1));
assert.throws(() => world.doublePinSprocketContacts("m113", shoe, gear, { ...bodies, extra: {} }));
assert.deepEqual(world.checkpoint(), original);

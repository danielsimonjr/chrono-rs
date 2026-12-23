// The track test rig drivers replayed through Wasm from the real Chrono classes. The CSV is the file that the
// native test reads. Tolerance: 1e-13 relative to max(1, |value|).
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const world = await createSystem(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const data = path => readFile(new URL(`../../data/vehicle/${path}`, import.meta.url), "utf8");
const INPUTS = ["M113/test_rig/TTR_inputs.dat", "M113/test_rig/TTR_inputs2.dat",
    "M113_RS/test_rig/TTR_inputs.dat", "M113_RS/test_rig/TTR_inputs2.dat"];
const ROADS = ["M113/test_rig/TTR_road.dat", "M113_RS/test_rig/TTR_road.dat"];
const LOCATIONS = [0.655, 1.322, 1.989, 2.656, 3.322];
const rows = (await readFile(new URL("track-rig.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));

// One call to Wasm runs a whole driver: group the rows of each driver, which are consecutive.
const groups = new Map();
for (const r of rows) {
    const key = r[0] === 0 ? `0 ${r[1]} ${r[3]}` : `1 ${r[1]} ${r[3]} ${r[4]}`;
    if (!groups.has(key)) groups.set(key, []);
    groups.get(key).push(r);
}
let worst = 0;
const counts = [0, 0];
for (const [key, list] of groups) {
    const [first] = list;
    const group = first[0], head = group === 0 ? 4 : 5, posts = first[2];
    const times = list.map(r => r[head]);
    const result = group === 0
        ? world.trackRigData(await data(INPUTS[first[1]]), posts, first[3], times)
        : world.trackRigRoad(await data(ROADS[first[1]]), first[3], first[4], LOCATIONS, times,
            { compiledQuirks: true });
    assert.equal(result.length, list.length, key);
    list.forEach((r, i) => {
        counts[group]++;
        const expected = r.slice(head);
        assert.equal(result[i].numbers.length, expected.length, key);
        result[i].numbers.forEach((a, k) => {
            const error = Math.abs(a - expected[k]) / Math.max(1, Math.abs(expected[k]));
            worst = Math.max(worst, error);
            assert.ok(error <= 1e-13, `${key} row ${i} number ${k}: ${a} vs ${expected[k]}`);
        });
    });
}
assert.deepEqual(counts, [160, 192]);
console.log(`track rig: ${counts} rows, largest relative error ${worst.toExponential(3)}`);

// By default a road driver gives the rate of change of the displacement, and zero off the road.
{
    const road = "0 0\n1 1\n2 0\n3 -1\n4 0\n", h = 1e-6;
    const [a, b, c, off] = world.trackRigRoad(road, 2.5, 0, [0.3], [0.5 - h, 0.5, 0.5 + h, 100]);
    const [quirk] = world.trackRigRoad(road, 2.5, 0, [0.3], [0.5], { compiledQuirks: true });
    const rate = (c.numbers[4] - a.numbers[4]) / (2 * h);
    assert.ok(Math.abs(b.numbers[5] - rate) < 1e-8 && Math.abs(rate) > 0.1);
    assert.ok(Math.abs(b.numbers[5] - 2.5 * quirk.numbers[5]) < 1e-14);
    assert.equal(off.numbers[5], 0);
}

// Rejections.
for (const text of ["", "a b c\n", "1 inf 3\n", "0 0 0\n0 1 1\n"]) {
    assert.throws(() => world.trackRigData(text || " ", 1, 0, [0]), JSON.stringify(text));
}
assert.throws(() => world.trackRigData("0 0 0\n1 1 1\n", 1, Number.NaN, [0]));
assert.throws(() => world.trackRigData("0 0 0\n1 1 1\n", 1, 0, [Number.NaN]));
for (const text of ["x y\n", "0 0\n0 1\n", "1 0\n0 1\n", "0 0\n"]) {
    assert.throws(() => world.trackRigRoad(text, 1, 0, [0], [0]), JSON.stringify(text));
}
assert.throws(() => world.trackRigRoad("0 0\n1 1\n", 1, 0, [], [0]));
// One call writes at most 2^20 numbers: one post gives rows of 6 numbers, so 174,762 times are run and one more is
// refused, for the data and the road driver alike.
{
    const most = Math.floor(2 ** 20 / 6);
    const times = Array.from({ length: most + 1 }, (_, i) => i * 1e-4);
    assert.equal(world.trackRigData("0 0 0\n1 1 1\n", 1, 0, times.slice(0, most)).length, most);
    assert.throws(() => world.trackRigData("0 0 0\n1 1 1\n", 1, 0, times), RangeError);
    assert.equal(world.trackRigRoad("0 0\n1 1\n", 1, 0, [0], times.slice(0, most)).length, most);
    assert.throws(() => world.trackRigRoad("0 0\n1 1\n", 1, 0, [0], times), RangeError);
}
console.log("track rig: rejections ok");

// Compare both closed-path seam directions with C++ target, steering and speed PID traces.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createPathSteering, createPid } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("controller-loop.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 130);

function curve(repeat) {
    const points = [
        [12, 0, 0, 12, -5, -.375, 12, 5, .375],
        [0, 9, .75, 6, 9, .75, -6, 9, .75],
        [-12, 0, 0, -12, 5, .375, -12, -5, -.375],
        [0, -9, -.75, -6, -9, -.75, 6, -9, -.75],
    ];
    if (repeat) points.push(points[0]);
    return points.length + " 9\n" + points.map(row => row.join(" ")).join("\n");
}

const config = { closed: true, lookahead: 2.5, gains: [.65, .125, .03125] };
for (const rear of [false, true]) {
    const loop = await createPathSteering(source, curve(rear), { ...config, rear, lookahead: rear ? -2.5 : 2.5 });
    const speed = await createPid(source, .4, .125, .03125);
    // GetOutput without limits, on a copy made through clone().
    const rawSpeed = await speed.clone();
    assert.equal(loop.trackedSegment(), 0);
    const transitions = [];
    let previous = 0;
    let time = 0;
    for (let i = 0; i <= 64; ++i) {
        const row = rows[65 * Number(rear) + i];
        assert.equal(row.length, 25);
        assert.deepEqual(row.slice(0, 4), [+rear, i, +[0, 16, 32, 54].includes(i), time]);
        const pose = { position: row.slice(5, 8), rotation: row.slice(8, 12) };
        if (row[2]) {
            loop.reset(pose);
            speed.reset();
            rawSpeed.reset();
        }
        if (rear ? i === 28 : i === 14 || i === 59) {
            assert.equal(loop.trackedSegment(), previous);
            assert.throws(() => loop.advance(pose, Number.MIN_VALUE), RangeError);
            assert.throws(() => loop.reset({ ...pose, rotation: [0, 0, 0, 0] }), RangeError);
            assert.equal(loop.trackedSegment(), previous);
        }
        const { sentinel, target, error, raw, steering } = loop.advance(pose, row[4]);
        const clipped = speed.updateLimited(row[12], time);
        const unlimited = rawSpeed.update(row[12], time);
        assert.ok(Math.abs(unlimited - row[22]) < 1e-11, `GetOutput at step ${i}: ${unlimited}`);
        const actual = [...sentinel, ...target, error, raw, steering, speed.output(), clipped];
        actual.forEach((value, j) => assert.ok(Math.abs(value - row[13 + j]) < 1e-11,
            [rear, i, j, value, row[13 + j]].join(",")));
        const interval = loop.trackedSegment();
        assert.equal(interval, row[24]);
        if (i && interval !== previous) transitions.push([i, previous, interval]);
        previous = interval;
        time += row[4];
    }
    assert.deepEqual(transitions, rear ? [[28, 0, 3], [60, 3, 2]] :
        [[14, 3, 0], [30, 0, 1], [43, 1, 0], [59, 0, 3]]);
}

// After a discontinuous relocation reset must reseed from the opposite knot.
const loop = await createPathSteering(source, curve(false), config);
const fresh = await createPathSteering(source, curve(true), config);
const rotation = [1, 0, 0, 0];
loop.advance({ position: [9.5, 2, 0], rotation }, .125);
assert.equal(loop.trackedSegment(), 0);
// A clone in the middle of a history goes on as the original and then on its own.
const original = await createPid(source, .4, .125, .03125);
original.update(1, 0);
original.update(.5, .25);
const copy = await original.clone();
assert.deepEqual(copy.terms(), original.terms());
assert.equal(copy.update(-.25, .5), original.update(-.25, .5));
copy.reset();
assert.notDeepEqual(copy.terms(), original.terms());

const distant = { position: [-14.5, -2, 0], rotation };
loop.reset(distant);
fresh.reset(distant);
assert.equal(loop.trackedSegment(), 2);
assert.deepEqual(loop.advance(distant, .125), fresh.advance(distant, .125));

// At exactly 1 mm only the explicit-control constructor adds a segment.
// Both constructors retain the supplied endpoint below the cutoff.
for (const [dy, explicit, spline] of [[.0005, 2, 2], [.001, 3, 2], [.0015, 3, 3]]) {
    const points = [[0, 0, 0], [1, 0, 0], [0, 1, 0], [0, dy, 0]];
    for (const [columns, last] of [[9, explicit], [3, spline]]) {
        const path = "4 " + columns + "\n" +
            points.map(p => (columns === 9 ? [...p, ...p, ...p] : p).join(" ")).join("\n");
        const steer = await createPathSteering(source, path, { closed: true, lookahead: 0 });
        steer.reset({ position: points[3], rotation });
        assert.equal(steer.trackedSegment(), last);
    }
}

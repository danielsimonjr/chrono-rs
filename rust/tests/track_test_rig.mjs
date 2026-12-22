// ChTrackTestRig replayed through Wasm from the real class. The CSV is the file that the native test reads; the
// driver inputs come from the Wasm data and interactive drivers. Tolerance: 1e-12 relative to max(1, |value|).
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const world = await createSystem(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const data = path => readFile(new URL(`../../data/vehicle/${path}`, import.meta.url), "utf8");
const FILES = ["M113/track_assembly/M113_TrackAssemblySinglePin_Left.json",
    "M113/track_assembly/M113_TrackAssemblyDoublePin_Right.json",
    "M113/track_assembly/M113_TrackAssemblySinglePin_Right.json",
    "M113_RS/track_assembly/M113_TrackAssemblySinglePin_Distance_Left.json"];
const rows = (await readFile(new URL("track-test-rig.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));

async function catalog(path, parts = {}) {
    const text = await data(path);
    for (const [, name] of text.matchAll(/"(?:Input File|Idler Wheel Input File|Road Wheel Input File)"\s*:\s*"([^"]+)"/g)) {
        if (!(name in parts)) {
            parts[name] = await data(name);
            await catalog(name, parts);
        }
    }
    return parts;
}

let worst = 0, steps = 0;
const compare = (got, expected, what) => {
    assert.equal(got.length, expected.length, what);
    got.forEach((a, k) => {
        const error = Math.abs(a - expected[k]) / Math.max(1, Math.abs(expected[k]));
        worst = Math.max(worst, error);
        assert.ok(error <= 1e-12, `${what} number ${k}: ${a} vs ${expected[k]}`);
    });
};
for (const c of rows.filter(r => r[0] === 0)) {
    const [, k, file, track, kind, rideHeight, limit, delay, maxTorque, , speed, n] = c;
    const list = rows.filter(r => r[0] === 1 && r[1] === k);
    const times = list.map(r => r[3]);
    // The inputs before the synchronization at a time are those after the previous one.
    let before;
    const zero = { throttle: 0, displacement: Array(n).fill(0), speed: Array(n).fill(0) };
    if (kind === 2) {
        // The rig gives the road driver its post locations; the rig scales the slope that C++ reports.
        const probe = world.trackTestRig(await data(FILES[file]), await catalog(FILES[file]), [],
            { track: track === 1, delay });
        const after = world.trackRigRoad(await data("M113_RS/test_rig/TTR_road.dat"), speed, delay,
            probe.posts.map(p => p.location), times, { compiledQuirks: true });
        before = [zero, ...after.slice(0, -1)];
    } else if (kind === 1) {
        const script = [{ action: 4, count: 10 }, { action: 2, count: 25 }, { action: 0 }, { action: 3, count: 40 }];
        const [state] = world.trackRigInteractive(n, delay, script).slice(-1);
        before = times.map(() => state);
    } else {
        const after = world.trackRigData(await data("M113/test_rig/TTR_inputs.dat"), n, delay, times);
        before = [zero, ...after.slice(0, -1)];
    }
    const result = world.trackTestRig(await data(FILES[file]), await catalog(FILES[file]),
        times.map((time, i) => ({ time, throttle: before[i].throttle, displacement: before[i].displacement,
            speed: before[i].speed })),
        { track: track === 1, rideHeight, limit, delay, maxTorque, compiledQuirks: true });
    compare([result.offset, result.rideHeight, result.postRadius,
        ...result.posts.flatMap(p => [...p.position, p.location])], c.slice(12), `case ${k} layout`);
    result.commands.forEach((cmd, i) => {
        compare([cmd.throttle, cmd.axleLoad, ...cmd.displacement.flatMap((d, j) => [d, cmd.setpoint[j], cmd.setpointSpeed[j]])],
            list[i].slice(4), `case ${k} step ${i}`);
        steps++;
    });
}
assert.equal(steps, 42);
console.log(`track test rig: ${steps} steps, largest relative error ${worst.toExponential(3)}`);

// By default the delay zeroes the throttle; a negative time and a missing part file are rejected.
const json = await data(FILES[2]), parts = await catalog(FILES[2]);
const step = { time: 0.005, throttle: 0.2, displacement: [0, 0, 0, 0, 0], speed: [0, 0, 0, 0, 0] };
const [plain] = world.trackTestRig(json, parts, [step], { delay: 0.01, maxTorque: 4000 }).commands;
assert.equal(plain.throttle, 0);
const [quirk] = world.trackTestRig(json, parts, [step], { delay: 0.01, maxTorque: 4000, compiledQuirks: true }).commands;
assert.ok(Math.abs(quirk.axleLoad + 800) < 1e-9);
assert.throws(() => world.trackTestRig(json, parts, [{ ...step, time: -1 }]));
const some = { ...parts };
delete some[Object.keys(some)[0]];
assert.throws(() => world.trackTestRig(json, some, [step]));
assert.throws(() => world.trackTestRig(json, parts, [step], { delay: -1 }));
console.log("track test rig rejections: ok");

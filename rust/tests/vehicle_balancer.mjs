// Replay vehicle-balancer.csv (ChBalancer placement), vehicle-balancer-inertia.csv
// (composite inertia) and vehicle-balancer-stop.csv through Wasm.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { balancerInertia, placeBalancer, swingBalancer } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const read = name => readFile(new URL(name, import.meta.url), "utf8");
const rows = (await read("vehicle-balancer.csv")).trim().split("\n").map(l => l.split(",").map(Number));
const MTV = await read("../../data/vehicle/mtv/chassis/MTV_Balancer.json");
const FMTV = await read("../../data/vehicle/mtv/chassis/FMTV_Chassis.json");
// Identical to skewed.json of the generator and SKEWED of vehicle_balancer.rs.
const SKEWED = JSON.stringify({
    Name: "Skewed Balancer", Type: "Subchassis", Template: "Balancer",
    Beam: { Mass: 50, COM: [0.05, 0.529, 0.02], Inertia: [0.052, 8.177, 8.208], Size: [1.4, 0.1, 0.05],
        "Pin Location": [0.1, 0.55, -0.05], "Pin Direction": [1, 2, 0.5] },
    "Maximum Pitch": 0.25,
});
// Same bound as the native replay: a few rigid transforms.
const TOL = 1e-12;
const rotate = (q, v) => {
    const [w, x, y, z] = q, [a, b, c] = v;
    const t = [2 * (y * c - z * b), 2 * (z * a - x * c), 2 * (x * b - y * a)];
    return [a + w * t[0] + y * t[2] - z * t[1], b + w * t[1] + z * t[0] - x * t[2], c + w * t[2] + x * t[1] - y * t[0]];
};

let worst = 0, beams = 0;
for (const quirks of [true, false]) {
    for (let r = 0; r < rows.length; r += 2) {
        const [spec, pose, speed] = rows[r];
        const placed = await placeBalancer(module, FMTV, spec === 0 ? MTV : SKEWED, {
            position: rows[r].slice(4, 7), rotation: rows[r].slice(7, 11), speed,
            location: [-4.1, 0, 0.26], compiledQuirks: quirks,
        });
        for (const side of [0, 1]) {
            const row = rows[r + side], b = placed[side];
            const sign = Math.sign(b.rotation.reduce((s, q, i) => s + q * row[14 + i], 0)) || 1;
            const actual = [...b.position, ...b.rotation.map(q => sign * q), b.mass, ...b.inertia, ...b.hingePoint, ...b.pitchLimits];
            const expected = [...row.slice(11, 18), ...row.slice(24, 31), ...row.slice(35, 37)];
            if (quirks || pose === 0) {
                actual.push(...b.hingeAxis);
                expected.push(...rotate(row.slice(31, 35), [0, 0, 1]));
            }
            if (quirks || speed === 0) {
                actual.push(...b.velocity, ...b.angularVelocity);
                expected.push(...row.slice(18, 24));
            } else {
                assert.ok(Math.abs(Math.hypot(...b.velocity) - speed) < 1, "moving beam");
            }
            actual.forEach((a, j) => {
                const err = Math.abs(a - expected[j]);
                assert.ok(err <= TOL, `quirks ${quirks}, row ${r + side}, field ${j}: ${a} vs ${expected[j]}`);
                worst = Math.max(worst, err);
            });
            ++beams;
        }
    }
}
assert.equal(beams, 48);
const location = [-4.1, 0, 0.26];
await assert.rejects(placeBalancer(module, FMTV, MTV.replace('"Maximum Pitch": 0.14', '"Maximum Pitch": 4'), { location }), RangeError);
await assert.rejects(placeBalancer(module, FMTV, MTV, { location: [NaN, 0, 0] }), RangeError);
await assert.rejects(placeBalancer(module, FMTV, MTV, { location, rotation: [0, 0, 0, 0] }), RangeError);
await assert.rejects(placeBalancer(module, FMTV, MTV, { location, rotation: [1, 0, 0, 1] }), RangeError);
console.log(`vehicle-balancer: ${beams} beams, largest error ${worst}`);
// vehicle-balancer-stop.csv: the left beam swung into the LimitRz of Chrono.
// Same bounds as the native replay: 1e-12 for pose, 1e-12 rad/s for the rate.
const stop = (await read("vehicle-balancer-stop.csv")).trim().split("\n").map(l => l.split(",").map(Number));
assert.equal(stop.length, 128);
let stopWorst = 0;
for (const compiledQuirks of [false, true]) {
    for (const [scene, rate] of [[0, 2], [1, -3]]) {
        const expected = stop.filter(r => r[0] === scene);
        const got = await swingBalancer(module, FMTV, MTV, { location, compiledQuirks, rate, steps: 64, step: 1 / 256 });
        got.forEach((g, i) => {
            const r = expected[i];
            const sign = g.rotation.reduce((a, x, k) => a + x * r[2 + k], 0) < 0 ? -1 : 1;
            [...g.rotation.map(x => sign * x), ...g.angularVelocity, ...g.position].forEach((a, k) => {
                const err = Math.abs(a - r[2 + k]);
                assert.ok(err <= 1e-12, `stop ${compiledQuirks} ${scene} step ${i + 1} field ${k}: ${a} vs ${r[2 + k]}`);
                stopWorst = Math.max(stopWorst, err);
            });
        });
    }
}
await assert.rejects(swingBalancer(module, FMTV, MTV, { location, rate: 1, steps: 4097, step: 0.01 }), RangeError);
await assert.rejects(swingBalancer(module, FMTV, MTV, { location, rate: 1, steps: 1, step: 0 }), RangeError);
console.log(`vehicle-balancer-stop: 256 steps, largest error ${stopWorst}`);

// vehicle-balancer-inertia.csv: InitializeInertiaProperties and
// UpdateInertiaProperties on the same placements. Same bound as the native
// replay: sums of products of metre offsets and 50 kg masses.
const inertia = (await read("vehicle-balancer-inertia.csv")).trim().split("\n").map(l => l.split(",").map(Number));
assert.equal(inertia.length, 12);
let inertiaWorst = 0;
for (const compiledQuirks of [false, true]) {
    inertia.forEach((row, i) => {
        assert.deepEqual(row.slice(0, 3), rows[2 * i].slice(0, 3));
    });
    for (const [i, row] of inertia.entries()) {
        const pose = rows[2 * i];
        const got = await balancerInertia(module, FMTV, row[0] === 0 ? MTV : SKEWED, {
            position: pose.slice(4, 7), rotation: pose.slice(7, 11), speed: row[2], location, compiledQuirks,
        });
        const actual = [got.mass, ...got.com, ...got.inertia.flat()];
        assert.equal(actual.length, row.length - 3);
        actual.forEach((a, k) => {
            const err = Math.abs(a - row[3 + k]);
            assert.ok(err <= 1e-11, `inertia ${compiledQuirks} row ${i} field ${k}: ${a} vs ${row[3 + k]}`);
            inertiaWorst = Math.max(inertiaWorst, err);
        });
    }
}
await assert.rejects(balancerInertia(module, FMTV, MTV, { location: [0, Infinity, 0] }), RangeError);
await assert.rejects(balancerInertia(module, FMTV, MTV.replace('"Mass": 50', '"Mass": -50'), { location }), RangeError);
// The raw export on one instance: repeated calls keep the memory bounded,
// and a text without the NUL separator is rejected.
{
    const raw = (await WebAssembly.instantiate(module, {})).exports;
    const fill = text => {
        const b = Buffer.from(text);
        const p = raw.input_buffer(b.length);
        new Uint8Array(raw.memory.buffer, p, b.length).set(b);
    };
    fill(`${FMTV}\0${MTV}`);
    const call = () => raw.balancer_inertia(0, 0, 0, 1, 0, 0, 0, 0, ...location, false);
    assert.equal(call(), 13);
    const start = raw.memory.buffer.byteLength;
    for (let i = 0; i < 200; ++i) assert.equal(call(), 13);
    assert.equal(raw.memory.buffer.byteLength, start);
    assert.ok(start <= 96 * 2 ** 20, `${start} bytes`);
    // A rotation that is not a unit quaternion is rejected, not normalized,
    // by both exports.
    for (const q of [[2, 0, 0, 0], [1 + 2e-9, 0, 0, 0], [0, 0, 0, 0]]) {
        assert.equal(raw.balancer_inertia(0, 0, 0, ...q, 0, ...location, false), 0, `${q}`);
        assert.equal(raw.balancer_place(0, 0, 0, ...q, 0, ...location, false), 0, `${q}`);
    }
    // An accepted text padded with 8 MiB of blanks needs about its own size.
    fill(`${FMTV}\0${MTV.replace("{", "{" + " ".repeat(8 << 20))}`);
    assert.equal(call(), 13);
    assert.ok(raw.memory.buffer.byteLength <= start + (10 << 20), `${raw.memory.buffer.byteLength} bytes`);
    fill(FMTV);
    assert.equal(call(), 0);
}
console.log(`vehicle-balancer-inertia: 12 placements, largest error ${inertiaWorst}`);

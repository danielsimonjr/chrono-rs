import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createCopter } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("robot-copter.csv", import.meta.url), "utf8")).trim().split("\n").map(l => l.split(",").map(Number));
const hexy = await createCopter(module, {
    position: [0.25, -0.5, 3], drag: { coefficient: 0.5, surface: 0.4 },
    air: { initialAltitude: 100, groundTemperature: 290, temperature: 290 },
});
const sign = (q, ref) => q.reduce((d, v, i) => d + v * ref[i], 0) < 0 ? q.map(v => -v) : q;
let worst = 0;
// Tolerance 1e-11 relative to the larger of one and the expected value: one ulp of the pressure (1e5 Pa) is 1.5e-11.
const near = (name, actual, expected) => {
    assert.equal(actual.length, expected.length, name);
    actual.forEach((v, i) => {
        worst = Math.max(worst, Math.abs(v - expected[i]));
        assert.ok(Math.abs(v - expected[i]) < 1e-11 * Math.max(1, Math.abs(expected[i])), `${name} field ${i}: ${v} vs ${expected[i]}`);
    });
};
const commands = new Map([
    [1, ["inc", Array(6).fill(0.5)]], [40, ["inc", Array(6).fill(0.125)]], [60, ["inc", [0, 0.0625, 0, 0.0625, 0, 0.0625]]],
    [100, ["inc", [0.125, 0, 0, 0, 0, 0.125]]], [140, ["inc", [0, 0, 0, 0.25, 0.25, 0.25]]],
    [180, ["abs", [1.5, -1.5, 0.5, -0.25, 0, 0.75]]], [200, ["inc", Array(6).fill(0.75)]],
]);
const model = hexy.model();
assert.deepEqual([model.bodies.length, model.motors.length, rows.length], [7, 6, 253]);
for (const [n, v] of rows.entries()) {
    if (v[0] === 0) {
        const b = model.bodies[v[1]];
        near(`body ${n}`, [b.mass, ...b.position, ...b.inertia], [...v.slice(2, 6), ...v.slice(10, 13)]);
        near(`rotation ${n}`, sign(b.rotation, v.slice(6, 10)), v.slice(6, 10));
    } else if (v[0] === 1) {
        const m = model.motors[v[1]];
        near(`motor ${n}`, m.position, v.slice(2, 5));
        near(`motor rotation ${n}`, sign(m.rotation, v.slice(5, 9)), v.slice(5, 9));
    } else {
        const command = commands.get(v[1]);
        if (command) (command[0] === "inc" ? hexy.controlIncremental : hexy.controlAbsolute)(command[1]);
        const p = v[1] === 1 ? null : rows[n - 1];
        const laws = hexy.laws({
            speeds: p ? p.slice(21, 27) : Array(6).fill(0),
            velocity: p ? p.slice(39, 42) : [0, 0, 0], position: p ? p.slice(32, 35) : [0.25, -0.5, 3],
        });
        near(`laws ${n}`, [...laws.fractions, ...laws.thrusts, ...laws.torques, laws.altitude, laws.temperature, laws.pressure,
            laws.density, laws.drag], [...v.slice(3, 21), ...v.slice(27, 32)]);
    }
}
console.log(`robot-copter: ${rows.length} samples, largest error ${worst}`);

// The stepped motion with the compiled quirks (the C++ drag never acts), at the same tolerance: the C++ solver has
// converged (20000 PSOR sweeps change its table by less than 4e-12).
const stepped = await createCopter(module, {
    position: [0.25, -0.5, 3], drag: { coefficient: 0.5, surface: 0.4 },
    air: { initialAltitude: 100, groundTemperature: 290, temperature: 290 }, compiledQuirks: true,
});
worst = 0;
let steps = 0;
for (const [n, v] of rows.entries()) {
    if (v[0] !== 2) continue;
    const command = commands.get(v[1]);
    if (command) (command[0] === "inc" ? stepped.controlIncremental : stepped.controlAbsolute)(command[1]);
    const s = stepped.step(1 / 256);
    near(`stepped time ${n}`, [s.time], [v[2]]);
    near(`stepped rates ${n}`, s.speeds, v.slice(21, 27));
    near(`stepped chassis ${n}`, [...s.chassis.position, ...s.chassis.speed, ...s.chassis.angularVelocity],
        [...v.slice(32, 35), ...v.slice(39, 45)]);
    near(`stepped rotation ${n}`, sign(s.chassis.rotation, v.slice(35, 39)), v.slice(35, 39));
    ++steps;
}
assert.equal(steps, 240);
console.log(`robot-copter stepped: ${steps} steps, largest error ${worst}`);
await assert.rejects(createCopter(module, { compiledQuirks: 1 }), RangeError);

// Stepping advances the time, applies the commands and rejects invalid steps.
const flyer = await createCopter(module, { position: [0, 0, 0] });
flyer.controlAbsolute(Array(6).fill(1));
let state;
for (let i = 0; i < 4; ++i) state = flyer.step(1 / 256);
assert.equal(state.time, 4 / 256);
assert.ok(state.speeds.every(s => Math.abs(s - 4468 / 60 * 2 * Math.PI) < 1e-6));
assert.throws(() => flyer.step(0), RangeError);
assert.throws(() => flyer.controlAbsolute([1, 2]), RangeError);
assert.throws(() => flyer.controlIncremental(Array(6).fill(NaN)), RangeError);
await assert.rejects(createCopter(module, { extra: 1 }), RangeError);
await assert.rejects(createCopter(module, { position: [0, 0] }), RangeError);
await assert.rejects(createCopter(module, { model: { chassisMass: 1 } }), RangeError);

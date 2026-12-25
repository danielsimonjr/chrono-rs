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
assert.deepEqual([model.bodies.length, model.motors.length, rows.length], [7, 6, 276]);
for (const [n, v] of rows.entries()) {
    if (v[0] > 2) continue;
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
console.log(`robot-copter: ${rows.filter(v => v[0] < 3).length} samples, largest error ${worst}`);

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

// The getters before and after the setters. The C++ keeps the ground density (Copter.h:95); the port stores it.
const settings = [{}, { drag: { coefficient: 0.75, surface: 0.375 }, air: { initialAltitude: 250, groundTemperature: 281, groundPressure: 99000 } }];
for (const v of rows.filter(r => r[0] === 3)) {
    const c = await createCopter(module, settings[v[1]]);
    const p = c.parameters();
    near(`getters ${v[1]}`, [p.linearDragCoeff, p.linearDragSurface, p.groundAirPressure, p.groundAirDensity, p.initAltitude,
        p.groundTemperature], v.slice(2));
    c.setGroundAirDensity(1.1);
    assert.equal(c.parameters().groundAirDensity, 1.1);
    assert.throws(() => c.setGroundAirDensity(NaN), RangeError);
    assert.equal(c.parameters().groundAirDensity, 1.1);
    const asCompiled = await createCopter(module, { ...settings[v[1]], compiledQuirks: true });
    asCompiled.setGroundAirDensity(1.1);
    assert.equal(asCompiled.parameters().groundAirDensity, v[5]);
}

// RotateCopter as compiled, then the rigid default.
const matrix = ([x, y, z], angle) => {
    const c = Math.cos(angle), s = Math.sin(angle), t = 1 - c;
    return [[t * x * x + c, t * x * y - s * z, t * x * z + s * y], [t * x * y + s * z, t * y * y + c, t * y * z - s * x],
        [t * x * z - s * y, t * y * z + s * x, t * z * z + c]];
};
const turns = [matrix([0, 0, 1], 0.7), matrix([1, 0, 0], -1.1), matrix([1 / 3, 2 / 3, -2 / 3], 2.5)];
const compiled = await createCopter(module, { position: [0.25, -0.5, 3], compiledQuirks: true });
worst = 0;
let turned;
for (const v of rows.filter(r => r[0] === 4)) {
    if (v[2] === 0) {
        compiled.rotateCopter(turns[v[1]]);
        turned = compiled.model().bodies;
    }
    near(`rotated position ${v[1]} ${v[2]}`, turned[v[2]].position, v.slice(3, 6));
    near(`rotated ${v[1]} ${v[2]}`, sign(turned[v[2]].rotation, v.slice(6, 10)), v.slice(6, 10));
}
console.log(`robot-copter rotate: ${rows.filter(r => r[0] === 4).length} samples, largest error ${worst}`);
const rigid = await createCopter(module, { position: [0.25, -0.5, 3] });
const before = rigid.model().bodies;
rigid.rotateCopter(turns[0]);
rigid.model().bodies.forEach((b, i) => {
    const arm = before[i].position.map((p, k) => p - before[0].position[k]);
    near(`rigid ${i}`, b.position, turns[0].map((row, k) => before[0].position[k] + row.reduce((sum, a, j) => sum + a * arm[j], 0)));
});
assert.throws(() => rigid.rotateCopter([[2, 0, 0], [0, 1, 0], [0, 0, 1]]), RangeError);
assert.throws(() => rigid.rotateCopter([[1, 0, 0], [0, 1, 0]]), RangeError);

// The copter rests on its legs box with the chassis center 0.46 m above the floor.
const landing = await createCopter(module, { position: [0, 0, 0.47] });
landing.addFloor({ height: 0, friction: 0.6 });
landing.addCollisionShapes({ friction: 0.6 });
assert.equal(landing.model().bodies.length, 7);
let rest;
for (let i = 0; i < 128; ++i) rest = landing.step(1 / 256);
assert.ok(Math.abs(rest.chassis.position[2] - 0.46) < 1e-3, `${rest.chassis.position}`);
assert.throws(() => landing.addFloor({ height: NaN }), RangeError);
assert.throws(() => landing.addFloor({ height: 0 }), RangeError); // one floor only
// A custom model has no mesh files unless it names them.
const custom = {
    chassisMass: 1, chassisInertia: [1, 1, 1], positions: [[1, 0, 0]], clockwise: [false],
    propeller: { mass: 0.1, inertia: [0.1, 0.1, 0.1], diameter: 0.5, thrustCoeff: 0.05, powerCoeff: 0.02, maxRpm: 1000 },
};
const bare = await createCopter(module, { model: custom });
assert.deepEqual(bare.meshFilenames(), { chassisMeshFilename: "", propellerMeshFilename: "" });
assert.throws(() => bare.addVisualizationAssets(), RangeError);
assert.throws(() => bare.addCollisionShapes(), RangeError);
const named = await createCopter(module, { model: { ...custom, chassisMesh: "a.obj", propellerMesh: "b.obj" } });
named.addVisualizationAssets();
assert.deepEqual(named.visualShapes().map(s => s.file), ["a.obj", "b.obj"]);

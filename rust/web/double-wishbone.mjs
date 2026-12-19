// HMMWV front suspension with massive control arms, separate springs and shocks.
// Pulse the left spindle upward while the unloaded right suspension extends.
import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { createShaftCoupledSystem } from "./chrono.mjs";

const bytes = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const json = await readFile(process.argv[4] ?? new URL("HMMWV_DoubleWishboneFront.json", import.meta.url), "utf8");
const { Spring, Shock, Tierod, Spindle } = JSON.parse(json);
const system = await createShaftCoupledSystem(bytes, [0, 0, -9.81]);
const { world } = system;
world.setJointSolver("bb");
const chassis = world.addBody({ fixed: true });
const axle = system.addDoubleWishbone(chassis, json);

function near(actual, expected, tolerance) {
    assert.ok(Math.abs(actual - expected) < tolerance, `expected ${expected}, got ${actual}`);
}
near(axle.track, 2 * Spindle.COM[1], 1e-12);

// Chrono's nonlinear spring uses extension for the lookup and returns
// positive force in compression. The two travel stops share the default
// curve in ChForceFunctors.cpp, linear through its first 10 mm.
const stops = [[0, 0], [0.01, 1000], [0.02, 2500], [0.03, 4500],
    [0.04, 7500], [0.05, 12500], [0.06, 125000]];
function interpolate(table, x) {
    if (x <= table[0][0]) return table[0][1];
    for (let i = 1; i < table.length; i++) {
        const [a, fa] = table[i - 1], [b, fb] = table[i];
        if (x <= b) return fa + (fb - fa) * (x - a) / (b - a);
    }
    return table.at(-1)[1];
}
function springForce(length) {
    return -interpolate(Spring["Spring Curve Data"], length - Spring["Free Length"])
        + interpolate(stops, Spring["Minimum Length"] - length)
        - interpolate(stops, length - Spring["Maximum Length"]);
}

// Capture hardpoints in the initial body frames, including the lower arm's
// own orientation. The chassis is fixed at the origin.
function distance(a, b) {
    return Math.hypot(...a.map((v, i) => v - b[i]));
}
const checks = axle.spindles.map((_, side) => {
    const mirror = ([x, y, z]) => [x, side === 0 ? y : -y, z];
    function gauge(spec, body, end) {
        const anchor = mirror(spec["Location Chassis"]);
        const local = world.pointToLocal(body, mirror(spec[end]));
        return () => distance(anchor, world.pointToWorld(body, local));
    }
    const tie = gauge(Tierod, axle.uprights[side], "Location Upright");
    const length = gauge(Spring, axle.lower[side], "Location Arm");
    const damper = gauge(Shock, axle.lower[side], "Location Arm");
    const tieLength = tie();
    return (spring, shock) => {
        near(tie(), tieLength, 1e-5);
        near(spring.length, length(), 1e-9);
        near(shock.length, damper(), 1e-9);
        near(spring.force, springForce(spring.length), 1e-7);
        near(shock.force, -Shock["Damping Coefficient"] * shock.velocity, 1e-7);
    };
});

const dt = 0.00025;
function advance(scene, load) {
    scene.world.applyForce(axle.spindles[0], [0, 0, load]);
    scene.step(dt);
}
let replay;
console.log("time_s,left_load_N,left_z_m,right_z_m,left_spring_m,right_spring_m," +
    "left_spring_N,right_spring_N,left_shock_m_s,right_shock_m_s,left_shock_N,right_shock_N");
for (let i = 0; i <= 320; i++) {
    const load = i > 80 && i <= 240 ? 6000 : 0;
    if (i) advance(system, load);
    if (replay) advance(replay, load);
    if (i === 120) {
        const checkpoint = system.checkpoint();
        if (process.argv[3]) await writeFile(process.argv[3], checkpoint, { flag: "wx" });
        replay = await createShaftCoupledSystem(bytes);
        replay.restore(checkpoint);
    }
    if (i % 4 !== 0) continue;
    const [left, right] = axle.spindles.map(id => world.state(id).position[2]);
    const [a, b] = axle.springs.map(id => world.springState(id));
    const [c, d] = axle.shocks.map(id => world.springState(id));
    checks[0](a, c);
    checks[1](b, d);
    if (i <= 80) near(left, right, 1e-6);
    if (i === 240) {
        assert.ok(left > right + 0.001);
        assert.ok(a.length < b.length && a.force > b.force);
    }
    if (replay) assert.deepEqual(replay.checkpoint(), system.checkpoint());
    console.log([i * dt, load, left, right, a.length, b.length, a.force, b.force,
        c.velocity, d.velocity, c.force, d.force].map(x => x.toFixed(10)).join(","));
}

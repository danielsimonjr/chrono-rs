// Reduced HMMWV front suspension on a fixed chassis. Apply a short upward
// load to the left spindle while the right side settles under gravity.
import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { createShaftCoupledSystem } from "./chrono.mjs";

const bytes = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const json = await readFile(process.argv[4] ?? new URL("HMMWV_DoubleWishboneReducedFront.json", import.meta.url), "utf8");
const spec = JSON.parse(json);
const system = await createShaftCoupledSystem(bytes, [0, 0, -9.81]);
const { world } = system;
world.setJointSolver("bb");
const chassis = world.addBody({ fixed: true });
const axle = system.addReducedAxle(chassis, json);
assert.deepEqual(axle.rods.map(side => side.length), [5, 5]);
const delta = (a, b) => a.map((v, i) => v - b[i]);
const norm = v => Math.hypot(...v);
function near(actual, expected, tolerance) {
    assert.ok(Math.abs(actual - expected) < tolerance, `expected ${expected}, got ${actual}`);
}
near(axle.track, 1.82, 1e-12);

// ChDoubleWishboneReduced represents each arm with two rods. Measure the
// five lengths from the JSON hardpoints independently of the solver.
const rods = [];
for (const name of ["Upper Control Arm", "Lower Control Arm"]) {
    const arm = spec[name];
    for (const end of ["Front", "Back"]) {
        rods.push([arm["Location Chassis " + end], arm["Location Upright"]]);
    }
}
rods.push([spec.Tierod["Location Chassis"], spec.Tierod["Location Upright"]]);
function checkSide(j, shock) {
    const mirror = ([x, y, z]) => [x, j === 0 ? y : -y, z];
    const point = p => world.pointToWorld(axle.uprights[j], mirror(delta(p, spec.Upright.COM)));
    for (const [a, b] of rods) near(norm(delta(point(b), mirror(a))), norm(delta(b, a)), 2e-6);
    const s = spec.Shock;
    near(shock.length, norm(delta(point(s["Location Upright"]), mirror(s["Location Chassis"]))), 1e-9);
    near(shock.force, s["Spring Coefficient"] * (s["Free Length"] - shock.length)
        - s["Damping Coefficient"] * shock.velocity, 1e-7);
}

const dt = 0.00025;
function advance(scene, load) {
    scene.world.applyForce(axle.spindles[0], [0, 0, load]);
    scene.step(dt);
}
let replay;
console.log("time_s,left_load_N,left_z_m,right_z_m,left_length_m,right_length_m,left_rate_m_s,right_rate_m_s,left_force_N,right_force_N");
for (let i = 0; i <= 320; i++) {
    const load = i > 80 && i <= 240 ? 2000 : 0;
    if (i > 0) advance(system, load);
    if (replay) advance(replay, load);
    if (i === 120) {
        const checkpoint = system.checkpoint();
        if (process.argv[3]) await writeFile(process.argv[3], checkpoint, { flag: "wx" });
        replay = await createShaftCoupledSystem(bytes);
        replay.restore(checkpoint);
    }
    if (i % 4 !== 0) continue;
    const [left, right] = axle.spindles.map(id => world.state(id).position[2]);
    const [a, b] = axle.shocks.map(id => world.springState(id));
    checkSide(0, a);
    checkSide(1, b);
    if (i <= 80) near(left, right, 1e-7);
    if (i === 240) {
        assert.ok(left > right + 0.0005);
        assert.ok(a.length < b.length);
    }
    if (replay) {
        for (const id of axle.shocks) assert.deepEqual(replay.world.springState(id), world.springState(id));
    }
    console.log([i * dt, load, left, right, a.length, b.length, a.velocity, b.velocity, a.force, b.force]
        .map(value => value.toFixed(10)).join(","));
}

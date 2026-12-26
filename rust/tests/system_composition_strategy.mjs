// ChSystem::SetMaterialCompositionStrategy through Wasm, as system_composition_strategy.rs: the scenes of
// system-composition-strategy.csv to 3e-12 absolute.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("system-composition-strategy.csv", import.meta.url), "utf8")).trim().split("\n")
    .map(l => l.split(",").map(Number));
assert.equal(rows.length, 732);
const NAMES = ["min", "max", "sum", "mean"];
async function scene(kind) {
    const world = await createSystem(module, [0, 0, -9.81]);
    if (kind === 0) {
        world.setNsc({ bounceThreshold: 10 });
        world.setJointSolver("chrono-psor");
        world.setChronoPsorSettings({ maxIterations: 50, tolerance: 0 });
    } else world.setSmc({ useMaterialProperties: kind === 2, adhesion: kind === 1 ? "dmt" : "constant" });
    const ball = world.addBody({ mass: 2, inertia: [0.2, 0.2, 0.2], radius: 0.5, position: [0, 0, 0.499] });
    world.setVelocity(ball, [1, 0.3, -1]);
    world.setAngularVelocity(ball, [0.5, 1, 3]);
    const floor = world.addBody({ mass: 4e5, box: [20, 20, 1], position: [0, 0, -0.5], fixed: true });
    for (const [i, body] of [ball, floor].entries()) {
        // C++ holds the coefficients in single precision.
        const pick = (...pair) => Math.fround(pair[i]);
        world.setMaterial(body, { friction: pick(0.3, 0.1), restitution: pick(0.4, 0.2) });
        world.setContactResistance(body, { rolling: pick(0.01, 0.02), spinning: pick(0.03, 0.004) });
        world.setContactCompliance(body, { normal: pick(3e-5, 1e-5), tangential: pick(1e-6, 4e-6), damping: pick(0.05, 0.02) });
        world.setCohesionImpulse(body, pick(0.002, 0.001));
        world.setSmcMaterial(body, { kn: pick(1e4, 3e4), kt: pick(2e4, 1e4), gn: pick(90, 40), gt: pick(20, 50),
            adhesion: pick(1, 3), adhesionDmt: pick(9, 5) });
        world.setHertzMaterial(body, { young: pick(5e5, 2e5), poisson: pick(0.2, 0.3) });
    }
    return world;
}
const FIELDS = Object.keys((await scene(0)).combineCoefficients(1, 1));
assert.equal(FIELDS.length, 8);
const all = law => Object.fromEntries(FIELDS.map(k => [k, law]));
let largest = 0;
for (let at = 0; at < rows.length; at += 61) {
    const [kind, laws] = rows[at], world = await scene(kind);
    if (laws > 0) world.setMaterialCompositionStrategy(all(NAMES[laws]));
    for (const row of rows.slice(at, at + 60)) {
        world.step(1e-3);
        const s = world.state(0), [w, x, y, z] = s.orientation, v = s.angularVelocity;
        // The angular velocity in the axes of the body.
        const t = [2 * (z * v[1] - y * v[2]), 2 * (x * v[2] - z * v[0]), 2 * (y * v[0] - x * v[1])];
        const spin = [v[0] + w * t[0] - y * t[2] + z * t[1], v[1] + w * t[1] - z * t[0] + x * t[2], v[2] + w * t[2] - x * t[1] + y * t[0]];
        [...s.position, ...s.orientation, ...s.velocity, ...spin].forEach((own, i) => {
            largest = Math.max(largest, Math.abs(own - row[3 + i]));
        });
    }
    assert.deepEqual(Object.values(world.combineCoefficients(2, 3)), rows[at + 60].slice(3));
}
assert.ok(largest <= 3e-12, `${largest}`);
const world = await scene(0);
for (const bad of [{ friction: "product" }, { grip: "min" }, undefined, "max", ["max"]])
    assert.throws(() => world.setMaterialCompositionStrategy(bad), RangeError);
world.setMaterialCompositionStrategy({ friction: "max" });
assert.deepEqual([world.combineCoefficients(2, 3).friction, world.combineCoefficients(2, 3).cohesion], [3, 2]);
world.setMaterialCompositionStrategy(null);
assert.equal(world.combineCoefficients(2, 3).friction, 2);
console.log(`composition strategy: ${rows.length} rows, largest error ${largest}`);

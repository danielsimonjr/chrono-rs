// Replays rust/tests/core-load-modulation.csv (src/tests/rust/core-load-modulation.sh) through setLoadModulation with the
// laws of world.functionLaws(), and checks the checkpoint of an inertia load.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("core-load-modulation.csv", import.meta.url), "utf8")).trim().split("\n")
    .map(line => line.split(",").map(Number));
assert.equal(rows.length, 31);
// The tolerance of core_load_modulation.rs.
const TOLERANCE = 2e-14, DT = 0.01;
const turn = (axis, angle) => {
    const s = Math.sin(angle / 2) / Math.sqrt(axis.reduce((sum, x) => sum + x * x, 0));
    return [Math.cos(angle / 2), ...axis.map(x => x * s)];
};
const motion = (world, id) => {
    const { position, orientation, velocity, angularVelocity } = world.state(id);
    return [position, orientation, velocity, angularVelocity].map(v => Array.from(v));
};
async function scene() {
    const world = await createSystem(module, [0, 0, 0]);
    const bodies = [[2, [0.1, 0.2, 0.3], turn([1, 1, 0], 0.3)], [1.5, [0.05, 0.06, 0.07]],
        [3, [0.5, 0.4, 0.3], turn([1, 1, 1], 0.6)], [1, [1, 1, 1]]].map(([mass, inertia, rotation], i) => {
        const body = world.addBody({ mass, inertia, position: [i, 0, 0], fixed: i === 3 });
        if (rotation) world.setOrientation(body, rotation);
        return body;
    });
    const loads = [
        world.addLoad(bodies[0], { force: [1, -2, 0.5], local: true, point: [0.1, 0.2, -0.3] }),
        world.addLoad(bodies[1], { torque: [0.3, 0.1, -0.2] }),
        world.addLoad(bodies[2], { torque: [0.3, -0.2, 0.5], local: true, reaction: bodies[1], compiledQuirks: true }),
        world.addLoad(bodies[3], { force: [0, 0, 3] }),
    ];
    const laws = world.functionLaws();
    assert.equal(world.functionLaws(), laws);
    const poly = (height, width) => {
        const law = laws.create("POLY345");
        law.setHeight(height);
        law.setWidth(width);
        return law;
    };
    const table = laws.create("INTERP");
    for (const [x, y] of [[0, 1], [0.055, -2], [0.12, 3], [0.2, 0.5]]) table.addPoint(x, y);
    const sine = laws.create("SINE"), ramp = laws.create("RAMP"), product = laws.create("OPERATOR");
    sine.setAmplitude(2); sine.setFrequency(4); sine.setPhase(0.3);
    ramp.setStartVal(1); ramp.setAngularCoeff(3);
    product.setOperationType(2);
    product.setFirstOperandFunction(sine);
    product.setSecondOperandFunction(ramp);
    const rise = poly(2, 0.2);
    [rise, table, product, rise].forEach((law, i) => world.setLoadModulation(loads[i], law));
    return { world, bodies, loads, laws, poly, rise };
}
const { world, bodies, loads, laws, poly, rise } = await scene();
const vectors = () => [world.bodyLoad(loads[0]).value, world.bodyLoad(loads[1]).value, world.bodyLoad(loads[3]).value];
let worst = 0;
rows.forEach((row, step) => {
    if (step > 0) world.step(DT);
    if (step === 16) {
        // The compiled setter runs before this step and acts after it.
        const repeat = laws.create("REPEAT");
        repeat.setRepeatedFunction(poly(4, 0.05));
        repeat.setSliceStart(0);
        repeat.setSliceWidth(0.05);
        world.setLoadModulation(loads[2], repeat);
    }
    const own = [step, world.time, ...vectors().flat(), ...bodies.slice(0, 3).flatMap(b =>
        motion(world, b).flat())];
    assert.equal(own.length, row.length);
    own.forEach((a, i) => {
        const error = Math.abs(a - row[i]) / Math.max(1, Math.abs(row[i]));
        assert.ok(error <= TOLERANCE, `step ${step} value ${i}: ${a} ${row[i]}`);
        worst = Math.max(worst, error);
    });
});

// The load shares its law: a change of the law acts on it. Refused calls keep the load.
rise.setHeight(3);
assert.deepEqual(world.bodyLoad(loads[0]).value, [3, -6, 1.5]);
const other = (await createSystem(module)).functionLaws().create("CONSTANT");
for (const bad of [() => world.setLoadModulation(loads[0], other), () => world.setLoadModulation(9, rise),
    () => world.setLoadModulation(loads[0], { type: "ramp", intercept: 1, slope: NaN }), () => world.setLoadModulation(9, 1),
    () => world.setLoadModulation(-1, 1), () => world.setLoadModulation(loads[0], t => t)]) {
    assert.throws(bad, undefined, String(bad));
    assert.deepEqual(world.bodyLoad(loads[0]).value, [3, -6, 1.5]);
}
// A checkpoint holds the four laws of addLoad alone.
assert.throws(() => world.checkpoint());
loads.forEach(load => world.setLoadModulation(load, 2));
assert.deepEqual(world.bodyLoad(loads[0]).value, [2, -4, 1]);
world.setLoadModulation(loads[1], { type: "ramp", intercept: 1, slope: 10 });
assert.ok(Math.abs(world.bodyLoad(loads[1]).value[0] - 0.3 * 4) < 1e-15);
world.checkpoint();

// ChLoadBodyInertia::SupportsCheckpoint: the restored world moves alike.
{
    const own = await createSystem(module, [0, 0, -9.81]);
    const body = own.addBody({ mass: 2, inertia: [0.1, 0.2, 0.3] });
    own.setAngularVelocity(body, [1, -2, 3]);
    const load = own.addCustomLoad({ kind: "inertia", bodies: [body], offset: [0.05, -0.1, 0.2], mass: 0.7,
        inertiaXX: [0.02, 0.03, 0.04], inertiaXY: [0.002, -0.001, 0.003] });
    assert.equal(own.customLoadSupportsCheckpoint(load), true);
    assert.throws(() => own.customLoadSupportsCheckpoint(load + 1));
    for (let i = 0; i < 5; i++) own.step(DT);
    const saved = own.checkpoint();
    const run = () => {
        for (let i = 0; i < 5; i++) own.step(DT);
        return motion(own, body);
    };
    const first = run();
    own.restore(saved);
    assert.deepEqual(own.checkpoint(), saved);
    assert.deepEqual(run(), first);
    const second = own.addBody({ mass: 1, position: [1, 0, 0] });
    const spring = own.addCustomLoad({ kind: "pairSpring", bodies: [body, second], rest: [1, 0, 0], stiffness: 5, damping: 1 });
    assert.equal(own.customLoadSupportsCheckpoint(spring), false);
    assert.throws(() => own.checkpoint());
}
console.log(`load modulation: ${rows.length} rows, largest error ${worst}`);

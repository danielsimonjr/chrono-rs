// Two moving bodies with offset mass centers. ChLink::GetReaction1 shifts
// the opposite of GetReaction2 between the actual, slightly separated anchors.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("universal-swing.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 65);

const dt = 1 / 1024;
const world = await createSystem(module, [0, 0, 0]);
world.setNsc();
world.setJointSolver("chrono-psor");
world.setChronoPsorSettings({ maxIterations: 50, tolerance: 0 });
const cross = ([a,b,c], [x,y,z]) => [b*z-c*y, c*x-a*z, a*y-b*x];
const add = (a,b) => a.map((x,i) => x + b[i]);
const sub = (a,b) => a.map((x,i) => x - b[i]);
const point = [.5, -.25, 1], drift = [.125, .25, -.0625];
function body(mass, inertia, arm, omega) {
    const id = world.addBody({ mass, position: add(point, arm) });
    world.setInertia(id, inertia);
    world.setVelocity(id, add(drift, cross(omega, arm)));
    world.setAngularVelocity(id, omega);
    return id;
}
const a = body(2, [.5, .625, .375], [.125, .0625, .5], [1.5, 0, 0]);
const b = body(1, [.375, .25, .3125], [-.0625, .125, -.75], [0, -1.25, 0]);
const x = [1, 0, 0], y = [0, 1, 0];
const joint = world.addUniversal(a, b, point, x, y);
for (const id of [joint, joint + 1, -1, .5]) {
    assert.throws(() => world.universalReactions(id), RangeError);
}
function advance(w) {
    w.applyForce(a, [0, 0, 8]);
    w.applyForce(b, [0, 0, -8]);
    w.step(dt);
}
let replay, row = 0;
for (let step = 1; step <= 4096; step++) {
    advance(world);
    const loads = world.universalReactions(joint);
    const [first, second] = loads;
    const gap = sub(second.anchor, first.anchor);
    const legacy = world.universalReaction(joint);
    assert.deepEqual(legacy.force, first.force);
    assert.deepEqual(legacy.torque, second.torque.map(v => -v));
    assert.ok(Math.hypot(...add(first.force, second.force)) < 1e-12);
    const shift = cross(gap, first.force);
    assert.ok(Math.hypot(...sub(add(first.torque, second.torque), shift)) < 1e-12);

    if (step === 2048) {
        replay = await createSystem(module);
        replay.restore(world.checkpoint());
        assert.throws(() => replay.universalReactions(joint), RangeError);
    } else if (replay) {
        advance(replay);
        assert.deepEqual(replay.universalReactions(joint), loads);
    }
    if (step !== 1 && step % 64 !== 0) continue;
    const values = [step, world.time];
    loads.forEach(({ center, anchor, force, torque, centerTorque }, i) => {
        const s = world.state(i);
        assert.deepEqual(center, s.position);
        const expected = add(torque, cross(sub(anchor, center), force));
        assert.ok(Math.hypot(...sub(expected, centerTorque)) < 1e-12);
        values.push(...center, ...s.orientation, ...s.velocity, ...s.angularVelocity,
            ...anchor, ...force, ...torque, ...centerTorque);
    });
    const xa = world.directionToWorld(a, x), yb = world.directionToWorld(b, y);
    values.push(...world.relativeFrame(a, b).orientation, ...gap,
        xa.reduce((sum, v, i) => sum + v * yb[i], 0));
    const expected = rows[row++];
    assert.equal(values.length, expected.length);
    values.forEach((v, i) => {
        let tol = 1e-10;
        if (i < 2) tol = 0;
        if (i >= 18 && i < 21 || i >= 43 && i < 46) tol = 3e-9;
        if (i >= 21 && i < 27 || i >= 46 && i < 52) tol = 1e-9;
        if (i >= 56) tol = 1e-12;
        assert.ok(Math.abs(v - expected[i]) <= tol,
            `step ${step}, field ${i}: ${v} vs ${expected[i]}`);
    });
}
assert.equal(row, rows.length);
const last = world.universalReactions(joint);
world.setOrientation(a, [1, 0, 0, 0]);
world.setOrientation(b, [Math.SQRT1_2, 0, 0, -Math.SQRT1_2]);
assert.throws(() => world.step(dt), RangeError);
assert.deepEqual(world.universalReactions(joint), last);

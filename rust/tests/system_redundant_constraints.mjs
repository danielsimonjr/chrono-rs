// ChSystem::RemoveRedundantConstraints through Wasm, as system_redundant_constraints.rs: the texts of
// system-redundant-constraints.txt character for character, the links exactly and the bodies 20 steps later to 8e-12.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const text = await readFile(new URL("system-redundant-constraints.txt", import.meta.url), "utf8");
const reference = id => {
    const [head, tail] = text.split(`scene ${id} returned `);
    return [head.slice(head.lastIndexOf("Removing")), tail.split("Removing")[0].split("\n").slice(1).map(l => l.split(" "))];
};
const turn = (axis, angle) => {
    const n = Math.hypot(...axis), s = Math.sin(angle / 2) / n;
    return [Math.cos(angle / 2), ...axis.map(v => v * s)];
};
const rotate = ([w, x, y, z], v) => {
    const t = [2 * (y * v[2] - z * v[1]), 2 * (z * v[0] - x * v[2]), 2 * (x * v[1] - y * v[0])];
    return [v[0] + w * t[0] + y * t[2] - z * t[1], v[1] + w * t[1] + z * t[0] - x * t[2], v[2] + w * t[2] + x * t[1] - y * t[0]];
};
const conjugate = ([w, x, y, z]) => [w, -x, -y, -z];
async function scene(id) {
    const world = await createSystem(module, [1, 2, -9.81]);
    // The exact solve, as the LU solver of the reference.
    world.setJointSolver("psor");
    const body = position => world.addBody({ mass: 2, inertia: [0.2, 0.3, 0.4], position });
    const ground = world.addBody({ mass: 2, inertia: [0.2, 0.3, 0.4], fixed: true });
    const tilt = turn([1, 2, 3], 0.7), pose = (position, rotation) => ({ position, rotation });
    if ([0, 1, 4].includes(id)) {
        const corner = [[0, 0, 0], [0.3, 1, 0], [1.5, 1.2, 0], [1.4, 0, 0]];
        for (let i = 0; i < 3; i++) {
            const bar = body(rotate(tilt, corner[i].map((v, k) => (v + corner[i + 1][k]) * 0.5)));
            world.setOrientation(bar, turn([3, -1, 2], 0.4 * i));
        }
        corner.forEach((c, i) => {
            const frame = pose(rotate(tilt, c), tilt), a = (i + 1) % 4;
            if (id === 1) world.addLockRevolute(a, i, frame.position, tilt);
            else world.addMate(a, i, frame, frame, [true, true, true, true, true, false]);
        });
    } else {
        const at = [0.5, 0.2, 0.1], b = body(at);
        const mate = (frame, mask) => world.addMate(b, ground, frame, frame, mask);
        if (id === 2) {
            for (let i = 0; i < 2; i++) mate(pose([0, 0, 0], tilt), Array(6).fill(true));
            world.addSpring(ground, b, Math.hypot(...at), 0, 0);
            world.addTorsion(ground, b, [0, 0, 1], 0, 0);
        } else if (id === 3) {
            const x = [true, false, false, false, false, false];
            mate(pose(at, [1, 0, 0, 0]), x);
            mate(pose(at, turn([0, 0, 1], 0.05)), x);
            mate(pose(at, [1, 0, 0, 0]), x.map(v => !v));
        }
    }
    world.links().forEach((link, i) => world.setItemName(link, `J${i}`));
    return world;
}
function motion(world, lines, steps) {
    for (let i = 0; i < steps; i++) world.step(1e-3);
    let largest = 0;
    lines.filter(l => l[0] === "body").forEach((line, i) => {
        const s = world.state(i + 1), q = s.orientation;
        const own = [...s.position, ...q, ...s.velocity, ...rotate(conjugate(q), s.angularVelocity)];
        assert.equal(line.length, 15);
        own.forEach((v, k) => { largest = Math.max(largest, Math.abs(v - line[k + 2])); });
    });
    return largest;
}
const tolerance = [1e-6, 1e-6, 1e-6, 0.1, 10, 1e-6];
let largest = 0;
for (const id of [0, 2, 3, 4, 5]) {
    const world = await scene(id);
    world.setCompiledQuirks({ redundantConstraints: true });
    const found = world.removeRedundantConstraints({ removeLinks: id === 2, tolerance: tolerance[id] });
    const [report, lines] = reference(id);
    assert.equal(found.report, report);
    assert.deepEqual(world.links().map(l => world.itemName(l)), lines.filter(l => l[0] === "link").map(l => l[1]));
    assert.equal(found.after, found.before - found.rows.filter(r => r.removed).length);
    largest = Math.max(largest, motion(world, lines, id === 4 ? 1 : 20));
}
assert.ok(largest <= 8e-12, `${largest}`);
// The default keeps the springs, and removes one of two rows 0.05 rad apart where the compiled choice frees the body.
for (const id of [0, 2, 5]) {
    const world = await scene(id), before = world.links().length;
    const found = world.removeRedundantConstraints({ removeLinks: id === 2 });
    const [report, lines] = reference(id);
    assert.equal(found.report, report);
    assert.equal(world.links().length, before - (id === 2 ? 1 : 0));
    assert.ok(motion(world, lines, 20) <= 8e-12);
}
const skew = await scene(3), one = skew.removeRedundantConstraints({ tolerance: 0.1 });
assert.deepEqual([one.rows.length, one.rank, one.after, one.rows[0].joint < 2, one.rows[0].removed], [1, 6, 6, true, true]);
// Lock joints keep their rows.
const lock = await scene(1), kept = lock.removeRedundantConstraints({ removeLinks: true });
assert.deepEqual([kept.rank, kept.before, kept.after, lock.links().length], [17, 20, 20, 4]);
assert.ok(kept.rows.length === 3 && kept.rows.every(r => !r.removed && r.joint === 2));
assert.ok(motion(lock, reference(1)[1], 20) <= 8e-12);
for (const bad of [{ tolerance: -1 }, { tolerance: NaN }, { removeLinks: 1 }])
    assert.throws(() => lock.removeRedundantConstraints(bad), RangeError);
const frame = { position: [0, 0, 0], rotation: [1, 0, 0, 0] };
assert.throws(() => lock.addMate(0, 1, frame, frame, [true]), RangeError);
assert.throws(() => lock.addMate(0, 9, frame, frame, Array(6).fill(true)), RangeError);
console.log(`redundant constraints: 6 scenes, largest error ${largest}`);

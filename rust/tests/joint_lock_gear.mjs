// ChLinkLockGear through Wasm: the table of joint_lock_gear.rs. Tolerance 1e-11 relative to the larger of one and the
// expected value, and 1e-9 for the multiplier of the gear row: an impulse divided by the step of 1 ms, so the 1e-12
// agreement of the velocities becomes about 1e-9 there (the gap stays when both solvers run 20000 sweeps).
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
async function loadRows(file, count) {
    const rows = (await readFile(new URL(file, import.meta.url), "utf8")).trim().split("\n")
        .map(l => l.split(",").map(Number));
    assert.equal(rows.length, count);
    return rows;
}
const rows = await loadRows("joint-lock-gear.csv", 880);
const archive = await loadRows("joint-lock-gear-archive.csv", 80);
const id = [1, 0, 0, 0], yTurn = a => [Math.cos(a / 2), 0, Math.sin(a / 2), 0];
const scenes = [
    { x2: [0.6, 0, 0], rot2: id, shaft1: [0, 0, 0.05], w1: 1,
      gear: { ratio: 0.5, pressureAngle: 0.35 } },
    { x2: [0.3, 0.1, 0], rot2: id, shaft1: [0, 0, 0], w1: -0.5,
      gear: { ratio: 0.25, pressureAngle: 0.3, helixAngle: 0.2, epicyclic: true, enforcePhase: true, automaticPhase: true } },
    { x2: [0.4, 0, -0.4], rot2: yTurn(Math.PI / 2), shaft1: [0, 0, 0], w1: 0.3, gear: { ratio: 0.8, pressureAngle: 0.2 } },
    { x2: [0, 0.5, 0], rot2: id, shaft1: [0, 0, 0], w1: 0, gear: { ratio: 1.5, enforcePhase: true, phase: 0.2 } },
    { x2: [0.4, 0, 0.4], rot2: yTurn(-Math.PI / 2), shaft1: [0, 0, 0], w1: 0.3, gear: { ratio: 0.8, pressureAngle: 0.2 } },
    { x2: [0.4, 0, -0.4], rot2: yTurn(Math.PI / 3), shaft1: [0, 0, 0], w1: 0.3,
      gear: { ratio: 2.5, pressureAngle: 0.2, helixAngle: 0.1, epicyclic: true, enforcePhase: true,
          phase: -(2 * Math.PI - 0.3) } },
    { x2: [-0.6, 0.01, 0], rot2: id, shaft1: [0, 0, 0], w1: -3, gear: { ratio: 1, pressureAngle: 0.25 } },
    { x2: [0.6, 0, 0], rot2: id, shaft1: [0, 0, 0], w1: 0, gear: { ratio: 1, pressureAngle: 0.25, enforcePhase: true, phase: -1.2 } },
    { x2: [0.5, 0, -0.1], rot2: yTurn(0.32), shaft1: [0, 0, 0], w1: 0.3, gear: { ratio: 0.8, pressureAngle: 0.2 } },
    { x2: [0.5, 0, 0], rot2: yTurn(0.24), shaft1: [0, 0, 0], w1: 0.3, gear: { ratio: 0.8, pressureAngle: 0.2 } },
    // Before #780 a phase error below -pi made the gear turn the long way.
    { x2: [0.6, 0, 0], rot2: id, shaft1: [0, 0, 0], w1: 0,
      gear: { ratio: 1, pressureAngle: 0.25, enforcePhase: true, phase: 2 * Math.PI - 0.5 } },
];
const rotate = (q, v) => {
    const [w, x, y, z] = q, [a, b, c] = v;
    const t = [2 * (y * c - z * b), 2 * (z * a - x * c), 2 * (x * b - y * a)];
    return [a + w * t[0] + y * t[2] - z * t[1], b + w * t[1] + z * t[0] - x * t[2], c + w * t[2] + x * t[1] - y * t[0]];
};
const sign = (q, ref) => q.reduce((d, v, i) => d + v * ref[i], 0) < 0 ? q.map(v => -v) : q;
let worst = [0, 0];
for (const [k, legacy] of [...scenes.map((_, k) => [k, false]), [10, true]]) {
    const s = scenes[k];
    const world = await createSystem(module, [0, 0, 0]);
    world.setNsc();
    world.setJointSolver("chrono-psor");
    world.setChronoPsorSettings({ maxIterations: 2000, tolerance: 0 });
    const truss = world.addBody({ mass: 1, fixed: true });
    const b1 = world.addBody({ mass: 2 });
    const b2 = world.addBody({ mass: 1, position: s.x2 });
    world.setInertia(b1, [0.2, 0.2, 0.3]);
    world.setInertia(b2, [0.1, 0.1, 0.15]);
    world.setAngularVelocity(b1, [0, 0, s.w1]);
    world.addLockRevolute(b1, truss, [0, 0, 0], id);
    world.addLockRevolute(b2, truss, s.x2, s.rot2);
    const definition = { shaftA: { position: s.shaft1, rotation: id }, shaftB: { position: s.x2, rotation: s.rot2 },
        ...s.gear };
    assert.throws(() => world.addLockGear(b1, b2, { ...definition, ratio: 0 }), RangeError);
    assert.throws(() => world.addLockGear(b1, b2, { ...definition, epicyclic: 1 }), RangeError);
    assert.throws(() => world.addLockGear(b1, b2, { ...definition, extra: 1 }), RangeError);
    assert.throws(() => world.addLockGear(b1, b2, { ...definition, shaftB: definition.shaftA }), RangeError);
    assert.throws(() => world.addLockGear(b1, b2, { ...definition, ratio: 1, epicyclic: true }), RangeError);
    const gear = world.addLockGear(b1, b2, definition);
    assert.equal(gear, 2);
    if (legacy) world.setCompiledQuirks({ gearPhase: true });
    assert.throws(() => world.gearReport(0), RangeError);
    const samples = legacy ? archive : rows.slice(80 * k, 80 * (k + 1));
    for (const [step, v] of samples.entries()) {
        assert.equal(v.length, 35);
        assert.deepEqual(v.slice(0, 2), [k, step + 1]);
        world.applyTorque(b1, [0, 0, v[1] <= 40 ? 2 : -3]);
        world.step(1e-3);
        const r = world.gearReport(gear);
        const actual = [world.time, ...r.rotations, ...r.radii, ...r.markers[0], ...r.markers[1], ...r.axis, ...r.shaftA];
        const expected = [...v.slice(2, 13), ...rotate(v.slice(13, 17), [1, 0, 0]), ...v.slice(17, 20)];
        for (const [i, b] of [b1, b2].entries()) {
            const state = world.state(b), at = 20 + 7 * i;
            actual.push(...sign(state.orientation, v.slice(at, at + 4)), ...state.angularVelocity);
            expected.push(...v.slice(at, at + 7));
        }
        actual.push(world.linkMultipliers(gear)[0]);
        expected.push(v[34]);
        actual.forEach((a, i) => {
            const kind = Number(i === actual.length - 1), e = expected[i];
            const error = Math.abs(a - e) / Math.max(1, Math.abs(e));
            worst[kind] = Math.max(worst[kind], error);
            assert.ok(error < (kind ? 1e-9 : 1e-11), `scene ${k} step ${v[1]} field ${i}: ${a} vs ${e}`);
        });
    }
}
// Without the switch the phase 2 pi - 0.5 is that of -0.5.
const marker = [];
for (const phase of [2 * Math.PI - 0.5, -0.5]) for (const gearPhase of [false, true]) {
    const world = await createSystem(module, [0, 0, 0]);
    const [a, b] = [[0, 0, 0], [0.6, 0, 0]].map(position => world.addBody({ mass: 1, position }));
    const pose = position => ({ position, rotation: id });
    const gear = world.addLockGear(a, b, { shaftA: pose([0, 0, 0]), shaftB: pose([0.6, 0, 0]), ratio: 1, enforcePhase: true, phase });
    world.setCompiledQuirks({ gearPhase });
    marker.push(world.gearReport(gear).markers[0]);
}
const apart = (a, b) => Math.hypot(...a.map((v, i) => v - b[i]));
assert.ok(apart(marker[0], marker[2]) < 1e-12 && apart(marker[1], marker[3]) > 0.1 && apart(marker[2], marker[3]) === 0);
console.log(`joint-lock-gear: ${rows.length} current and ${archive.length} historical samples, largest error ${worst[0]} (multiplier ${worst[1]})`);

// ChLoadCustomMultiple::ComputeJacobian of the four stiff ChLoadsBody bushings through Wasm (bushingJacobians): the
// table and the declared bounds of loads_body_jacobian.rs, Q within 1e-11 relative to the larger of one and its largest
// entry, K and R within 64 eps S L / 1e-8 (S the largest stiffness of the scene, L = 1 m).
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("loads-body-jacobian.csv", import.meta.url), "utf8")).trim().split("\n")
    .map(l => l.split(",").map(Number));
assert.equal(rows.length, 100);
const unit = v => { const n = Math.hypot(...v); return v.map(x => x / n); };
const rotation = (angle, axis) => [Math.cos(angle / 2), ...unit(axis).map(x => Math.sin(angle / 2) * x)];
const multiply = ([a0, a1, a2, a3], [b0, b1, b2, b3]) => [
    a0 * b0 - a1 * b1 - a2 * b2 - a3 * b3, a0 * b1 + a1 * b0 + a2 * b3 - a3 * b2,
    a0 * b2 - a1 * b3 + a2 * b0 + a3 * b1, a0 * b3 + a1 * b2 - a2 * b1 + a3 * b0];
const worst = [0, 0];
for (let scene = 0; scene < 4; scene++) {
    const world = await createSystem(module, [0, 0, 0]);
    const qa = rotation(0.3, [1, 2, 3]), qb = rotation(-0.5, [0, 1, 1]);
    const a = world.addBody({ mass: 2, position: [0.1, 0.2, 0.3] });
    const b = world.addBody({ mass: 3, position: [0.15, 0.18, 0.35] });
    world.setOrientation(a, qa);
    world.setOrientation(b, qb);
    const k = Array.from({ length: 36 }, () => 0), r = Array.from({ length: 36 }, () => 0);
    for (let i = 0; i < 3; i++) [k[7 * i], r[7 * i]] = [[1e4, 2e4, 3e4][i], [10, 20, 30][i]];
    const options = { position: [0.12, 0.2, 0.33], rotation: rotation(0.7, [1, 0, 1]), stiffness: k, damping: r };
    if (scene === 1) {
        for (let i = 0; i < 3; i++) [k[7 * (i + 3)], r[7 * (i + 3)]] = [[300, 400, 500][i], [1, 2, 3][i]];
    } else if (scene === 2) {
        for (let i = 0; i < 6; i++) for (let j = 0; j < 6; j++) {
            k[6 * i + j] = i === j ? 1e4 * (i + 1) : 100 * (i + 1) - 50 * j;
            r[6 * i + j] = i === j ? 10 * (i + 1) : 0.5 * (i - j);
        }
        Object.assign(options, { preload: [1, -2, 3, 0.4, 0.5, -0.6], neutralPosition: [0.001, -0.002, 0.003],
            neutralRotation: rotation(0.01, [0, 0, 1]) });
    } else if (scene === 3) {
        options.yieldForce = [1e3, 1e3, 1e3];
    }
    const bushing = world.addBushing(a, b, options);
    world.setPosition(b, [0.152, 0.179, 0.353]);
    world.setOrientation(b, multiply(rotation(0.02, [1, 1, 0]), qb));
    world.setVelocity(a, [0.1, -0.2, 0.3]);
    world.setAngularVelocity(a, [0.5, 0.1, -0.2]);
    world.setVelocity(b, [-0.3, 0.2, 0.1]);
    world.setAngularVelocity(b, [-0.1, 0.4, 0.3]);
    const stiffness = Math.max(...k.map(Math.abs));
    const bound = 64 * Number.EPSILON * stiffness * 1 / 1e-8;
    const found = world.bushingJacobians(bushing);
    for (const v of rows.filter(v => v[0] === scene)) {
        const [kind, row] = [v[1], v[2]];
        const actual = kind === 0 ? found.q : kind === 1 ? found.stiffness[row] : found.damping[row];
        const scale = kind === 0 ? Math.max(1, ...v.slice(3).map(Math.abs)) : 1;
        actual.forEach((x, j) => {
            const error = Math.abs(x - v[3 + j]) / scale;
            const limit = kind === 0 ? 1e-11 : bound;
            worst[kind === 0 ? 0 : 1] = Math.max(worst[kind === 0 ? 0 : 1], error / (kind === 0 ? 1 : bound));
            assert.ok(error < limit, `scene ${scene} kind ${kind} row ${row} column ${j}: ${x} vs ${v[3 + j]}`);
        });
    }
    assert.throws(() => world.bushingJacobians(bushing + 1), RangeError);
    assert.throws(() => world.bushingJacobians(-1), RangeError);
}
console.log(`loads-body-jacobian: 4 bushings, Q within ${worst[0]} relative, K and R within ${worst[1].toFixed(3)} of the bound`);

{
    const world = await createSystem(module, [0, 0, 0]);
    const bodies = [1, 1].map(mass => world.addBody({ mass, position: [0, 0, 0] }));
    const law = Array(36).fill(0);
    law[0] = law[7] = law[14] = 1;
    const spring = world.addBushing(...bodies, { position: [0, 0, 0], stiffness: law, damping: law, yieldForce: [1, 1, 1] });
    world.setPosition(bodies[0], [2, 0, 0]);
    world.setVelocity(bodies[0], [-0.5, 0, 0]);
    const first = world.bushingJacobians(spring);
    assert.deepEqual([first.q[0], first.q[6]], [-1, 1]);
    assert.ok(first.stiffness[0][0] === 0 && first.damping[0][0] === 0);
    assert.deepEqual(world.bushingJacobians(spring), first);
}

// The attachment is at both body centers, so B's spin contributes neither
// a load nor a derivative of A's force at any distance from the origin.
for (const scale of [0, 1, 10, 1000]) {
    const position = [5, 1.0795, 0.64].map(x => scale * x);
    const world = await createSystem(module, [0, 0, 0]);
    const a = world.addBody({ mass: 1, position });
    const b = world.addBody({ mass: 1, position });
    const qb = rotation(0.7, [0, 1, 0]);
    world.setOrientation(b, qb);
    const damping = Array(36).fill(0);
    damping[0] = damping[7] = damping[14] = 3.5e6;
    const load = world.addBushing(a, b, { position, rotation: qb, stiffness: Array(36).fill(0), damping });
    for (const speed of [0, 1, 100]) {
        world.setAngularVelocityLocal(b, [0.3, -0.6, 0.5].map(x => speed * x));
        const j = world.bushingJacobians(load);
        assert.ok(j.q.every(x => x === 0), `scale=${scale} speed=${speed}`);
        for (let i = 0; i < 3; i++) {
            const row = j.damping[i];
            assert.ok(row.slice(9, 12).every(x => x === 0), `scale=${scale} speed=${speed} row=${i}`);
            assert.ok(Math.abs(row[i] - 3.5e6) < 1e-8);
        }
    }
}

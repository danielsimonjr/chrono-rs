// Bounded replay of the C++ ChSystemNSC sphere impact in peri-fracture.sh.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { fillPeridynamics, createPeridynamics } from "../web/chrono.mjs";

const wasm = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(process.argv[3] ?? new URL("peri-fracture.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 50);
const dt = 0.000025;
const near = (x, y, tol) => assert.ok(Math.abs(x - y) < tol, `${x} vs ${y}`);
const { nodes, horizon, contact } = await fillPeridynamics(wasm, {
    type: "box", lengths: [0.6, 0.36, 0.6], spacing: 0.12, collisionFactor: 0.4,
});
const properties = { nodes, horizon, density: 1000, young: 3e9, damping: 1e-5,
    maxStretch: 0.005, gravity: [0, -9.81, 0] };

for (const [radius, remaining] of [[0.7, 258], [0.2, 297]]) {
    const sim = await createPeridynamics(wasm, {
        ...properties,
        contact: { ...contact, friction: 0, restitution: 0, recovery: 0, compiledQuirks: true,
            projectileEnvelopes: [horizon / 2 - contact.radius, 0.0002] },
        obstacles: [{ type: "sphere", radius, mass: 23000 * 4 * Math.PI * radius ** 3 / 3,
            position: [0, radius + 0.1675, 0], velocity: [0, -40.5, 0] }],
    });
    const alive = new Set();
    let first = null;
    for (let step = 0; step <= 24; ++step) {
        const [r, i, time, surviving, exposed, y, v, centerY, centerV, kinetic, elastic, force, ...codes] = rows.shift();
        assert.equal(r, radius);
        assert.equal(i, step);
        near(sim.state().nodes[42].force[1], force, 1e-5);
        if (step) assert.equal(sim.step(dt), codes.length);
        for (const code of codes) {
            if (step) assert.ok(alive.delete(code));
            else alive.add(code);
        }
        const state = sim.state();
        const current = state.bonds.filter(b => !b.broken).map(b => 75 * b.a + b.b);
        assert.deepEqual(new Set(current), alive);
        assert.equal(alive.size, surviving);
        assert.equal(state.nodes.filter(n => n.boundary).length, exposed);
        if (step === 7) first = time;
        assert.deepEqual(sim.damage(), { intact: surviving, fractured: 426 - surviving, broken: 426 - surviving,
            firstFractureTime: first, firstBreakTime: first });
        if (step === 6 || step === 9) {
            assert.equal(state.pendingFractures, 4);
            const damage = sim.damage(), impacts = sim.impacts(), obstacles = sim.obstacles();
            const loads = new Float64Array(nodes.length * 3);
            loads[0] = 1e200;
            assert.throws(() => sim.step(-dt), RangeError);
            assert.throws(() => sim.step(dt, loads), RangeError);
            assert.deepEqual(sim.damage(), damage);
            assert.deepEqual(sim.impacts(), impacts);
            assert.deepEqual(sim.obstacles(), obstacles);
            assert.deepEqual(sim.state(), state);
        }
        if (step === 10 && radius === 0.7) {
            assert.equal(sim.impacts().filter(hit => hit.penetration < 0).length, 4);
        }
        const [ball] = sim.obstacles();
        near(state.time, time, 1e-16);
        near(ball.position[1], y, 1e-12);
        near(ball.velocity[1], v, 1e-9);
        near(state.nodes[42].position[1], centerY, 1e-12);
        near(state.nodes[42].velocity[1], centerV, 1e-9);
        const energy = state.nodes.reduce((k, n, id) => k + 500 * nodes[id].volume *
            n.velocity.reduce((sum, x) => sum + x * x, 0), 0);
        near(energy, kinetic, 1e-6);
        near(sim.energy().elastic, elastic, 1e-6);
    }
    assert.equal(sim.damage().intact, remaining);
}
for (const projectileEnvelopes of [[1], [0, -1], [NaN, 0], [Number.MAX_VALUE, 0],
    [1e-300, 0], [0, 1e20], [1e19, 1e19], null]) {
    await assert.rejects(createPeridynamics(wasm, {
        ...properties, contact: { ...contact, projectileEnvelopes },
    }), RangeError);
}

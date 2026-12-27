// Replays spring-ode.csv and spring-ode.txt through Wasm with the bound of spring_ode.rs.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const read = name => readFile(new URL(name, import.meta.url), "utf8");
const rows = (await read("spring-ode.csv")).trim().split("\n").map(l => l.split(",").map(Number));
assert.equal(rows.length, 402);
const TOLERANCE = 3e-12;
const laws = [
    { initial: [0.01, -0.02], matrix: [[-20, 5], [3, -40]], input: [[0.1, 0, 2, 0.5], [0, 0, -1, 4]], output: [300, -150], direct: [0, 0, -400, -8] },
    { initial: [0, 0.05], matrix: [[-60, 0], [10, -15]], input: [[0, 0.3, 5, 1], [0.2, -0.1, 0, 2]], output: [-500, 200], direct: [2, 5, -900, -12] },
];
const conjugate = ([w, x, y, z]) => [w, -x, -y, -z];
const rotate = ([w, x, y, z], [a, b, c]) => {
    const t = [2 * (y * c - z * b), 2 * (z * a - x * c), 2 * (x * b - y * a)];
    return [a + w * t[0] + y * t[2] - z * t[1], b + w * t[1] + z * t[0] - x * t[2], c + w * t[2] + x * t[1] - y * t[0]];
};
async function start(scene, ode = true) {
    const world = await createSystem(module, [0, 0, [-9.81, -1.5][scene]]);
    const bodies = [0, 1].map(i => {
        const v = rows[201 * scene].slice(3 + 13 * i);
        const body = world.addBody({
            mass: 1.5 + i, inertia: [0.02, 0.03 + 0.01 * i, 0.05], fixed: scene === 0 && i === 0,
            position: v.slice(0, 3),
        });
        world.setReferenceToWorld(body, { position: v.slice(0, 3), orientation: v.slice(3, 7) });
        if (scene || i) world.setVelocity(body, v.slice(7, 10));
        if (scene || i) world.setAngularVelocity(body, rotate(v.slice(3, 7), v.slice(10, 13)));
        return body;
    });
    const law = JSON.stringify({ "Free Length": 0.9, "Spring Coefficient": 0, "Damping Coefficient": 0 });
    const spring = world.addTsda(...bodies, [0.05, 0.02, -0.04], [-0.03, 0.06, 0.1], law);
    if (ode) world.setSpringOde(spring, laws[scene]);
    return { world, bodies, spring };
}
let worst = 0;
function compare({ world, bodies, spring }, row) {
    const own = [];
    for (const body of bodies) {
        const s = world.state(body);
        own.push(...s.position, ...s.orientation, ...s.velocity, ...rotate(conjugate(s.orientation), s.angularVelocity));
    }
    const { length, velocity, force } = world.springState(spring);
    own.push(...world.springStates(spring), length, velocity, force);
    assert.equal(own.length, row.length - 3);
    own.forEach((value, i) => {
        const expected = row[3 + i], error = Math.abs(value - expected) / Math.max(1, Math.abs(expected));
        assert.ok(error <= TOLERANCE, `scene ${row[0]} step ${row[1]} value ${i}: ${error}`);
        worst = Math.max(worst, error);
    });
}
for (const scene of [0, 1]) {
    const own = await start(scene);
    for (const row of rows.slice(201 * scene, 201 * (scene + 1))) {
        if (row[1]) own.world.step(2e-3);
        compare(own, row);
    }
}
// The checkpoint of C++ and the steps after it.
{
    const text = await read("spring-ode.txt"), own = await start(1);
    own.world.loadSystemCheckpoint(text);
    compare(own, rows[301]);
    const again = await start(1);
    again.world.loadSystemCheckpoint(own.world.saveSystemCheckpoint());
    for (const row of rows.slice(302)) {
        for (const { world } of [own, again]) world.step(2e-3);
        compare(own, row);
        assert.deepEqual(again.world.springStates(again.spring), own.world.springStates(own.spring));
    }
    const without = await start(1, false);
    assert.throws(() => without.world.loadSystemCheckpoint(text));
}
// Bad input leaves the states.
{
    const { world, spring } = await start(1, false);
    assert.deepEqual(world.springStates(spring), []);
    assert.throws(() => world.setSpringStates(spring, [1, 2]));
    const law = laws[1];
    for (const bad of [{ initial: [] }, { matrix: [[1, 2]] }, { input: [[1], [2]] }, { output: [1] }, { direct: [1] },
        { direct: [NaN, 0, 0, 0] }, { initial: Array(65).fill(0) }])
        assert.throws(() => world.setSpringOde(spring, { ...law, ...bad }), undefined, JSON.stringify(bad));
    assert.throws(() => world.setSpringOde(spring + 1, law));
    assert.deepEqual(world.springStates(spring), []);
    world.setSpringOde(spring, law);
    for (const bad of [[1], [1, NaN], [1, 2, 3], []]) assert.throws(() => world.setSpringStates(spring, bad));
    assert.deepEqual(world.springStates(spring), law.initial);
    world.setSpringStates(spring, [0.1, 0.2]);
    assert.deepEqual(world.springStates(spring), [0.1, 0.2]);
    assert.throws(() => world.checkpoint());
}
console.log(`spring-ode: 402 states, largest error ${worst.toExponential(1)}`);

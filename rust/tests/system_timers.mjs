// The timers and the real-time factor of ChSystem through Wasm, as system_timers.rs: the facts of system-timers.csv, and a
// step with a clock against the plain step, bit for bit.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("system-timers.csv", import.meta.url), "utf8")).trim().split("\n").map(l => l.split(",").map(Number));
assert.equal(rows.length, 25);
const h = 1 / 128;
// A clock that goes on by 1 ms from one reading to the next.
let readings = 0;
const clock = () => ++readings;
async function scene(id) {
    const world = await createSystem(module, [0, 0, -10]);
    if (id !== 1) world.setNsc();
    const contact = [0, 1, 4].includes(id);
    const make = x => contact ? world.addBody({ mass: 2, radius: 0.5, position: [x, 0, 0.4] }) : world.addBody({ mass: 2, position: [x, 0, 0.4] });
    const a = make(0);
    if (id === 4) world.addDistance(a, make(3), 3);
    if (contact) {
        world.addBody({ mass: 1000, box: [20, 20, 1], position: [0, 0, -0.5], fixed: true });
        world.setJointSolver("chrono-psor");
    }
    if (id === 3) world.setTimestepperType("HHT");
    return world;
}
const state = world => JSON.stringify([world.contactReports(), world.state(0), world.time]);
for (let id = 0; id < 5; id++) {
    const world = await scene(id), plain = await scene(id);
    world.setClock(clock);
    for (let stage = 0; stage < 5; stage++) {
        const row = rows[5 * id + stage], what = `scene ${id} stage ${stage}`;
        assert.deepEqual(row.slice(0, 2), [id, stage]);
        const steps = [0, 2, 0, 0, 1][stage];
        for (let k = 0; k < steps; k++) {
            const before = readings;
            world.step(h);
            plain.step(h);
            assert.equal(state(world), state(plain), what);
            assert.ok(Math.abs(world.stepTimers().step - (readings - before - 1) / 1e3) < 1e-15);
            assert.equal(readings - before, id === 3 ? 2 : 8);
        }
        if (stage === 2) world.resetTimers();
        if (stage === 3) world.setRTF(2.5);
        const t = Object.values(world.stepTimers());
        t.forEach((seconds, i) => {
            if (id === 3 && i > 1) assert.equal(seconds, 0, what);
            else if (i === 7) assert.ok(!row[9] || seconds > 0, what);
            else assert.equal(Number(seconds > 0), row[2 + i], `${what} timer ${i}`);
        });
        assert.ok(t[0] >= t[1] + t[5] + t[6] - 1e-15 && t[1] >= t[2] + t[3] + t[4] - 1e-15);
        assert.equal(Number(world.rtf() === t[0] / h), row[12], what);
        if (stage === 0 || stage === 3) assert.equal(world.rtf(), row[13]);
        assert.equal(world.time, row[14]);
    }
    // An error of the clock at any reading leaves the world as it was.
    const before = [state(world), JSON.stringify(world.stepTimers()), world.rtf()];
    for (let last = 0; last < (id === 3 ? 2 : 8); last++) {
        let n = 0;
        world.setClock(() => { if (n++ === last) throw new Error("clock"); return n; });
        assert.throws(() => world.step(h), /clock/);
        assert.deepEqual([state(world), JSON.stringify(world.stepTimers()), world.rtf()], before);
    }
    world.setClock(() => NaN);
    assert.throws(() => world.step(h), RangeError);
    for (const factor of [-1, NaN, Infinity]) assert.throws(() => world.setRTF(factor), RangeError);
    assert.throws(() => world.setClock(1), RangeError);
    world.setClock(clock);
    assert.throws(() => world.step(-1), RangeError);
    assert.deepEqual([state(world), JSON.stringify(world.stepTimers()), world.rtf()], before);
    // A filtered step has the timers too; without a clock they are 0.
    if (id !== 3) {
        world.stepFiltered(h, { broadphase: () => true });
        plain.stepFiltered(h, { broadphase: () => true });
        assert.equal(state(world), state(plain));
        assert.ok(world.stepTimers().step > 0);
    }
    // ChSystem::Clear keeps the timers and the factor.
    const kept = [world.stepTimers(), world.rtf()];
    world.clear();
    assert.deepEqual([world.stepTimers(), world.rtf()], kept);
    world.setClock(null);
    world.addBody({});
    world.step(h);
    assert.deepEqual(Object.values(world.stepTimers()), Array(8).fill(0));
}
// Each part of the step takes twice the time of the one before it, so that the names tell them apart.
{
    const world = await scene(0);
    let n = 0;
    world.setClock(() => 2 ** n++);
    world.step(h);
    const t = world.stepTimers();
    const order = [t.setup, t.update, t.collision, t.jacobian, t.lsSetup, t.lsSolve, t.advance, t.step];
    assert.ok(order.every((x, i) => x > (i === 0 ? 0 : order[i - 1])), `${order}`);
}
console.log("system timers: 5 scenes, 25 stages, steps with a clock bit for bit");

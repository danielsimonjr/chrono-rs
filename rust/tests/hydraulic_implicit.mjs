// Fully coupled backward Euler. No body or hydraulic state is prescribed.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";
import { dt, measure, setup } from "./common/hydraulic.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("hydraulic-implicit.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 48);
for (const throttle of [false, true]) {
    const world = await setup(module, throttle);
    for (let step = 1; step <= 24; ++step) {
        const row = rows[24 * throttle + step - 1];
        assert.equal(row.length, 49);
        assert.deepEqual(row.slice(0, 2), [+throttle, step]);
        world.setHydraulicCommand(0, row[2]);
        assert.equal(world.stepImplicitHydraulics(dt), row[48]);
        const values = measure(world);
        assert.equal(values.length, 45);
        values.forEach((value, i) => {
            const tolerance = i >= 1 && i <= 3 ? 1e-7 : i === 6 || (i - 7) % 19 >= 13 ? 1e-9 : 1e-12;
            assert.ok(Math.abs(value - row[i + 3]) <= tolerance,
                `throttle=${throttle}, step ${step} field ${i + 3}: ${value} vs ${row[i + 3]}`);
        });
        if (step === 12) {
            const saved = world.checkpoint();
            assert.throws(() => world.stepImplicitHydraulics(dt, 1), RangeError);
            assert.deepEqual(measure(world), values);
            assert.deepEqual(world.checkpoint(), saved);
            world.restore(saved);
        }
    }
}

// Invalid input, nonconvergence and unsupported geometry are atomic.
{
    const world = await setup(module, true);
    world.applyForce(1, [0, 1, 0]);
    const saved = world.checkpoint();
    for (const args of [[-1], [0], [NaN], [Infinity], [dt, 1], [dt, 0], [dt, 2.5],
        [dt, 100001], [dt, 50, -1], [dt, 50, NaN], [Number.MAX_VALUE]]) {
        assert.throws(() => world.stepImplicitHydraulics(...args), RangeError);
        assert.deepEqual(world.checkpoint(), saved);
    }
    world.stepImplicitHydraulics(dt, 50, 1e-8);
    const after = world.checkpoint();
    world.restore(saved);
    world.stepImplicitHydraulics(dt);
    assert.deepEqual(world.checkpoint(), after);
    world.addBody({ radius: .25 });
    const withSphere = world.checkpoint();
    assert.throws(() => world.stepImplicitHydraulics(dt), RangeError);
    assert.deepEqual(world.checkpoint(), withSphere);
}

{
    const world = await createSystem(module, [0, 0, 0]);
    const anchor = world.addBody({ fixed: true });
    assert.throws(() => world.stepImplicitHydraulics(dt), RangeError);
    for (const x of [1, -1]) {
        const id = world.addBody({ mass: 500, position: [x, 0, 0] });
        world.addHydraulic(anchor, id, { pressure: [0, 0, 0] });
    }
    assert.equal(world.stepImplicitHydraulics(dt, 1), 0);
    for (const handle of [0, 1]) world.setHydraulicCommand(handle, .5);
    world.stepImplicitHydraulics(dt);
    const a = world.appliedLoad(1), b = world.appliedLoad(2);
    assert.ok(a.force[0] > 0 && a.force[0] === -b.force[0]);
    assert.deepEqual(world.state(anchor).position, [0, 0, 0]);
}

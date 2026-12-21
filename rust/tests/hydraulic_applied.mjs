// Only the hydraulic ODE states are externally prescribed. Rigid motion,
// attachment kinematics, actuator forces and applied loads evolve in Wasm.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { dt, measure, setup } from "./common/hydraulic.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("hydraulic-applied.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 48);

for (const throttle of [false, true]) {
    const world = await setup(module, throttle);
    for (let step = 1; step <= 24; ++step) {
        const row = rows[24 * throttle + step - 1];
        assert.equal(row.length, 48);
        assert.deepEqual(row.slice(0, 2), [+throttle, step]);
        world.setHydraulicCommand(0, row[2]);
        world.step(dt);
        world.setHydraulicState(0, { spool: row[3], pressure: row.slice(4, 7) });
        measure(world).forEach((value, i) => {
            const tolerance = i < 4 ? 0 : i === 6 || (i - 7) % 19 >= 13 ? 1e-9 : 1e-12;
            assert.ok(Math.abs(value - row[i + 3]) <= tolerance,
                `throttle=${throttle}, step ${step} field ${i + 3}: ${value} vs ${row[i + 3]}`);
        });
        if (step === 12) {
            const before = world.checkpoint(), load = world.appliedLoad(1);
            for (const invalid of [null, {}, { spool: NaN, pressure: [1, 2, 3] },
                { spool: 0, pressure: [1, 2] }, { spool: 0, pressure: [1, 2, Infinity] },
                { spool: Number.MAX_VALUE, pressure: [1, 2, 3] }]) {
                assert.throws(() => world.setHydraulicState(0, invalid), RangeError);
            }
            assert.throws(() => world.setHydraulicState(1, world.hydraulicState(0)), RangeError);
            assert.throws(() => world.step(Number.MAX_VALUE), RangeError);
            assert.deepEqual(world.appliedLoad(1), load);
            assert.deepEqual(world.checkpoint(), before);
            world.restore(before);
            assert.deepEqual(world.hydraulicState(0).pressure, row.slice(4, 7));
        }
    }
}

// An ordinary RK4 step also reports the outgoing hydraulic force.
{
    const world = await setup(module, true);
    world.setHydraulicCommand(0, .625);
    const before = world.hydraulicState(0).force;
    world.step(dt);
    const { force } = world.hydraulicState(0);
    assert.ok(Math.abs(force - before) > 1);
    const [x, y, z] = world.appliedLoad(1).force;
    assert.ok(Math.abs(Math.hypot(x, y, z + 800) - Math.abs(force)) < 1e-9);
}

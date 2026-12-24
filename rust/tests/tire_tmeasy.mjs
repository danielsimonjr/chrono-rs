// Compare the mounted wheel load and committed bristle history to ChTMeasyTire.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const read = path => readFile(new URL(path, import.meta.url), "utf8");
const rim = await read("../../data/vehicle/hmmwv/wheel/HMMWV_Wheel.json");
const truck = await read("../../data/vehicle/hmmwv/tire/HMMWV_TMeasyTire.json");
const passenger = truck.replace('"Vehicle Type": "Truck"', '"Vehicle Type": "Passenger"')
    .replace('"Load Index": 108,', '"Inflation Pressure Design [Pa]": 200000, "Inflation Pressure Use [Pa]": 180000,')
    .replace("17167.5", "9000");
const rows = (await read("tire-tmeasy.csv")).trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 96);
// A load index beyond the table takes its last load, as ChTMeasyTire::GetTireMaxLoad does; one that GetUint cannot
// read is refused.
{
    const world = await createSystem(module, [0, 0, 0]);
    const id = world.addBody({ mass: 10, position: [0, 0, 0.45] });
    assert.throws(() => world.addWheel(id, rim, truck.replace("108,", "4294967296,")), RangeError);
    world.addWheel(id, rim, truck.replace("108,", "300,"));
}
for (let pattern = 0; pattern < 2; pattern++) {
    const world = await createSystem(module, [0, 0, 0]);
    const id = world.addBody({ mass: 10, position: [0, 0, 0.45] });
    const initial = world.checkpoint();
    assert.throws(() => world.addWheel(id, rim, truck.replace("108,", "108.5,")), RangeError);
    assert.deepEqual(world.checkpoint(), initial);
    const wheel = world.addWheel(id, rim, pattern ? undefined : truck);
    if (pattern) {
        assert.throws(() => world.tmeasyBristles(wheel), RangeError);
        world.fitTMeasy(wheel, passenger);
    }
    const mounted = world.checkpoint();
    assert.throws(() => world.fitTMeasy(wheel, truck), RangeError);
    assert.deepEqual(world.checkpoint(), mounted);
    for (let step = 0; step < 48; step++) {
        const row = rows[pattern * 48 + step];
        assert.equal(row.length, 19);
        assert.deepEqual(row.slice(0, 2), [pattern, step]);
        const [, , dt, height, camber, vx, vy, vz, spin, mu] = row;
        world.setOrientation(id, [Math.cos(camber / 2), Math.sin(camber / 2), 0, 0]);
        world.setVelocity(id, [vx, vy, vz]);
        world.setAngularVelocity(id, [0, spin * Math.cos(camber), spin * Math.sin(camber)]);
        // Translate the infinite road to impose the same relative center height.
        world.setWheelRoad(wheel, [0, 0, world.state(id).position[2] - height], [0, 0, 1], mu);
        const saved = world.checkpoint();
        const state = world.wheelState(wheel);
        const incoming = world.tmeasyKinematics(wheel);
        assert.ok(Number.isFinite(incoming.longitudinalSlip));
        assert.deepEqual(world.wheelState(wheel), state);
        if (step === 9) assert.throws(() => world.step(Number.MAX_VALUE), RangeError);
        assert.deepEqual(world.checkpoint(), saved);
        world.step(dt);
        const next = world.checkpoint();
        world.restore(saved);
        assert.deepEqual(world.tmeasyKinematics(wheel), incoming);
        world.step(dt);
        assert.deepEqual(world.checkpoint(), next);
        const actual = [state.depth, ...state.force, ...state.moment, ...world.tmeasyBristles(wheel)];
        actual.forEach((v, i) => assert.ok(Math.abs(v - row[10 + i]) < (i === 0 || i >= 7 ? 1e-13 : 1e-9),
            [pattern, step, i, v, row[10 + i]].join(" ")));
    }
}

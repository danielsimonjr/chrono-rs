// SetInitWheelAngVel on the JSON Sedan through Wasm (addSyncedWheeledVehicle with spin and compiledQuirks),
// against the same compiled table as rust/tests/wheeled_wheel_spin.rs (wheeled-wheel-spin.csv): the state after the
// install to 1e-12 and ten steps in the air from it, with ChSolverBB converged to 3000 iterations on both sides and the
// declared bounds of the native replay per case and column group.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShaftCoupledSystem } from "../web/chrono.mjs";

const OMEGA = [10, 12, 8, 9];
const START = 1e-12;
// Positions and rotations, velocities, angular velocities, shaft angles, shaft speeds; case 0 and case 1.
const STEPPED = [[2e-9, 3e-8, 3e-6, 2e-11, 3e-9], [7e-9, 2e-7, 1.5e-5, 2e-10, 4e-8]];
const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const read = file => readFile(new URL(`../../data/vehicle/sedan/${file}.json`, import.meta.url), "utf8");
const PARTS = ["chassis/Sedan_Chassis", "suspension/Sedan_DoubleWishbone", "steering/Sedan_RackPinion",
    "wheel/Sedan_Wheel", "brake/Sedan_BrakeSimple", "driveline/Sedan_Driveline2WD"];
const parts = Object.fromEntries(await Promise.all(PARTS.map(async p => [`sedan/${p}.json`, await read(p)])));
const [manifest, tire] = await Promise.all([read("vehicle/Sedan_Vehicle"), read("tire/Sedan_TMeasyTire")]);
const table = (await readFile(new URL("wheeled-wheel-spin.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const layout = table[0];
const nBodies = layout[1];
const nShafts = layout[2 + 2 * nBodies];
const inertias = layout.slice(3 + 2 * nBodies);
assert.equal(inertias.length, nShafts);
// The compiled terrain body is the last one, fixed; the Rust system has no body for it.
assert.equal(layout[2 + 2 * (nBodies - 1) + 1], 1);
const fixed = 13 * (nBodies - 1);
const group = c => c >= fixed ? 3 + (c - fixed) % 2 : (c % 13 <= 6 ? 0 : c % 13 <= 9 ? 1 : 2);

async function scene(speed, options) {
    const system = await createShaftCoupledSystem(module, [0, 0, -9.81]);
    const { world } = system;
    world.setJointSolver("chrono-bb");
    world.setBbContactSettings({ maxIterations: 3000 });
    world.setMaxPenetrationRecoverySpeed(0.6);
    world.resetWheelTerrain(0, Math.fround(0.9));
    const car = system.addSyncedWheeledVehicle(manifest, parts, { position: [0, 0, 1], speed, ...options });
    for (const wheel of car.wheels) {
        world.fitTMeasy(wheel, tire);
        world.setTireForceLag(wheel, true);
    }
    return { system, car };
}

const worst = [[0, 0, 0, 0, 0], [0, 0, 0, 0, 0]];
for (const c of [0, 1]) {
    const rows = table.slice(1).filter(r => r[1] === c);
    assert.equal(rows.length, 11);
    const { system, car } = await scene(3 * c, { spin: OMEGA, compiledQuirks: true });
    const { world, train } = system;
    // Match each compiled body to the Rust body at its position after the install.
    const states = () => Array.from({ length: nBodies - 1 }, (_, i) => world.state(i));
    const start = states();
    const map = [];
    for (let i = 0; i < nBodies - 1; i++) {
        const p = rows[0].slice(4 + 13 * i, 7 + 13 * i);
        const d = j => Math.sqrt(start[j].position.reduce((s, x, k) => s + (x - p[k]) ** 2, 0));
        const j = [...start.keys()].filter(j => !map.includes(j)).reduce((a, b) => d(a) <= d(b) ? a : b);
        map.push(j);
    }
    assert.deepEqual(Array.from({ length: nShafts }, (_, i) => train.shaftMotion(i).inertia), inertias);
    for (const [k, r] of rows.entries()) {
        assert.equal(r[2], k);
        const expected = [...r.slice(4, 4 + fixed), ...r.slice(4 + fixed + 13)];
        const now = states();
        const actual = map.flatMap(j => [...now[j].position, ...now[j].orientation, ...now[j].velocity,
            ...now[j].angularVelocity]);
        for (let i = 0; i < nShafts; i++) {
            const m = train.shaftMotion(i);
            actual.push(m.angle, m.speed);
        }
        assert.equal(actual.length, expected.length);
        actual.forEach((a, col) => {
            const error = Math.abs(a - expected[col]);
            const bound = k === 0 ? START : STEPPED[c][group(col)];
            if (k > 0) worst[c][group(col)] = Math.max(worst[c][group(col)], error);
            assert.ok(error <= bound, `case ${c} step ${k} column ${col}: ${a} against ${expected[col]}`);
        });
        car.synchronize({});
        car.advance(1e-3);
    }
}

// Invalid starts are refused with the system unchanged.
const system = await createShaftCoupledSystem(module, [0, 0, -9.81]);
const empty = system.checkpoint();
for (const options of [{ spin: [NaN, 0, 0, 0] }, { spin: [1, 2, 3] }, { compiledQuirks: 1 },
    { spin: [0, 0, Infinity, 0], compiledQuirks: true }]) {
    assert.throws(() => system.addSyncedWheeledVehicle(manifest, parts, { position: [0, 0, 1], ...options }),
        RangeError);
    assert.deepEqual(system.checkpoint(), empty);
}
console.log(`wheeled wheel spin: largest stepped errors ${JSON.stringify(worst.map(w => w.map(e => +e.toPrecision(2))))}`);

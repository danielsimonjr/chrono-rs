// The stored speed of a fixed shaft through WebAssembly, replaying the table of shafts_fixed_speed.rs
// (src/tests/rust/shafts-fixed-speed.sh): torsion spring, thermal engine, torque converter with a fixed stator and
// the linear clutch law, each with a fixed shaft 1 at a stored speed.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShaftSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(process.argv[2] ??
    "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("shafts-fixed-speed.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(row => row.split(",").map(Number));
// Declared before the comparison: closed-form updates of one or two free shafts, 1e-11 relative to max(1, |value|).
const tolerance = 1e-11;
const dt = 1e-3;

async function scene(n) {
    const train = await createShaftSystem(module);
    train.addShaft({ inertia: 0.5, speed: 3 });
    train.addShaft({ inertia: 0.2, speed: [2, 2, 0.5, 3, 0][n], fixed: true });
    let values;
    if (n === 0) {
        const spring = train.addTorsionLoad(0, 1, 50, 2);
        values = () => [train.torqueState(spring).reactions[0]];
    } else if (n === 1) {
        const engine = train.addEngine(0, 1, [[-1, 50], [0, 100], [2, 200], [5, 300]], [], 0.5);
        values = () => [train.engineState(engine).torque];
    } else if (n === 2) {
        train.addShaft({ inertia: 0.3, speed: 1 });
        const converter = train.addTorqueConverter(0, 2, 1, [[0, 10], [1, 20]], [[0, 2], [1, 1]]);
        values = () => {
            const state = train.converterState(converter);
            return [...state.torques, state.speedRatio];
        };
    } else {
        const clutch = train.addControlledClutch(0, 1);
        train.setClutchTorqueLimit(clutch, -5, 5);
        train.setLinearClutch(clutch, true);
        values = () => [train.linearClutchState(clutch).reaction];
    }
    return { train, values, third: n === 2 };
}

assert.equal(rows.length, 25);
let worst = 0;
for (let n = 0; n < 5; n++) {
    const { train, values, third } = await scene(n);
    for (const row of rows.filter(r => r[0] === n)) {
        train.step(dt);
        const shaft = id => { const s = train.state(id); return [s.angle, s.speed]; };
        const state = [...shaft(0), ...shaft(1), ...(third ? shaft(2) : [0, 0]), ...values()];
        assert.equal(state.length, row.length - 3, `scene ${n}`);
        state.forEach((a, k) => {
            const e = row[3 + k];
            const error = Math.abs(a - e) / Math.max(1, Math.abs(e));
            assert.ok(error <= tolerance, `scene ${n} step ${row[1]} field ${k}: ${a} vs ${e}`);
            worst = Math.max(worst, error);
        });
    }
}
console.log(`shafts_fixed_speed: 25 rows, largest relative error ${worst.toExponential(2)}`);

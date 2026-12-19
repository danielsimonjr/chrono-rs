// An open differential under unequal wheel loads. Engage the locking clutch
// after one second, hold through synchronization, then release at two seconds.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShaftSystem } from "./chrono.mjs";

const bytes = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const train = await createShaftSystem(bytes);
const carrier = train.addShaft({ inertia: 2, torque: 24 });
const left = train.addShaft({ inertia: 1, torque: -2 });
const right = train.addShaft({ inertia: 1, torque: -6 });
const differential = train.addPlanetary(carrier, left, right, [-2, 1, 1]);
const clutch = train.addClutch(left, right, 6, 0);
function near(actual, expected) {
    assert.ok(Math.abs(actual - expected) < 1e-7, `expected ${expected}, got ${actual}`);
}

// The carrier tracks the mean wheel speed. The net 16 Nm accelerates the
// combined inertia of 4 kg m² at 4 rad/s². The gear transfers 8 Nm per side.
// With equal wheel inertias the speed difference grows at 4 rad/s² when
// open, shrinks at 8 rad/s² while slipping and stays zero with 2 Nm holding.
const dt = 0.005;
console.log("time_s,phase,carrier_rad_s,left_rad_s,right_rad_s,expected_slip_rad_s,carrier_Nm,left_gear_Nm,right_gear_Nm,left_clutch_Nm,clutch_loss_W");
for (let step = 1; step <= 500; step++) {
    if (step === 201) train.setModulation(clutch, 1);
    if (step === 401) train.setModulation(clutch, 0);
    train.step(dt);
    const time = step * dt;
    const phase = step <= 200 ? "open" : step <= 300 ? "slipping" : step <= 400 ? "locked" : "released";
    const slip = time <= 1 ? 4 * time : time <= 2 ? Math.max(0, 4 - 8 * (time - 1)) : 4 * (time - 2);
    const c = train.state(carrier), l = train.state(left), r = train.state(right);
    near(c.speed, 4 * time);
    near(l.speed, c.speed + slip / 2);
    near(r.speed, c.speed - slip / 2);
    near(l.angle + r.angle, 2 * c.angle);

    const torques = train.planetaryTorques(differential);
    const effort = train.reaction(clutch);
    near(train.reaction(differential), 8);
    near(torques[0], -16);
    near(torques[1], 8);
    near(torques[2], 8);
    near(torques[0] * c.speed + torques[1] * l.speed + torques[2] * r.speed, 0);
    near(effort, phase === "slipping" ? -6 : phase === "locked" ? -2 : 0);
    const loss = -effort * (l.speed - r.speed);
    assert.ok(loss >= -1e-8);
    console.log([time, phase, c.speed, l.speed, r.speed, slip, ...torques, effort, loss]
        .map(value => typeof value === "number" ? value.toFixed(8) : value).join(","));
}

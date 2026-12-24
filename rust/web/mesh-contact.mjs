// A 1 kg sphere enters a tilted V-groove without spin. Friction brings
// it close to rolling while both contacts cross internal triangle edges.
import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { createSystem, parseObj } from "./chrono.mjs";

const source = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const mesh = await parseObj(source, `
v 0 -0.4 0.3
v 0 0 0
v 0 0.4 0.3
v 0.4 -0.4 0.3
v 0.4 0 0
v 0.4 0.4 0.3
v 0.8 -0.4 0.3
v 0.8 0 0
v 0.8 0.4 0.3
v 1.2 -0.4 0.3
v 1.2 0 0
v 1.2 0.4 0.3
f 1 4 5 2
f 2 5 6 3
f 4 7 8 5
f 5 8 9 6
f 7 10 11 8
f 8 11 12 9`);
const g = 9.81, dt = 0.001, initial = 0.65, radius = 0.125;
const world = await createSystem(source, [0, 0, -g]);
// The closed form is that of the linear penalty law, not the default ChSystemNSC contact.
world.setSpringDamper();
// One merged patch per groove face: the analytic contact of the spring-damper law, not the per-triangle default.
world.setMeshContactMode("auto");
world.setFriction(0.25, 0.015);
const track = world.addBody({ fixed: true, mesh });
world.setOrientation(track, [10, 0, 1, 0]);
const sin = 20 / 101, cos = 99 / 101;
const down = ([x, , z]) => cos * x - sin * z;
const up = ([x, , z]) => sin * x + cos * z;
// Each side rises 3 units over 4. A unit normal projects 0.8 onto the
// channel's up axis, so preload each 10 kN/m contact to g cos(theta) / 1.6.
const height = (radius - g * cos / (1.6 * 1e4)) / 0.8;
const position = [0.025 * cos + height * sin, 0, height * cos - 0.025 * sin];
const ball = world.addBody({ mass: 1, radius, position });
const inertia = 0.4 * radius * radius, arm = 0.8 * radius;
world.setInertia(ball, [inertia, inertia, inertia]);
world.setVelocity(ball, [initial * cos, 0, -initial * sin]);

let replay;
console.log("time_s,along_m,height_m,speed_m_s,spin_rad_s,slip_m_s,support_N,downhill_force_N,torque_y_Nm,contacts");
for (let step = 0; step <= 1000; ++step) {
    if (step) world.step(dt);
    if (replay) replay.step(dt);
    const hits = world.contacts();
    assert.equal(hits.length, 2);
    assert.ok(hits[0].normal[1] * hits[1].normal[1] < 0);
    if (step === 500) {
        const bytes = world.checkpoint();
        if (process.argv[3]) await writeFile(process.argv[3], bytes, { flag: "wx" });
        replay = await createSystem(source);
        replay.restore(bytes);
    }
    if (step % 25) continue;
    if (replay) assert.deepEqual(replay.checkpoint(), world.checkpoint());
    const { position, velocity, angularVelocity: [, spin] } = world.state(ball);
    const { force, torque } = world.contactLoad(ball);
    const speed = down(velocity), slip = speed - arm * spin;
    assert.ok(Math.abs(up(position) - height) < 1e-9);
    assert.ok(Math.abs(speed + inertia * spin / arm - initial - g * sin * world.time) < 1e-9);
    if (step) assert.ok(Math.abs(up(force) - g * cos) < 1e-8);
    console.log([world.time, down(position), up(position), speed, spin, slip, up(force),
        down(force), torque[1], hits.length].map(v => v.toFixed(10)).join(","));
    if (step === 1000) {
        // The smoothed friction law leaves slight slip at steady acceleration.
        const acceleration = g * sin / (1 + inertia / arm ** 2);
        assert.ok(Math.abs(g * sin + down(force) - acceleration) < 1e-9);
        assert.ok(down(position) > 1 && Math.abs(slip) < 0.005);
    }
}

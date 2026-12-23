// Which roller travels farther in one second? Each has mass 1 kg and fits a
// 180 mm × 300 mm envelope. The rounded ends change the axial inertia.
import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { createSystem, parseObj } from "./chrono.mjs";

const source = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const mesh = await parseObj(source, `
v 0 -0.5 0
v 0 0.5 0
v 0.25 -0.5 0
v 0.25 0.5 0
v 0.5 -0.5 0
v 0.5 0.5 0
v 0.75 -0.5 0
v 0.75 0.5 0
v 1 -0.5 0
v 1 0.5 0
f 1 3 4 2
f 3 5 6 4
f 5 7 8 6
f 7 9 10 8`);
const g = 9.81, dt = 0.0005, radius = 0.09;
const world = await createSystem(source, [0, 0, -g]);
// The closed form is that of the linear penalty law, not the default ChSystemNSC contact.
world.setSpringDamper();
// The closed form is the swept-layer contact of the analytic path, not the Bullet default.
world.setMeshContactMode("auto");
world.setFriction(0.3, 0.01);
const ramp = world.addBody({ fixed: true, mesh });
world.setOrientation(ramp, [10, 0, 1, 0]);
const sin = 20 / 101, cos = 99 / 101;
const down = ([x, , z]) => cos * x - sin * z;
const up = ([x, , z]) => sin * x + cos * z;
// Preload two 10 kN/m contact springs to balance the normal weight.
const height = radius - g * cos / 20000;
function roller(shape, y) {
    const position = [0.125 * cos + height * sin, y, height * cos - 0.125 * sin];
    const id = world.addBody({ mass: 1, ...shape, position });
    world.setOrientation(id, [1, -1, 0, 0]); // Local Z along the cross-slope Y axis.
    return id;
}
const cylinder = roller({ cylinder: [radius, 0.30] }, -0.25);
const capsule = roller({ capsule: [radius, 0.12] }, 0.25);

// ratio = I/(m R²). Half the capsule mass is in the two hemispheres,
// giving (0.5 + 0.4)/2. Friction exchanges translation for spin.
function sample(id, ratio, count) {
    const { position, velocity, angularVelocity: [, spin] } = world.state(id);
    const { force } = world.contactLoad(id);
    const speed = down(velocity), slip = speed - radius * spin;
    assert.ok(Math.abs(up(position) - height) < 1e-8);
    assert.ok(Math.abs(speed + ratio * radius * spin - g * sin * world.time) < 1e-8);
    if (world.time > 0) assert.ok(Math.abs(up(force) - g * cos) < 1e-6);
    if (world.time > 0.1) {
        // The smoothed friction law leaves slight slip at steady acceleration.
        const acceleration = g * sin / (1 + ratio);
        assert.ok(Math.abs(g * sin + down(force) - acceleration) < 1e-6);
        assert.ok(Math.abs(speed - acceleration * world.time) < 0.001);
    }
    return [down(position), speed, spin, slip, up(force), down(force), count];
}

let replay;
const columns = ["along_m", "speed_m_s", "spin_rad_s", "slip_m_s", "support_N", "downhill_force_N", "contacts"];
console.log(["time_s", ...["cylinder", "capsule"].flatMap(name => columns.map(c => name + "_" + c))].join(","));
for (let step = 0; step <= 2000; ++step) {
    if (step) world.step(dt);
    if (replay) replay.step(dt);
    const hits = world.contacts();
    const counts = [cylinder, capsule].map(id => hits.filter(h => h.a === ramp && h.b === id).length);
    assert.deepEqual(counts, [2, 2]);
    if (step === 1000) {
        const bytes = world.checkpoint();
        if (process.argv[3]) await writeFile(process.argv[3], bytes, { flag: "wx" });
        replay = await createSystem(source);
        replay.restore(bytes);
    }
    if (step % 50) continue;
    if (replay) assert.deepEqual(replay.checkpoint(), world.checkpoint());
    const a = sample(cylinder, 0.5, counts[0]), b = sample(capsule, 0.45, counts[1]);
    console.log([world.time, ...a, ...b].map(v => v.toFixed(10)).join(","));
    if (step === 2000) assert.ok(a[0] > 0.75 && b[0] > a[0] && b[1] > a[1]);
}

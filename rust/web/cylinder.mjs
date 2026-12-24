// Two identical solid cylinders, one on its tread and one on its flat face.
// Dimensions match the short wheels in the RoboSimian URDF.
import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { createSystem } from "./chrono.mjs";

const source = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const gravity = 9.81, radius = 0.12, height = 0.123, mass = 1.5, initial = 1.5;
const world = await createSystem(source, [0, 0, -gravity]);
// The closed form is that of the linear penalty law, not the default ChSystemNSC contact.
world.setSpringDamper();
world.setFriction(0.3, 0.1);
world.addBody({ fixed: true, position: [0, 0, -0.1], box: [8, 2, 0.2] });
const shape = { mass, cylinder: [radius, height] };
const wheel = world.addBody({ ...shape, position: [0, 0, radius + 0.01] });
world.setOrientation(wheel, [Math.SQRT1_2, -Math.SQRT1_2, 0, 0]);
world.setVelocity(wheel, [initial, 0, 0]);
const disk = world.addBody({ ...shape, position: [0, 0.5, height / 2 + 0.01] });

// For a solid wheel I = m R² / 2. The same friction impulse slows the
// center and spins up the axle, giving v = R omega = 2 v0 / 3 at rolling.
const target = 2 * initial / 3;
const dt = 0.0002;
let replay;
console.log("time_s,x_m,wheel_z_m,vx_m_s,omega_y_rad_s,slip_m_s,disk_z_m,wheel_contacts,disk_contacts");
for (let i = 0; i <= 10000; ++i) {
    if (i) world.step(dt);
    if (replay) replay.step(dt);
    if (i === 1250) {
        const state = world.checkpoint();
        if (process.argv[3]) await writeFile(process.argv[3], state, { flag: "wx" });
        replay = await createSystem(source);
        replay.restore(state);
    }
    if (i % 50) continue;
    if (replay) assert.deepEqual(replay.checkpoint(), world.checkpoint());
    const { position: [x, , z], velocity: [vx], angularVelocity: [, omega] } = world.state(wheel);
    const diskZ = world.state(disk).position[2];
    const hits = world.contacts();
    const count = id => hits.filter(hit => hit.a === id || hit.b === id).length;
    const slip = vx - radius * omega;
    console.log([world.time, x, z, vx, omega, slip, diskZ, count(wheel), count(disk)]
        .map(x => x.toFixed(10)).join(","));
    if (i >= 9000) {
        assert.equal(count(wheel), 2);
        assert.equal(count(disk), 4);
        assert.ok(Math.abs(vx - target) < 1e-5 && Math.abs(slip) < 1e-5);
        // The default contact stiffness is 10 kN/m per contact point.
        const weight = mass * gravity;
        assert.ok(Math.abs(z - (radius - weight / 20000)) < 1e-6);
        assert.ok(Math.abs(diskZ - (height / 2 - weight / 40000)) < 1e-6);
    }
}

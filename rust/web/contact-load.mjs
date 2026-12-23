// A tilted cylinder tips on its lower rim. Compare the contact loads on
// the cylinder and the fixed floor under penalty and non-smooth contact.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "./chrono.mjs";

const source = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const gravity = 9.81, mass = 1.5, radius = 0.12, height = 0.12, dt = 0.0002;
const tilt = Math.PI / 6, overlap = 0.0005;
const z = radius * Math.sin(tilt) + height / 2 * Math.cos(tilt) - overlap;

async function scene(nsc) {
    const world = await createSystem(source, [0, 0, -gravity]);
    // Both surfaces are frictionless. Disable NSC overlap recovery so only
    // gravity drives the initial motion.
    if (nsc) {
        world.setNsc({ friction: 0, recovery: 0 });
        // The closed form has a sharp rim. The Bullet margin rounds it and leaves a gap of 3.2 mm at this tilt.
        world.setMeshContactMode("auto");
    } else world.setSpringDamper();
    const floor = world.addBody({ fixed: true, position: [0, 0, -0.1], box: [8, 2, 0.2] });
    const body = world.addBody({ mass, cylinder: [radius, height], position: [0.2, 0, z] });
    world.setOrientation(body, [Math.cos(tilt / 2), 0, Math.sin(tilt / 2), 0]);
    return { world, floor, body };
}
function near(actual, expected) {
    assert.ok(Math.abs(actual - expected) < 1e-7, `expected ${expected}, got ${actual}`);
}
function sample({ world, floor, body }, i) {
    // The last step's forces act at the rim position before integration.
    const before = world.state(body);
    const arm = world.directionToWorld(body, [radius, 0, -height / 2])[0];
    if (i) world.step(dt);
    const load = world.contactLoad(body), support = world.contactLoad(floor);
    const after = world.state(body);
    const fz = load.force[2];
    load.force.forEach((f, j) => near(f, -support.force[j]));
    near(load.torque[1], -arm * fz);
    near(support.torque[1], (before.position[0] + arm) * fz);
    if (i) {
        assert.ok(fz > 0);
        near(fz, mass * (gravity + (after.velocity[2] - before.velocity[2]) / dt));
    } else {
        near(fz, 0);
    }
    return [fz, load.torque[1], support.force[2], support.torque[1], after.angularVelocity[1]];
}

const penalty = await scene(false), nsc = await scene(true);
console.log("time_s,penalty_fz_N,penalty_ty_Nm,penalty_floor_fz_N,penalty_floor_ty_Nm,penalty_omega_y_rad_s," +
    "nsc_fz_N,nsc_ty_Nm,nsc_floor_fz_N,nsc_floor_ty_Nm,nsc_omega_y_rad_s");
for (let i = 0; i <= 120; i++) {
    const a = sample(penalty, i), b = sample(nsc, i);
    if (i === 1) {
        // Initially the penalty spring compresses by the overlap. NSC instead
        // cancels the rim's normal velocity by translating and tipping the body.
        const lever = radius * Math.cos(tilt) - height / 2 * Math.sin(tilt);
        const inertia = mass * (3 * radius ** 2 + height ** 2) / 12;
        near(a[0], 10000 * overlap);
        near(b[0], gravity / (1 / mass + lever ** 2 / inertia));
    }
    if (i % 3 === 0) console.log([penalty.world.time, ...a, ...b].map(v => v.toFixed(10)).join(","));
}

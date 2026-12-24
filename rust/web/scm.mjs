// A loaded square skid starts 10 mm into the soil and slides in +X.
// Track one node at (0.02, -0.02) m from initial loading to the rut left behind.
import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { createSystem } from "./chrono.mjs";

const source = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const gravity = 9.81, mass = 200, initial = 2, dt = 0.0005;
const world = await createSystem(source, [0, 0, -gravity]);
const skid = world.addBody({ mass, box: [0.4, 0.4, 0.1], position: [0, 0, 0.04] });
// Large moments represent the attached load and limit pitching under shear.
world.setInertia(skid, [300, 300, 300]);
world.setVelocity(skid, [initial, 0, 0]);
// Use the wheeled SCM demo's cohesionless soil with softer elastic unloading.
const soil = { kPhi: 2e6, kC: 0, n: 1.1, cohesion: 0, frictionDegrees: 30,
    janosi: 0.01, elastic: 8e6, damping: 3e4 };
world.setScm({ origin: [-0.3, -0.3, 0], columns: 31, rows: 16, spacing: 0.04, soil, bodies: [skid] });

let replay;
console.log("time_s,x_m,z_m,vx_m_s,vz_m_s,fx_N,fz_N,active_nodes," +
    "probe_level_m,probe_plastic_m,probe_shear_displacement_m,probe_pressure_Pa");
for (let i = 0; i <= 400; ++i) {
    if (i) world.step(dt);
    if (replay) replay.step(dt);
    if (i === 1) {
        // 10 x 10 equally loaded nodes cover the 0.16 m² footprint.
        const { force: [fx, , fz] } = world.scmLoad(skid);
        const expected = 0.16 * soil.kPhi * 0.01 ** soil.n;
        assert.equal(world.scmStats().active, 100);
        assert.ok(Math.abs(fz - expected) < 1e-7);
        assert.ok(fx < 0 && Math.abs(world.state(skid).velocity[0] - (initial + fx * dt / mass)) < 1e-12);
    }
    if (i === 200) {
        const bytes = world.checkpoint();
        if (process.argv[3]) await writeFile(process.argv[3], bytes, { flag: "wx" });
        replay = await createSystem(source);
        replay.restore(bytes);
    }
    if (i % 10) continue;
    if (replay) assert.deepEqual(replay.checkpoint(), world.checkpoint());
    const { position: [x, , z], velocity: [vx, , vz] } = world.state(skid);
    const { force: [fx, , fz] } = world.scmLoad(skid);
    const probe = world.scmNode(8, 7);
    console.log([world.time, x, z, vx, vz, fx, fz, world.scmStats().active,
        probe.level, probe.plasticSinkage, probe.shearDisplacement, probe.pressure]
        .map(v => v.toFixed(10)).join(","));
    if (i === 400) {
        assert.ok(x > 0.22 && vx > 0 && vx < initial && fx < 0 && fz > 0);
        assert.equal(probe.body, null);
        assert.equal(probe.pressure, 0);
        assert.ok(probe.plasticSinkage > 0.005 && probe.shearDisplacement > 0.1);
    }
}

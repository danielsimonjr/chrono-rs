// A 2 × 2 image rises 0.6 m over 1.44 m in +Y. Its bright top row is
// uphill. Release a skid from rest and follow the soil at its uphill edge.
import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { createSystem } from "./chrono.mjs";

const source = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const world = await createSystem(source, [0, 0, -9.81]);
const cos = 12 / 13, sin = 5 / 13, dt = 0.001;
const skid = world.addBody({ mass: 200, box: [0.4, 0.4 / cos, 0.1], position: [0, 0, 0.04 / cos] });
// The normalized quaternion aligns the sole with the hillside. Large
// moments represent the attached load and limit pitching under shear.
world.setOrientation(skid, [5, 1, 0, 0]);
world.setInertia(skid, [300, 300, 300]);
const soil = { kPhi: 2e6, kC: 0, n: 1.1, cohesion: 0, frictionDegrees: 10,
    janosi: 0.01, elastic: 8e6, damping: 3e4 };
const heightMap = { width: 2, height: 2, pixels: [255, 255, 0, 0], min: 0, max: 0.6 };
world.setScm({ origin: [-0.3, -0.72, -0.3], columns: 16, rows: 37, spacing: 0.04,
    soil, heightMap, bodies: [skid] });

const initial = world.scmSurface(8, 23);
assert.ok(Math.abs(initial.initialLevel - 0.2 * 5 / 12) < 1e-12);
assert.ok(Math.hypot(initial.initialNormal[1] + sin, initial.initialNormal[2] - cos) < 1e-12);
let replay;
console.log("time_s,y_m,z_m,vy_m_s,fy_N,fz_N,active_nodes,probe_initial_m,probe_level_m," +
    "probe_normal_y,probe_plastic_m,probe_shear_displacement_m,probe_pressure_Pa");
for (let i = 0; i <= 400; ++i) {
    if (i) world.step(dt);
    if (replay) replay.step(dt);
    if (i === 1) {
        // The first force has no damping or shear. Each of 100 nodes
        // supports 0.04² m² at 10 mm of sinkage along the original normal.
        const load = 0.16 * soil.kPhi * 0.01 ** soil.n;
        const { force: [fx, fy, fz] } = world.scmLoad(skid);
        assert.equal(world.scmStats().active, 100);
        assert.ok(Math.hypot(fx, fy + sin * load, fz - cos * load) < 1e-7);
    }
    if (i === 200) {
        const bytes = world.checkpoint();
        if (process.argv[3]) await writeFile(process.argv[3], bytes, { flag: "wx" });
        replay = await createSystem(source);
        replay.restore(bytes);
        assert.deepEqual(replay.scmSurface(8, 23), world.scmSurface(8, 23));
    }
    if (i % 10) continue;
    if (replay) assert.deepEqual(replay.checkpoint(), world.checkpoint());
    const { position: [, y, z], velocity: [, vy] } = world.state(skid);
    const { force: [, fy, fz] } = world.scmLoad(skid);
    const surface = world.scmSample(0.02, 0.2), probe = world.scmNode(8, 23);
    assert.deepEqual(surface.initialNormal, initial.initialNormal);
    assert.equal(surface.level, probe.level);
    console.log([world.time, y, z, vy, fy, fz, world.scmStats().active, surface.initialLevel,
        surface.level, surface.normal[1], probe.plasticSinkage, probe.shearDisplacement, probe.pressure]
        .map(v => v.toFixed(10)).join(","));
    if (i === 400) {
        assert.ok(y < -0.1 && vy < 0 && fz > 0);
        assert.equal(probe.body, null);
        assert.equal(probe.pressure, 0);
        assert.ok(probe.plasticSinkage > 0.005 && probe.shearDisplacement > 0);
        assert.ok(Math.abs(surface.normal[1] - initial.initialNormal[1]) > 0.01);
    }
}

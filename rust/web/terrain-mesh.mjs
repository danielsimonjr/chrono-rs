// A loaded skid crosses a 1-in-16 ramp onto a plateau. The OBJ parser
// splits the three quads into six triangles before SCM samples the track.
import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { createSystem, parseObj } from "./chrono.mjs";

const source = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const track = await parseObj(source, `
v 0 0 0
v 0 0.75 0
v 0.875 0 0
v 0.875 0.75 0
v 1.125 0 0.015625
v 1.125 0.75 0.015625
v 2 0 0.015625
v 2 0.75 0.015625
f 1 3 4 2
f 3 5 6 4
f 5 7 8 6`);
const world = await createSystem(source, [0, 0, -9.81]);
const d = 1 / 32, dt = 0.001;
const skid = world.addBody({ mass: 150, box: [10 * d, 12 * d, 0.1], position: [-15.5 * d, 0.5 * d, 0.04] });
world.setVelocity(skid, [2.8, 0, 0]);
world.setInertia(skid, [300, 300, 300]);
const soil = { kPhi: 2e6, kC: 0, n: 1.1, cohesion: 0, frictionDegrees: 10,
    janosi: 0.01, elastic: 8e6, damping: 3e4 };
const terrainMesh = { ...track, center: [0, 0, 0], baseHeight: -1000 };
world.setScm({ spacing: d, soil, bodies: [skid], terrainMesh });
// The grid is centered on the requested XY location and inset one cell.
assert.deepEqual(world.scmGrid(), { origin: [-31 * d, -11 * d, 0], columns: 63, rows: 23, spacing: d });
const ramp = world.scmSample(0, 0);
assert.ok(Math.abs(ramp.initialLevel - d / 4) < 1e-12);
assert.ok(Math.abs(ramp.initialNormal[0] / ramp.initialNormal[2] + 1 / 16) < 1e-12);

let replay;
console.log("time_s,x_m,z_m,vx_m_s,fx_N,fz_N,active_nodes,track_initial_under_center_m," +
    "ramp_level_m,ramp_normal_x,ramp_plastic_m,ramp_shear_displacement_m,ramp_pressure_Pa");
for (let step = 0; step <= 400; ++step) {
    if (step) world.step(dt);
    if (replay) replay.step(dt);
    if (step === 1) {
        // The skid starts 10 mm below the flat approach, covering 10 × 12 nodes.
        const expected = 120 * d * d * soil.kPhi * 0.01 ** soil.n;
        assert.equal(world.scmStats().active, 120);
        assert.ok(Math.abs(world.scmLoad(skid).force[2] - expected) < 1e-7);
    }
    if (step === 200) {
        const bytes = world.checkpoint();
        if (process.argv[3]) await writeFile(process.argv[3], bytes, { flag: "wx" });
        replay = await createSystem(source);
        replay.restore(bytes);
        assert.deepEqual(replay.scmGrid(), world.scmGrid());
        assert.deepEqual(replay.scmSample(0, 0), world.scmSample(0, 0));
    }
    if (step % 10) continue;
    if (replay) assert.deepEqual(replay.checkpoint(), world.checkpoint());
    const { position: [x, , z], velocity: [vx] } = world.state(skid);
    const { force: [fx, , fz] } = world.scmLoad(skid);
    const trackHeight = world.scmSample(x, 0).initialLevel;
    const surface = world.scmSample(0, 0), probe = world.scmNode(ramp.column, ramp.row);
    console.log([world.time, x, z, vx, fx, fz, world.scmStats().active, trackHeight, surface.level,
        surface.normal[0], probe.plasticSinkage, probe.shearDisplacement, probe.pressure]
        .map(v => v.toFixed(10)).join(","));
    if (step === 200) assert.ok(probe.plasticSinkage > 0 && Math.abs(x) < 0.125);
    if (step === 400) {
        assert.ok(x > 0.3 && vx > 0 && vx < 2.8 && Math.abs(trackHeight - d / 2) < 1e-12);
        assert.equal(probe.body, null);
        assert.equal(probe.pressure, 0);
        assert.ok(surface.level < ramp.initialLevel && probe.shearDisplacement > 0);
    }
}

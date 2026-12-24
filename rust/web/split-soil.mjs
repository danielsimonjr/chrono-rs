// Follow the two soils and travel direction of MySoilParams in Chrono's
// rigid tire demo. A prismatic rail holds a constant 2 mm penetration and
// allows the 500 kg skid to slow down under soil drag.
import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { createSystem } from "./chrono.mjs";

const source = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const world = await createSystem(source, [0, 0, -9.81]);
const dt = 0.001, d = 0.04, start = [0, 0.4, 0.048];
const rail = world.addBody({ fixed: true });
const skid = world.addBody({ mass: 500, box: [0.32, 0.32, 0.1], position: start });
world.setVelocity(skid, [0, -2, 0]);
world.addPrismatic(rail, skid, start, [0, 1, 0]);

const soft = { kPhi: 0.2e6, kC: 0, n: 1.1, cohesion: 0, frictionDegrees: 30,
    janosi: 0.01, elastic: 4e7, damping: 3e4 };
const sand = { kPhi: 5301e3, kC: 102e3, n: 0.793, cohesion: 1.3e3, frictionDegrees: 31.1,
    janosi: 0.012, elastic: 4e8, damping: 3e4 };
// Rows run from negative to positive Y. The two probes straddle y = 0.
const columns = 12, rows = 36;
const indices = Array.from({ length: columns * rows }, (_, i) => Number(i < columns * rows / 2));
const soilMap = { soils: [soft, sand], indices };
world.setScm({ origin: [-0.22, -0.7, 0], columns, rows, spacing: d, soil: soft, soilMap, bodies: [skid] });
assert.deepEqual(world.scmSoil(6, 18), soft);
assert.deepEqual(world.scmSoil(6, 17), sand);

// The convex hull of 8 × 8 contact nodes spans seven intervals on each
// side, even when the contact patch covers both soils.
const pressure = s => (s.kPhi + 2 * s.kC / (7 * d)) * 0.002 ** s.n;
let replay;
console.log("time_s,y_m,vy_m_s,fy_N,fz_N,tx_Nm,soft_pressure_Pa,sand_pressure_Pa," +
    "soft_plastic_m,sand_plastic_m,soft_shear_displacement_m,sand_shear_displacement_m");
for (let step = 0; step <= 400; ++step) {
    if (step) world.step(dt);
    if (replay) replay.step(dt);
    if (step % 10) continue;
    const { position: [, y, z], velocity: [, vy] } = world.state(skid);
    const { force: [, fy, fz], torque: [tx] } = world.scmLoad(skid);
    const a = world.scmNode(6, 18), b = world.scmNode(6, 17);
    assert.ok(Math.abs(z - start[2]) < 1e-10);
    if (step === 200) {
        assert.equal(world.scmStats().active, 64);
        assert.ok(Math.abs(a.pressure - pressure(soft)) < 1e-6);
        assert.ok(Math.abs(b.pressure - pressure(sand)) < 1e-6);
        assert.ok(Math.abs(fz - 32 * d * d * (a.pressure + b.pressure)) < 1e-6 && tx < 0);
        const bytes = world.checkpoint();
        if (process.argv[3]) await writeFile(process.argv[3], bytes, { flag: "wx" });
        replay = await createSystem(source);
        replay.restore(bytes);
        assert.deepEqual(replay.scmSoil(6, 17), sand);
        assert.equal(replay.scmNode(6, 18).plasticSinkage, a.plasticSinkage);
    }
    if (replay) assert.deepEqual(replay.checkpoint(), world.checkpoint());
    console.log([world.time, y, vy, fy, fz, tx, a.pressure, b.pressure, a.plasticSinkage,
        b.plasticSinkage, a.shearDisplacement, b.shearDisplacement].map(v => v.toFixed(10)).join(","));
    if (step === 400) {
        assert.ok(y < -0.2 && vy > -2 && vy < 0 && fy > 0 && tx > 0);
        assert.ok(Math.abs(fz - 64 * d * d * pressure(sand)) < 1e-6);
        assert.ok(a.body === null && b.body === null && a.plasticSinkage > b.plasticSinkage);
    }
}

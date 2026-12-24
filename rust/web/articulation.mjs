// Adapt demo_VEH_WheelSuspensionTestRig.cpp to the generic pinned axle.
// A 10 mm step under the left tire rolls the tube about its longitudinal pin.
import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { createShaftCoupledSystem } from "./chrono.mjs";

const bytes = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const part = (arg, name) => readFile(process.argv[arg] ?? new URL(name, import.meta.url), "utf8");
const suspension = await part(4, "RigidPinnedAxle.json");
const rim = await part(5, "HMMWV_Wheel.json");
const tire = await part(6, "HMMWV_FialaTire.json");
const system = await createShaftCoupledSystem(bytes, [0, 0, -9.81]);
const { world } = system;
// The closed form needs a converged solve, which the fixed sweeps of the default ChSolverPSOR do not reach.
world.setJointSolver("psor");
const chassis = world.addBody({ fixed: true, position: [0, 0, 0.45] });
const axle = system.addRigidAxle(chassis, suspension);
assert.ok(Number.isInteger(axle.pin) && Number.isInteger(axle.tube));
const [left, right] = axle.spindles.map(id => world.addWheel(id, rim, tire));
const rise = 0.010;
world.addWheelPatch([0, axle.track / 2, rise], 2, 1, 0.8);

function near(actual, expected, tolerance) {
    assert.ok(Math.abs(actual - expected) < tolerance, `expected ${expected}, got ${actual}`);
}
near(axle.track, 2.2, 1e-12);
const dt = 0.0005;
let replay;
console.log("time_s,roll_deg,roll_rate_rad_s,left_z_m,right_z_m,left_depth_mm,right_depth_mm,left_load_N,right_load_N");
for (let i = 0; i <= 600; i++) {
    if (i > 0) {
        system.step(dt);
        if (replay) replay.step(dt);
    }
    if (i === 60) {
        // Save while the axle is moving. The road patch, wheel states and
        // body-to-shaft constraints must survive restoration together.
        const checkpoint = system.checkpoint();
        if (process.argv[3]) await writeFile(process.argv[3], checkpoint, { flag: "wx" });
        replay = await createShaftCoupledSystem(bytes);
        replay.restore(checkpoint);
    }
    if (i % 5 !== 0) continue;

    const a = world.wheelState(left), b = world.wheelState(right);
    const tube = world.state(axle.tube);
    const [, y, z] = world.directionToWorld(axle.tube, [0, 1, 0]);
    const roll = Math.atan2(z, y);
    const pin = world.pointToWorld(axle.tube, [0, 0, 0.15]);
    near(Math.hypot(pin[0], pin[1], pin[2] - 0.60), 0, 2e-6);
    near(a.position[2] - b.position[2], axle.track * Math.sin(roll), 2e-6);
    near(a.position[1] - b.position[1], axle.track * Math.cos(roll), 2e-6);
    assert.ok(a.force[2] > 0 && b.force[2] > 0);
    if (i === 0) {
        // At rest the two compressions are knots of the HMMWV Fiala curve.
        near(a.depth, 0.030, 1e-10);
        near(b.depth, 0.020, 1e-10);
        near(a.force[2], 6190, 1e-7);
        near(b.force[2], 3477, 1e-7);
    }
    if (i === 60) assert.ok(roll > 0 && tube.angularVelocity[0] > 0);
    if (i === 600) {
        // The two tires settle at nearly equal compression. A small residual
        // difference balances the offset of the contact points under camber.
        near(roll, Math.asin(rise / axle.track), 0.0002);
        near(a.force[2], b.force[2], 100);
        near(tube.angularVelocity[0], 0, 0.001);
    }
    if (replay) {
        assert.deepEqual(replay.world.wheelState(left), a);
        assert.deepEqual(replay.world.wheelState(right), b);
        assert.deepEqual(replay.world.state(axle.tube), tube);
        for (const shaft of axle.shafts) {
            assert.deepEqual(replay.train.state(shaft), system.train.state(shaft));
        }
    }
    console.log([i * dt, roll * 180 / Math.PI, tube.angularVelocity[0], a.position[2], b.position[2],
        1000 * a.depth, 1000 * b.depth, a.force[2], b.force[2]].map(x => x.toFixed(9)).join(","));
}

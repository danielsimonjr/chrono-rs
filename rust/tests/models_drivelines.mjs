// The driveline classes of the ARTcar, BMW E90, CityBus, FEDA, Gator, G500, Generic, HMMWV, Jeep
// Cherokee and Sedan models, then of the Duro, Kraz, MTV and Unimog U401 models, against the
// descriptions that createVehicleModels returns through Wasm: the same CSV as
// models_drivelines.rs. Generator: src/tests/rust/models-drivelines.sh.
// Each shaft driveline is installed by addDrivelineJSON on a fixed chassis with
// unit-inertia axle shafts. A torque T on the driveshaft for one step dt from
// rest gives the driveshaft the speed T dt / J and each axle r times that, with
// J = J_drive + sum over the differentials of (J_branch + r^2 (J_box + 2)) built
// from the class values of the CSV (no branch shaft for the 2WD template). The
// central differential box inertia does not enter J: Chrono attaches the central
// differential to the driveshaft. The simple driveline is evaluated by
// simpleDriveline at equal and unequal wheel speeds against ChSimpleDriveline.
// Tolerance, declared before the comparison: 1e-12 relative for the torque
// split, which is closed form; 5e-10 relative for the speeds of the one-step
// solve, whose gear and differential constraints the shaft-coupled step
// solves iteratively (it leaves up to 1.04e-10). A conical gear ratio changed
// by 7e-8 relative moves the speeds by 8.5e-10, which 1e-8 did not catch.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShaftCoupledSystem, createVehicleModels } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const models = await createVehicleModels(module);
// Classes in the order of the generator: 2WD, 4WD, simple, then those of the Duro, Kraz, MTV and Unimog U401
// in the same order.
const classes = ["BMW_E90_Driveline", "CityBus_Driveline2WD", "Gator_Driveline2WD", "Generic_Driveline2WD",
    "HMMWV_Driveline2WD", "Sedan_Driveline2WD", "ARTcar_Driveline4WD", "FEDA_Driveline4WD", "G500_Driveline4WD",
    "Generic_Driveline4WD", "HMMWV_Driveline4WD", "Cherokee_Driveline4WD", "Generic_SimpleDriveline",
    "HMMWV_SimpleDriveline", "U401_Driveline2WD", "Duro_Driveline4WD", "Kraz_tractor_Driveline", "FMTV_Driveline4WD",
    "U401_Driveline4WD", "FMTV_SimpleDriveline",
    // Block of the MAN, mrole and UAZBUS drivelines.
    "mrole_Driveline2WD", "UAZBUS_Driveline2WD", "MAN_5t_Driveline4WD", "mrole_Driveline4WD", "UAZBUS_Driveline4WD",
    "MAN_5t_SimpleDriveline", "mrole_SimpleDriveline", "MAN_5t_SimpleDrivelineXWD", "mrole_SimpleDrivelineXWD",
    "mrole_Driveline6WD", "mrole_Driveline8WD"];
const rows = (await readFile(new URL("models-drivelines.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, classes.length);
const torque = 100, dt = 1e-3;
let worst = 0, count = 0;
const close = (actual, expected, label, tolerance = 1e-12) => {
    const error = Math.abs(actual - expected) / Math.max(1, Math.abs(expected));
    worst = Math.max(worst, error);
    assert.ok(error < tolerance, `${label}: ${actual} against ${expected}`);
    count++;
};

for (const [n, row] of rows.entries()) {
    assert.equal(row.length, 18, `row ${n}`);
    const [variant, kind, ...v] = row;
    const json = models.json(classes[variant]);
    if (kind === 3) {
        // SimpleDrivelineXWD: equal torque per driven axle, split by the one maximum bias.
        const [bias] = v;
        assert.equal(JSON.parse(json)["Differential Max Bias"], bias);
        const system = await createShaftCoupledSystem(module);
        const run = speeds => system.simpleDriveline(
            speeds.map(speed => system.train.addShaft({ speed })), torque, json);
        const equal = run([4, 4, 4, 4]);
        close(equal.speed, 4, "XWD speed");
        equal.torques.forEach((t, i) => close(t, torque / 4, `XWD ${i}`));
        const slip = run([8, 4, 4, 4]), share = bias / (1 + bias);
        close(slip.torques[0], (1 - share) * torque / 2, "XWD slipping wheel");
        close(slip.torques[1], share * torque / 2, "XWD gripping wheel");
        continue;
    }
    if (kind === 2) {
        const [fraction, frontBias, rearBias, frontRatio, rearRatio] = v;
        const system = await createShaftCoupledSystem(module);
        system.world.setJointSolver("psor");
        const run = speeds => system.simpleDriveline(
            speeds.map(speed => system.train.addShaft({ speed })), torque, json);
        const equal = run([4, 4, 4, 4]);
        close(equal.speed, fraction * frontRatio * 4 + (1 - fraction) * rearRatio * 4, "simple speed");
        const front = fraction * torque / frontRatio, rear = (1 - fraction) * torque / rearRatio;
        [front / 2, front / 2, rear / 2, rear / 2].forEach((t, i) => close(equal.torques[i], t, `simple ${i}`));
        // A front left wheel faster by more than 0.5 rad/s reaches the maximum bias.
        const slip = run([8, 4, 4, 4]), share = frontBias / (1 + frontBias);
        close(slip.torques[0], (1 - share) * front, "slipping wheel");
        close(slip.torques[1], share * front, "gripping wheel");
        assert.ok(rearBias >= 1);
        // Below the 20 N.m band ChSimpleDriveline leaves the loads unchanged.
        assert.equal(system.simpleDriveline([0, 1, 2, 3], 19, json).torques, null);
        continue;
    }
    const wheels = { 0: 2, 1: 4, 4: 6, 5: 8 }[kind];
    const system = await createShaftCoupledSystem(module);
    system.world.setJointSolver("psor");
    const chassis = system.world.addBody({ fixed: true });
    const axles = Array.from({ length: wheels }, () => system.train.addShaft({ inertia: 1 }));
    const line = system.addDrivelineJSON(chassis, axles, json);
    assert.equal(line.gears.length, wheels / 2);
    let inertia, ratio;
    if (kind === 0 || kind === 5) assert.throws(() => system.centralBoxInertia(json), RangeError);
    if (kind === 0) {
        const [, , , , , , drive, box, r] = v;
        inertia = drive + r * r * (box + 2);
        ratio = r;
    } else if (kind === 5) {
        const [, , , , , , drive, group, input, box, r, axleLimit, groupLimit, centralLimit] = v;
        assert.equal(line.groups.length, 2);
        // Locks: central, two groups, four axles.
        line.locks.forEach((id, i) => assert.equal(system.train.clutchState(id).limits[1],
            i === 0 ? centralLimit : i < 3 ? groupLimit : axleLimit));
        inertia = drive + 2 * group + 4 * (input + r * r * (box + 2));
        ratio = r;
    } else {
        const [, , , , , , drive, frontShaft, rearShaft, centralBox, frontBox, rearBox, rf, rr] = v;
        assert.equal(rf, rr, "the replay assumes equal front and rear ratios");
        // The hang-on clutch of the 6WD front axle is open: the driveshaft turns the two rear axles only.
        inertia = kind === 4 ? drive + 2 * (rearShaft + rr * rr * (rearBox + 2))
            : drive + frontShaft + rearShaft + rf * rf * (frontBox + 2) + rr * rr * (rearBox + 2);
        ratio = rf;
        assert.equal(system.centralBoxInertia(json), centralBox);
        count++;
    }
    system.train.setTorque(line.drive, torque);
    system.step(dt);
    const speed = system.train.state(line.drive).speed;
    close(speed, torque * dt / inertia, `${classes[variant]} driveshaft`, 5e-10);
    for (const id of kind === 4 ? axles.slice(2) : axles) {
        close(Math.abs(system.train.state(id).speed), ratio * speed, `${classes[variant]} axle`, 5e-10);
    }
}
console.log(`${count} values, largest relative error ${worst.toExponential(2)}`);

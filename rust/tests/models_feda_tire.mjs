// FEDA_Pac02Tire through Wasm against the corrected class and historical 47d2a9b0d1 build.
// The first two CSVs are compatibility replays, using the same rules as models_feda_tire.rs.
// Generator: src/tests/rust/models-feda-tire.sh. The file of each pressure comes from fedaPac02File, the
// description from fedaPac02Json; the 70 psi file, on which the compiled class throws, is refused with compiledQuirks.
// Sweep: every column from the documented port, the force and moment of the rows with camber (from step 108)
// from the port as compiled; in the 16 rows of each variant where the C++ forces are NaN, the documented
// force is finite and the compiled port refuses the wrench and the step.
// Tolerance, declared before the comparison: 1e-12 relative to max(1, |value|), and for a force or a moment
// also relative to the vertical load.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem, createVehicleModels } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const models = await createVehicleModels(module);
const rim = JSON.stringify({ Type: "Wheel", Template: "Wheel", Mass: 1, Inertia: [1, 1, 1] });
const tolerance = 1e-12, cambered = 108;
const table = async name => (await readFile(new URL(name, import.meta.url), "utf8")).trim().split("\n")
    .map(line => line.split(",").map(Number));

async function mount(pressure, compiledQuirks) {
    const json = models.fedaPac02Json(pressure);
    const tir = models.tir(JSON.parse(json)["TIR Specification File"]);
    return mountTire(json, tir, compiledQuirks);
}

async function mountTire(json, tir, compiledQuirks = false, gravity = -9.81) {
    const world = await createSystem(module, [0, 0, gravity]);
    // Above the ground: a compiled tire would refuse the NaN wrench of a standstill contact at the mount.
    const id = world.addBody({ mass: 10, position: [0, 0, 1] });
    const wheel = world.addHandlingWheel(id, rim, json, { side: "left", compiledQuirks, tir });
    return { world, id, wheel };
}

// Rig columns 11 to 25 of one row, or null where the port refuses the wrench.
function values({ world, id, wheel }, row) {
    const [, , dt, height, camber, vx, vy, vz, spin, mu] = row;
    world.setOrientation(id, [Math.cos(camber / 2), Math.sin(camber / 2), 0, 0]);
    world.setVelocity(id, [vx, vy, vz]);
    world.setAngularVelocity(id, [0, spin * Math.cos(camber), spin * Math.sin(camber)]);
    world.setWheelRoad(wheel, [0, 0, world.state(id).position[2] - height], [0, 0, 1], mu);
    let state, k;
    try {
        state = world.wheelState(wheel);
        k = world.handlingKinematics(wheel);
    } catch {
        assert.throws(() => world.step(dt));
        return null;
    }
    world.step(dt);
    const b = world.handlingBristles(wheel);
    const loaded = state.force[2] > 0;
    return [loaded ? state.depth : 0, ...state.force, ...state.moment, ...b, k.effectiveRadius,
        ...(loaded ? [k.longitudinalSlip, k.slipAngle, k.camber, k.internalSlip, k.internalAngle] : [0, 0, 0, 0, 0])];
}

const error = (actual, row) => Math.max(...actual.map((a, i) => {
    const e = row[11 + i], load = i >= 1 && i <= 6 ? row[14] : 0;
    return Math.abs(a - e) / Math.max(1, Math.abs(e), load);
}));

const pressures = [0, 60 * 6894.76, 100 * 6894.76];
const rows = await table("models-feda-tire.csv");
assert.equal(rows.length, 3 * 173);
let worst = 0;
for (const [variant, pressure] of pressures.entries()) {
    const documented = await mount(pressure, false), compiled = await mount(pressure, true);
    let nan = 0, gaps = [0, 0];
    for (const row of rows.filter(r => r[0] === variant)) {
        assert.equal(row.length, 26);
        const d = values(documented, row), c = values(compiled, row);
        if (row[10] === 0) {
            nan++;
            assert.ok(d.every(Number.isFinite) && c === null, `step ${row[1]}`);
            continue;
        }
        const used = d.slice();
        if (row[1] >= cambered) used.splice(1, 6, ...c.slice(1, 7));
        const e = error(used, row);
        worst = Math.max(worst, e);
        assert.ok(e < tolerance, `variant ${variant} step ${row[1]}: ${e}`);
        if (row[1] >= cambered && error(d, row) > tolerance) gaps[1]++;
        if (error(c, row) > tolerance) gaps[0]++;
    }
    assert.equal(nan, 16);
    assert.ok(gaps[0] > 30 && gaps[1] >= 14, String(gaps));
}

// The file of each pressure; -1 where the compiled class throws (70 psi file), which the port as compiled refuses
// too; the documented port skips the blank line of that file and builds the tire.
const levels = await table("models-feda-tire-pressure.csv");
assert.equal(levels.length, 16);
for (const [pressure, index] of levels) {
    assert.equal(models.fedaPac02File(pressure), index < 0 ? 2 : index, String(pressure));
    if (index < 0) {
        await assert.rejects(mount(pressure, true));
        await mount(pressure, false);
    }
}
assert.throws(() => models.fedaPac02File(NaN));
assert.throws(() => models.fedaPac02Json(Infinity));
assert.equal(models.fedaPac02Json(0), models.json("FEDA_Pac02Tire"));
console.log(`${rows.length} rows, largest relative error ${worst.toExponential(2)}`);

// Compare all fifteen results, including every bristle update and each
// signed camber, with the current C++ class on all four FEDA files.
const corrected = await table("models-feda-tire-corrected.csv");
assert.equal(corrected.length, 704);
let currentWorst = 0;
function replay(variant, tire) {
    const selection = corrected.filter(row => row[0] === variant);
    assert.equal(selection.length, variant === 4 ? 12 : 173);
    for (const [step, row] of selection.entries()) {
        assert.equal(row.length, 26);
        assert.equal(row[1], step);
        assert.equal(row[10], 1);
        const actual = values(tire, row);
        assert.ok(actual?.every(Number.isFinite));
        const e = error(actual, row);
        assert.ok(e < tolerance, `variant ${variant} step ${step}: ${e}`);
        currentWorst = Math.max(currentWorst, e);
    }
}
for (const [variant, pressure] of [...pressures, 70 * 6894.76].entries()) {
    replay(variant, await mount(pressure, false));
}
const direct = await readFile(new URL("pac02-pressure.json", import.meta.url), "utf8");
const probe = await readFile(new URL("pac02-pressure.tir", import.meta.url), "utf8");
const spec = JSON.stringify({ Type: "Tire", Template: "Pac02Tire", Mass: 10, Inertia: [1, 1, 1],
    "Coefficient of Friction": 0.8, "TIR Specification File": "pac02-pressure.tir" });
replay(4, await mountTire(direct));
replay(4, await mountTire(spec, probe));
// Annotate each key separately so a common factor cannot cancel in the pressure ratio.
replay(4, await mountTire(spec, probe.replace("IP = 300", "IP = 300$current")));
replay(4, await mountTire(spec, probe.replace("IP_NOM = 200", "IP_NOM = 200$reference")));
replay(4, await mountTire(spec, probe.replace("IP = 300\nIP_NOM = 200", "IP_NOM = 200\nIP = 300")));
for (const ip of [0, -1]) {
    await assert.rejects(mountTire(spec, probe.replace("IP = 300", `IP = ${ip}`)));
    const doc = JSON.parse(direct);
    doc["Tire Conditions"]["Inflation Pressure"] = ip;
    await assert.rejects(mountTire(JSON.stringify(doc)));
}
for (const value of [0, -0.05]) {
    replay(4, await mountTire(spec, probe.replace("QSY1 = 0.01", `QSY1 = ${value}`)));
    const doc = JSON.parse(direct);
    doc["Rolling Coefficients"].QSY1 = value;
    replay(4, await mountTire(JSON.stringify(doc)));
}
for (const invalid of [probe.replace("IP_NOM = 200", "IP_NOM = 0"), probe.replace("LIP = 1.25", "LIP = 0"),
    ...["BOTTOMING_CURVE", "DEFLECTION_LOAD_CURVE"].map(section => `${probe}[${section}]\n0 0\n1 2 garbage\n`)]) {
    await assert.rejects(mountTire(spec, invalid));
}
console.log(`${corrected.length} corrected rows, largest relative error ${currentWorst.toExponential(2)}`);

// Zero gravity removes the speed-dependent correction alone. The prescribed
// 40 psi tire has no such terms, so both runs should match.
const feda = models.fedaPac02Json(0);
const zero = await mountTire(feda, models.tir(JSON.parse(feda)["TIR Specification File"]), false, 0);
const normal = await mount(0, false);
for (const vx of [0, 4]) {
    const row = [0, 0, 0.001, 0.4737, 0, vx, 0, 0, 0, 0.8];
    const a = values(zero, row), b = values(normal, row);
    assert.ok(a[3] > 0 && a.every(Number.isFinite));
    a.forEach((v, i) => assert.ok(Math.abs(v - b[i]) <= tolerance * Math.max(1, Math.abs(b[i]), b[3])));
}
const withSpeed = probe.replace("QSY8 = 1", "QSY8 = 1\nQSY3 = 0.02\nQSY4 = 0.003");
const noGravity = await mountTire(spec, withSpeed, false, 0);
assert.ok(error(values(noGravity, corrected[692]), corrected[692]) < tolerance);

// In combined slip a vanishing peak suppresses the opposite force.
const mixed = [0, 0, 0.001, 0.475, 0, 4, 0.6, 0, 10, 0.8];
for (const peak of [0, 1e-12]) {
    for (const [index, tir] of [
        [1, probe.replace("PDY1 = 1", "PDY1 = " + peak)],
        [2, probe.replace("PDX1 = 1", "PDX1 = " + peak).replace("PDX2 = -0.05", "PDX2 = 0")],
    ]) {
        const raw = values(await mountTire(spec, tir.replace("USE_MODE = 4", "USE_MODE = 3")), mixed);
        const combined = values(await mountTire(spec, tir), mixed);
        assert.ok(Math.abs(raw[index]) > 1);
        assert.ok(Math.abs(combined[index]) < 1e-6);
    }
}

// A 0.46875 m effective radius makes 8 rad/s pure rolling at 3.75 m/s.
const offsets = probe.replace("PKX1 = 25", "PKX1 = 0\nPVX1 = 0.125")
    .replace("PKY1 = -10", "PKY1 = 0\nPVY1 = 0.125");
for (const [spin, vy] of [[8, 0], [8, 0.6], [8, -0.6], [6, 0], [10, 0]]) {
    const row = [0, 0, 0.001, 0.40625, 0, 3.75, vy, 0, spin, 0.8];
    const [, fx, fy, fz] = values(await mountTire(spec, offsets), row);
    const offset = fz * 0.125;
    assert.ok(offset > 1);
    assert.ok(fx === (vy === 0 ? offset : 0));
    assert.ok(fy === (spin === 8 ? -offset : 0));
}

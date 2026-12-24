// FEDA_Pac02Tire through Wasm against the compiled class: the same CSVs and rules as models_feda_tire.rs.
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
    const world = await createSystem(module, [0, 0, -9.81]);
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

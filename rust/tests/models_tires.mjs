// Replay the tire classes of chrono_models/vehicle through Wasm: the same CSV as
// models_tires.rs. Generator: src/tests/rust/models-tires.sh, columns in
// src/tests/rust/tire-handling-rig.h. Each tire is built from the description that
// createVehicleModels returns. The C++ sweeps contain no row with a NaN or infinity.
// Tolerance: 1e-12 relative to max(1, |value|), and for a force or a moment also relative to
// the vertical load. models_tires.rs gives the reason and names the content of the four tables.
// The Pac02 tires replay the library as built (compiledQuirks).
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem, createVehicleModels } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const read = path => readFile(new URL(path, import.meta.url), "utf8");
// The rim of the C++ rig.
const rim = JSON.stringify({ Type: "Wheel", Template: "Wheel", Mass: 1, Inertia: [1, 1, 1] });
const models = await createVehicleModels(module);
const tolerance = 1e-12;

// Variant numbers of models-tires.sh: in each block the handling tires come first.
const variants = ["ARTcar_TMeasyTire", "BMW_E90_TMeasyTireFront", "BMW_E90_TMeasyTireRear",
    "BMW_E90_TMsimpleTireFront", "BMW_E90_TMsimpleTireRear", "CityBus_TMeasyTire", "CityBus_Pac02Tire",
    "FEDA_TMeasyTire", "FEDA_TMsimpleTire", "Gator_TMeasyTire_Front",
    "Gator_TMeasyTire_Rear", "G500_TMeasyTireFront", "G500_TMeasyTireRear", "Generic_FialaTire",
    "Generic_TMeasyTire", "Generic_TMsimpleTire", "Generic_Pac89Tire", "Generic_Pac02Tire",
    "HMMWV_FialaTire", "HMMWV_TMeasyTire", "HMMWV_TMsimpleTire", "HMMWV_Pac89Tire", "HMMWV_Pac02Tire",
    "Cherokee_TMeasyTire", "Sedan_TMeasyTire", "Sedan_TMsimpleTire", "Sedan_Pac02Tire", "ARTcar_RigidTire",
    "CityBus_RigidTire", "FEDA_RigidTire", "Gator_RigidTire_Front", "Gator_RigidTire_Rear", "G500_RigidTire",
    "Generic_RigidTire", "Generic_RigidMeshTire", "HMMWV_RigidTire", "Cherokee_RigidTire", "Sedan_RigidTire",
    // Duro, Kraz, MTV and Unimog U401: handling tires (variants 38 to 45), then rigid tires.
    "Duro_TMeasyTire", "Duro_TMsimpleTire", "Kraz_tractor_Tire", "Kraz_trailer_Tire", "FMTV_TMeasyTire",
    "U401_FialaTire", "U401_TMeasyTire", "U401_TMsimpleTire", "Duro_RigidTire", "FMTV_RigidTire", "U401_RigidTire",
    // Block of the MAN, mrole and UAZBUS tires: handling tires (variants 49 to 56), then rigid tires.
    "MAN_TMeasyTire", "MAN_TMsimpleTire", "mrole_TMeasyTire", "mrole_TMeasyTireSoil", "mrole_TMeasyTireSand",
    "UAZBUS_TMeasyTireFront", "UAZBUS_TMeasyTireRear", "UAZBUS_Pac02Tire", "MAN_RigidTire", "mrole_RigidTire",
    "UAZBUS_RigidTire"];
const swept = [...Array(27).keys(), ...Array.from({ length: 8 }, (_, i) => 38 + i), ...Array.from({ length: 8 }, (_, i) => 49 + i)],
    pac02 = [6, 17, 22, 26, 56];
// FEDA_Pac02Tire (feda.tsv) follows; models_feda_tire.mjs replays it.
assert.deepEqual(models.classes().map(c => c.name).filter(name => name.includes("Tire")), [...variants, "FEDA_Pac02Tire"]);
assert.deepEqual(models.classes()[0], { vehicle: "artcar", name: "ARTcar_TMeasyTire" });
const unknown = { name: "RangeError", message: /^unknown vehicle model entry/ };
assert.throws(() => models.json("HMMWV_Unknown"), unknown);
assert.throws(() => models.tir("hmmwv/tire/missing.tir"), unknown);
assert.throws(() => models.json(""), { name: "RangeError", message: /^empty vehicle model name/ });

// Mount the class on a spindle of 10 kg in a new world.
async function mount(name, side) {
    const json = models.json(name), description = JSON.parse(json), template = description.Template;
    const world = await createSystem(module, [0, 0, -9.81]);
    const id = world.addBody({ mass: 10, position: [0, 0, 0.4] });
    let wheel;
    if (template === "FialaTire" || template === "TMeasyTire") wheel = world.addWheel(id, rim, json);
    else if (template === "RigidTire") wheel = world.addRigidWheel(id, rim, json);
    else {
        const tir = description["TIR Specification File"];
        wheel = world.addHandlingWheel(id, rim, json,
            { side, compiledQuirks: true, ...(tir === undefined ? {} : { tir: models.tir(tir) }) });
    }
    return { world, id, wheel, template, description, radius: description["Fiala Parameters"]?.["Unloaded Radius"] };
}
const table = async name => (await read(name)).trim().split("\n").map(line => line.split(",").map(Number));

for (const [file, tires, side] of [["models-tires.csv", swept, "left"], ["models-tires-deep.csv", swept, "left"],
    ["models-tires-right.csv", pac02, "right"]]) {
    const rows = await table(file);
    let variant = -1, worst = 0, world, id, wheel, template, radius;
    const seen = [];
    for (const [n, row] of rows.entries()) {
        assert.equal(row.length, 26, `row ${n}`);
        assert.equal(row[10], 1, `row ${n}: the C++ gave a non-finite value`);
        if (row[0] !== variant) {
            variant = row[0];
            seen.push(variant);
            ({ world, id, wheel, template, radius } = await mount(variants[variant], side));
        }
        const name = variants[variant];
        const [, , dt, height, camber, vx, vy, vz, spin, mu] = row;
        world.setOrientation(id, [Math.cos(camber / 2), Math.sin(camber / 2), 0, 0]);
        world.setVelocity(id, [vx, vy, vz]);
        world.setAngularVelocity(id, [0, spin * Math.cos(camber), spin * Math.sin(camber)]);
        // The road plane sits `height` below the spindle, whatever the earlier steps moved it to.
        world.setWheelRoad(wheel, [0, 0, world.state(id).position[2] - height], [0, 0, 1], mu);
        const state = world.wheelState(wheel);
        const k = template === "FialaTire" ? world.fialaKinematics(wheel)
            : template === "TMeasyTire" ? world.tmeasyKinematics(wheel) : world.handlingKinematics(wheel);
        world.step(dt);
        const b = template === "FialaTire" ? [0, 0]
            : template === "TMeasyTire" ? world.tmeasyBristles(wheel) : world.handlingBristles(wheel);
        // The C++ rig writes the deflection of a loaded tire only.
        const actual = [state.force[2] > 0 ? state.depth : 0, ...state.force, ...state.moment, ...b,
            template === "FialaTire" ? radius : k.effectiveRadius];
        // The C++ rig writes the slips of a loaded tire only.
        if (state.force[2] > 0) actual.push(k.longitudinalSlip, k.slipAngle, k.camber, k.internalSlip, k.internalAngle);
        else assert.deepEqual(row.slice(21), [0, 0, 0, 0, 0], `${name} row ${n}`);
        actual.forEach((a, i) => {
            const e = row[11 + i];
            // Columns 12 to 17 are the force and the moment, column 14 is the vertical force.
            const load = i >= 1 && i <= 6 ? row[14] : 0;
            const error = Math.abs(a - e) / Math.max(1, Math.abs(e), load);
            worst = Math.max(worst, error);
            assert.ok(error < tolerance, [name, n, 11 + i, a, e].join(" "));
        });
    }
    assert.deepEqual(seen, tires);
    console.log(`${file}: ${rows.length} rows, largest relative error ${worst.toExponential(2)}`);
}

// Spindle mass and inertia after the mount, then the size and the contact material that the
// description holds. The size of a Pac02 tire is in its TIR file, which models_tires.rs reads.
const mounted = await table("models-tires-mount.csv");
assert.equal(mounted.length, variants.length);
for (const [n, row] of mounted.entries()) {
    assert.deepEqual([row.length, row[0]], [17, n]);
    const { world, description: d, template } = await mount(variants[n], "left");
    const { mass, inertia } = world.massProperties();
    const expected = [mass, inertia[0][0], inertia[1][1], inertia[2][2]];
    const size = d["Fiala Parameters"] ?? d["Design Parameters"] ?? d;
    if (d.Design) expected.push(d.Design["Unloaded Radius [m]"], d.Design["Width [m]"]);
    else if (template !== "Pac02Tire") expected.push(size["Unloaded Radius"] ?? size.Radius, size.Width);
    if (template === "RigidTire") {
        const m = d["Contact Material"], k = m.Coefficients;
        const friction = [m["Coefficient of Friction"], m["Coefficient of Restitution"]];
        expected.push(...friction, m.Properties["Young Modulus"], m.Properties["Poisson Ratio"],
            k["Normal Stiffness"], k["Tangential Stiffness"], k["Normal Damping"], k["Tangential Damping"], ...friction);
    }
    expected.forEach((a, i) => assert.ok(Math.abs(a - row[1 + i]) <= 1e-14 * Math.max(1, Math.abs(row[1 + i])),
        [variants[n], i + 1, a, row[1 + i]].join(" ")));
}

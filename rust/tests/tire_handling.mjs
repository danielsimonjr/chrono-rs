// Replay the C++ Pac89Tire, TMsimpleTire and Pac02Tire sweeps through Wasm: the same
// CSV files as tire_handling.rs. Generator: src/tests/rust/tire-handling.sh, columns in
// src/tests/rust/tire-handling-rig.h. The C++ sweeps contain no row with a NaN or infinity.
// Tolerance, declared before the comparison: 1e-11 relative to max(1, |value|),
// and 1e-9 for the fitted spring curves (TMsimple variant 1, Pac02 variant 2).
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const read = path => readFile(new URL(path, import.meta.url), "utf8");
const data = path => read("../../data/vehicle/" + path);
const rim = await data("hmmwv/wheel/HMMWV_Wheel.json");
const tir = await data("hmmwv/tire/HMMWV_Pac02Tire.tir");
const hmmwv02 = await data("hmmwv/tire/HMMWV_Pac02Tire.json");
const truck400 = JSON.stringify({ Name: "t", Type: "Tire", Template: "TMsimpleTire",
    Design: { "Unloaded Radius [m]": 0.4699, "Mass [kg]": 37.6, "Inertia [kg.m2]": [3.84, 6.69, 3.84],
        "Width [m]": 0.3175, "Rim Radius [m]": 0.2095 },
    "Vehicle Type": "Truck", "Load Index": 400, "Inflation Pressure Design [Pa]": 500000,
    "Inflation Pressure Use [Pa]": 400000, "Rolling Resistance Coefficient": 0.02, "Coefficient of Friction": 0.7 });
const capacity = JSON.stringify({ Name: "t", Type: "Tire", Template: "TMsimpleTire",
    Design: { "Unloaded Radius [m]": 0.376, "Mass [kg]": 19.8, "Inertia [kg.m2]": [1.2369, 2.22357, 1.2369],
        "Width [m]": 0.185, "Rim Radius [m]": 0.1778 },
    "Vehicle Type": "Passenger", "Maximum Bearing Capacity [N]": 8500.0 });

// Variant numbers of tire-handling.sh. The Pac02 mode and ellipse overrides edit
// the TIR text the same way the C++ subclasses set m_use_mode and FE_METHOD.
const withMode = (mode, ellipse = true) => tir.replace(/USE_MODE\s*=\s*\d+/, `USE_MODE = ${mode}`)
    .replace("[MODEL]", ellipse ? "[MODEL]" : "[MODEL]\nFE_METHOD = 'NO'");
const variants = {
    pac89: {
        0: [await data("hmmwv/tire/HMMWV_Pac89Tire.json")],
        1: [await data("Nissan_Patrol/json/suv_Pac89Tire.json")],
    },
    tmsimple: {
        0: [await data("hmmwv/tire/HMMWV_TMsimpleTire.json")],
        1: [await data("VW_microbus/json/van_TMsimpleTireFull.json"), {}, 1e-9],
        2: [await data("VW_microbus/json/van_TMsimpleTire.json")],
        3: [truck400],
        4: [capacity],
    },
    pac02: {
        0: [hmmwv02, { tir, compiledQuirks: true }],
        1: [hmmwv02, { tir, compiledQuirks: true, side: "right" }],
        2: [await data("VW_microbus/json/van_Pac02Tire.json"), { compiledQuirks: true }, 1e-9],
        3: [hmmwv02, { tir: withMode(1), compiledQuirks: true }],
        4: [hmmwv02, { tir: withMode(2), compiledQuirks: true }],
        5: [hmmwv02, { tir: withMode(3), compiledQuirks: true }],
        6: [hmmwv02, { tir: withMode(4, false), compiledQuirks: true }],
        7: [hmmwv02, { tir: withMode(0), compiledQuirks: true }],
        10: [hmmwv02, { tir }],
        11: [hmmwv02, { tir, side: "right" }],
        12: [hmmwv02, { tir: withMode(4, false) }],
    },
};

const files = { pac89: "tire-pac89.csv", tmsimple: "tire-tmsimple.csv", pac02: "tire-pac02.csv" };
for (const name of Object.keys(variants)) {
    const rows = (await read(files[name])).trim().split("\n").map(line => line.split(",").map(Number));
    let variant = -1, count = 0, world, id, wheel, tolerance, worst = 0;
    for (const [n, row] of rows.entries()) {
        assert.equal(row.length, 26, `${name} row ${n}`);
        assert.equal(row[10], 1, `${name} row ${n}: the C++ gave a non-finite value`);
        if (row[0] !== variant) {
            variant = row[0];
            const [json, options, tol = 1e-11] = variants[name][variant];
            tolerance = tol;
            world = await createSystem(module, [0, 0, -9.81]);
            id = world.addBody({ mass: 10, position: [0, 0, 0.4] });
            wheel = world.addHandlingWheel(id, rim, json, options);
            count++;
        }
        const [, , dt, height, camber, vx, vy, vz, spin, mu] = row;
        world.setOrientation(id, [Math.cos(camber / 2), Math.sin(camber / 2), 0, 0]);
        world.setVelocity(id, [vx, vy, vz]);
        world.setAngularVelocity(id, [0, spin * Math.cos(camber), spin * Math.sin(camber)]);
        // The road plane sits `height` below the spindle, whatever the earlier steps moved it to.
        world.setWheelRoad(wheel, [0, 0, world.state(id).position[2] - height], [0, 0, 1], mu);
        const state = world.wheelState(wheel);
        const k = world.handlingKinematics(wheel);
        world.step(dt);
        const b = world.handlingBristles(wheel);
        const actual = [state.depth, ...state.force, ...state.moment, ...b, k.effectiveRadius];
        // The C++ rig writes the slips of a loaded tire only.
        if (state.force[2] > 0) actual.push(k.longitudinalSlip, k.slipAngle, k.camber, k.internalSlip, k.internalAngle);
        else assert.deepEqual(row.slice(21), [0, 0, 0, 0, 0], `${name} row ${n}`);
        actual.forEach((a, i) => {
            const e = row[11 + i];
            const error = Math.abs(a - e) / Math.max(1, Math.abs(e));
            worst = Math.max(worst, error);
            assert.ok(error < tolerance, [name, variant, n, 11 + i, a, e].join(" "));
        });
    }
    assert.equal(count, Object.keys(variants[name]).length, name);
    console.log(`${name}: ${rows.length} rows, largest relative error ${worst.toExponential(2)}`);
}

// Replay the chrono_vehicle suspension tables of axle-assembly.sh through WebAssembly.
// The native test (axle_replay.rs) also checks joints and inertia; the browser API reports body states, spring states
// and spring end points, so this file compares those and the spindle motion over the four load phases.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShaftCoupledSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const [ASSEMBLY, DT] = [1e-9, 1e-3];
const bounds = { position: 1e-7, velocity: 1e-4, force: 0.05 };
const LOADS = [0, 2000, -1000, 3500];

const families = {
    rigid: ["generic/suspension/RigidSuspension.json", "generic/suspension/RigidPinnedAxle.json",
        "articulated_chassis/ACV_RigidSuspension.json", "gator/json/Gator_RigidSuspensionRear.json"],
    leaf: ["citybus/suspension/CityBus_LeafspringAxle.json", "uaz/suspension/UAZBUS_RearLeafspringAxle.json",
        "ultra_tow/UT_LeafspringAxle.json", "utv_trailer/UTV_LeafspringAxle.json",
        "citybus/suspension/CityBus_ToeLeafspringAxle.json", "mtv/suspension/FMTV_ToeBarLeafSpringAxle.json",
        "uaz/suspension/UAZ469_FrontLeafspringAxle.json", "uaz/suspension/UAZBUS_FrontLeafspringAxle.json"],
    sae: ["uaz/suspension/UAZBUS_RearSAELeafspringAxle.json", "uaz/suspension/UAZBUS_FrontSAELeafspringAxle.json"],
    guided: ["generic/suspension/DeDionAxle.json", "generic/suspension/ToeBarDeDionAxle.json",
        "duro/suspension/duro_dedion_axle.json", "duro/suspension/duro_toebar_dedion.json",
        "uaz/suspension/UAZBUS_RearPushPipeAxle.json", "uaz/suspension/UAZBUS_FrontPushPipeAxle.json",
        "gclass/suspension/G500_RearAxle.json", "gclass/suspension/G500_FrontAxle.json"],
    truck: ["MAN/suspension/MAN_5t_RearSolidThreeLinkAxle.json", "MAN/suspension/MAN_7t_RearSolidThreeLinkAxle.json",
        "truck/json/truck_RearSolidThreeLinkAxle.json", "MAN/suspension/MAN_10t_Front1SolidThreeLinkAxle.json",
        "MAN/suspension/MAN_10t_Front2SolidThreeLinkAxle.json", "MAN/suspension/MAN_5t_FrontSolidThreeLinkAxle.json",
        "truck/json/truck_FrontSolidThreeLinkAxle.json"],
    solid: ["generic/suspension/SolidAxle.json"],
    generic: ["generic/suspension/HendricksonPRIMAXX.json", "variant:primaxx-tierod-body", "variant:primaxx-bushings"],
    double: ["generic/suspension/DoubleWishbone.json", "generic/suspension/DoubleWishboneCurve.json",
        "hmmwv/suspension/HMMWV_DoubleWishboneFront.json", "hmmwv/suspension/HMMWV_DoubleWishboneFront_mapShock.json",
        "hmmwv/suspension/HMMWV_DoubleWishboneRear.json", "hmmwv/suspension/HMMWV_DoubleWishboneReducedFront.json",
        "hmmwv/suspension/HMMWV_DoubleWishboneReducedRear.json", "variant:wishbone-products", "variant:vehicle-frame"],
    strut: ["generic/suspension/MacPhersonStrut.json", "variant:strut-tierod-body", "variant:strut-bushings"],
    // A null entry is a data file of the table that only the native replay checks (axle_replay.rs explains why).
    single: [null, "variant:arm-level", "variant:single-tierod-body", "variant:single-bushings"],
    // With the compiled universal joints, which keep the axes of the file. The last test installs the documented ones.
    multilink: ["generic/suspension/MultiLink.json", "audi/json/audi_MultiLink.json", "variant:univ-unit", "variant:multilink-tierod-body", "variant:multilink-bushings"]
        .map(file => `compiled:${file}`),
    three: ["generic/suspension/ThreeLinkIRS.json", "hmmwv/suspension/HMMWV_ThreeLinkIRS.json", "Polaris/Polaris_Rear_TrailingArm.json", "variant:three-bushings"],
    semi: ["generic/suspension/SemiTrailingArm.json", "variant:semi-bushing"],
    unsolved: ["hmmwv/suspension/HMMWV_DoubleWishboneFront_bushings.json", null, "variant:tierod-bushing"],
    arb: [
        "generic/suspension/DoubleWishbone.json+generic/antirollbar/AntirollBarRSD.json",
        "hmmwv/suspension/HMMWV_DoubleWishboneFront.json+generic/antirollbar/AntirollBarRSD.json",
        "hmmwv/suspension/HMMWV_DoubleWishboneReducedFront.json+generic/antirollbar/AntirollBarRSD.json",
    ],
};
// WheeledTrailer files on the fixed HMMWV chassis. "fifth:" replaces the connector by a fifth wheel.
families["trailer-hitch"] = ["trailer:ultra_tow/UT_Trailer.json", "trailer:utv_trailer/UTV_Trailer.json"];
families["trailer-fifth"] = ["trailer:fifth:ultra_tow/UT_Trailer.json", "trailer:fifth:utv_trailer/UTV_Trailer.json"];
// Data files with text replacements, as in the VARIANT table of axle-assembly.sh: [source, old text, new text, ...]. Each
// pair replaces every occurrence of its old text, in order.
const variants = {
    "arm-level": ["gator/json/Gator_SingleWishboneFront.json", '"Location Upright": [ 0, 0.48, -0.02 ]', '"Location Upright": [ 0, 0.48, 0 ]'],
    "univ-unit": ["generic/suspension/MultiLink.json", '"Universal Joint Axis Chassis": [-0.272, 0.962, 0.0]', '"Universal Joint Axis Chassis": [-0.28, 0.96, 0.0]'],
    "wishbone-products": ["hmmwv/suspension/HMMWV_DoubleWishboneFront.json", '"Products of Inertia": [ 0, 0, 0 ]', '"Products of Inertia": [ 0.005, -0.004, 0.003 ]'],
    "semi-bushing": ["generic/suspension/SemiTrailingArm.json", '"Location Spindle":         [0.0, 0.9, 0.0]',
        '"Location Spindle": [0.0, 0.9, 0.0], "Bushing Data": { "Stiffness Linear": 7e7, "Damping Linear": 3.5e4, "Stiffness Rotational": 1e5, "Damping Rotational": 500, "DOF": { "Stiffness Linear": 0, "Damping Linear": 0, "Stiffness Rotational": 800, "Damping Rotational": 40 } }',
        '"Damping Coefficient":      20000.000', '"Damping Coefficient":      1500.000'],
    "tierod-bushing": ["hmmwv/suspension/HMMWV_DoubleWishboneFront_bushings.json", '"Inertia": [ 0.05, 0.05, 0.5 ],',
        '"Inertia": [ 0.05, 0.05, 0.5 ], "Bushing Data": { "Stiffness Linear": 5e7, "Damping Linear": 2.5e4, "Stiffness Rotational": 8e4, "Damping Rotational": 400, "DOF": { "Stiffness Linear": 0, "Damping Linear": 0, "Stiffness Rotational": 500, "Damping Rotational": 30 } },'],
    "strut-tierod-body": ["generic/suspension/MacPhersonStrut.json", '"Location Chassis":         [-0.300, 0.520, -0.059],', '"Mass": 2.5, "Radius": 0.015, "Inertia": [0.04, 0.04, 0.002], "Location Chassis": [-0.300, 0.520, -0.059],'],
    "multilink-tierod-body": ["generic/suspension/MultiLink.json", '"Universal Joint Axis Chassis": [-0.272, 0.962, 0.0]', '"Universal Joint Axis Chassis": [-0.28, 0.96, 0.0]', '"Location Chassis":             [-0.257, 0.320, -0.116],', '"Mass": 2.2, "Radius": 0.014, "Inertia": [0.035, 0.035, 0.0018], "Location Chassis": [-0.257, 0.320, -0.116],'],
    "multilink-bushings": ["generic/suspension/MultiLink.json", '"Universal Joint Axis Chassis": [-0.272, 0.962, 0.0]', '"Universal Joint Axis Chassis": [-0.28, 0.96, 0.0]', '"Location Chassis":             [-0.257, 0.320, -0.116],', '"Mass": 2.2, "Radius": 0.014, "Inertia": [0.035, 0.035, 0.0018], "Bushing Data": { "Stiffness Linear": 6e7, "Damping Linear": 3e4, "Stiffness Rotational": 9e4, "Damping Rotational": 450, "DOF": { "Stiffness Linear": 0, "Damping Linear": 0, "Stiffness Rotational": 600, "Damping Rotational": 35 } }, "Location Chassis": [-0.257, 0.320, -0.116],'],
    "single-tierod-body": ["gator/json/Gator_SingleWishboneFront.json", '"Location Upright": [ 0, 0.48, -0.02 ]', '"Location Upright": [ 0, 0.48, 0 ]', '"Location Chassis": [ -0.05, 0.21, 0.08 ],', '"Mass": 1.4, "Radius": 0.012, "Inertia": [0.012, 0.012, 0.0009], "Location Chassis": [ -0.05, 0.21, 0.08 ],'],
    "single-bushings": ["gator/json/Gator_SingleWishboneFront.json", '"Location Upright": [ 0, 0.48, -0.02 ]', '"Location Upright": [ 0, 0.48, 0 ]', '"Location Chassis": [ -0.05, 0.21, 0.08 ],', '"Mass": 1.4, "Radius": 0.012, "Inertia": [0.012, 0.012, 0.0009], "Bushing Data": { "Stiffness Linear": 5e7, "Damping Linear": 2.5e4, "Stiffness Rotational": 8e4, "Damping Rotational": 400, "DOF": { "Stiffness Linear": 0, "Damping Linear": 0, "Stiffness Rotational": 500, "Damping Rotational": 30 } }, "Location Chassis": [ -0.05, 0.21, 0.08 ],', '"Products of Inertia": [ 0, 0, 0 ]', '"Products of Inertia": [ 0.0012, -0.0008, 0.0005 ]', '"Location Chassis": [ 0, 0.06, 0 ],', '"Bushing Data": { "Stiffness Linear": 7e7, "Damping Linear": 3.5e4, "Stiffness Rotational": 1e5, "Damping Rotational": 500, "DOF": { "Stiffness Linear": 0, "Damping Linear": 0, "Stiffness Rotational": 900, "Damping Rotational": 45 } }, "Location Chassis": [ 0, 0.06, 0 ],'],
    "primaxx-tierod-body": ["generic/suspension/HendricksonPRIMAXX.json", '"Location Chassis": [ -0.091, 0.400, -0.079 ],', '"Mass": 3.1, "Radius": 0.018, "Inertia": [0.07, 0.07, 0.003], "Location Chassis": [ -0.091, 0.400, -0.079 ],'],
    "primaxx-bushings": ["generic/suspension/HendricksonPRIMAXX.json", '"Location Chassis": [ -0.091, 0.400, -0.079 ],', '"Mass": 3.1, "Radius": 0.018, "Inertia": [0.07, 0.07, 0.003], "Bushing Data": { "Stiffness Linear": 5e7, "Damping Linear": 2.5e4, "Stiffness Rotational": 8e4, "Damping Rotational": 400, "DOF": { "Stiffness Linear": 0, "Damping Linear": 0, "Stiffness Rotational": 500, "Damping Rotational": 30 } }, "Location Chassis": [ -0.091, 0.400, -0.079 ],'],
    "three-bushings": ["generic/suspension/ThreeLinkIRS.json", '"Location Spindle":         [0.0, 0.9, 0.0]', '"Bushing Data Chassis": { "Stiffness Linear": 7e7, "Damping Linear": 3.5e4, "Stiffness Rotational": 1e5, "Damping Rotational": 500, "DOF": { "Stiffness Linear": 0, "Damping Linear": 0, "Stiffness Rotational": 900, "Damping Rotational": 45 } }, "Location Spindle":         [0.0, 0.9, 0.0]', '"Location Arm":             [-0.1, 0.9, 0.1],', '"Bushing Data Arm": { "Stiffness Linear": 5e7, "Damping Linear": 2.5e4, "Stiffness Rotational": 8e4, "Damping Rotational": 400, "DOF": { "Stiffness Linear": 0, "Damping Linear": 0, "Stiffness Rotational": 500, "Damping Rotational": 30 } }, "Bushing Data Chassis": { "Stiffness Linear": 6e7, "Damping Linear": 3e4, "Stiffness Rotational": 9e4, "Damping Rotational": 450, "DOF": { "Stiffness Linear": 0, "Damping Linear": 0, "Stiffness Rotational": 600, "Damping Rotational": 35 } }, "Location Arm":             [-0.1, 0.9, 0.1],', '"Location Arm":             [-0.1, 0.9, 0.0],', '"Bushing Data Arm": { "Stiffness Linear": 5.5e7, "Damping Linear": 2.7e4, "Stiffness Rotational": 8.5e4, "Damping Rotational": 420, "DOF": { "Stiffness Linear": 0, "Damping Linear": 0, "Stiffness Rotational": 550, "Damping Rotational": 32 } }, "Bushing Data Chassis": { "Stiffness Linear": 6.5e7, "Damping Linear": 3.2e4, "Stiffness Rotational": 9.5e4, "Damping Rotational": 470, "DOF": { "Stiffness Linear": 0, "Damping Linear": 0, "Stiffness Rotational": 650, "Damping Rotational": 38 } }, "Location Arm":             [-0.1, 0.9, 0.0],'],
    "strut-bushings": ["generic/suspension/MacPhersonStrut.json", '"Location Chassis":         [-0.300, 0.520, -0.059],', '"Mass": 2.5, "Radius": 0.015, "Inertia": [0.04, 0.04, 0.002], "Bushing Data": { "Stiffness Linear": 5e7, "Damping Linear": 2.5e4, "Stiffness Rotational": 8e4, "Damping Rotational": 400, "DOF": { "Stiffness Linear": 0, "Damping Linear": 0, "Stiffness Rotational": 500, "Damping Rotational": 30 } }, "Location Chassis": [-0.300, 0.520, -0.059],', '"Location Chassis Front":   [0.220, 0.520, -0.156],', '"Bushing Data": { "Stiffness Linear": 7e7, "Damping Linear": 3.5e4, "Stiffness Rotational": 1e5, "Damping Rotational": 500, "DOF": { "Stiffness Linear": 0, "Damping Linear": 0, "Stiffness Rotational": 900, "Damping Rotational": 45 } }, "Location Chassis Front": [0.220, 0.520, -0.156],'],
    "sae-bushings": ["uaz/suspension/UAZBUS_RearSAELeafspringAxle.json", '"Stiffness Bias":                             1,', '"Stiffness Bias": 1, "Shackle Bushing Data": { "Stiffness Linear": 3e7, "Damping Linear": 1.5e4, "Stiffness Rotational": 6e4, "Damping Rotational": 300, "DOF": { "Stiffness Linear": 0, "Damping Linear": 0, "Stiffness Rotational": 400, "Damping Rotational": 20 } }, "Clamp Bushing Data": { "Stiffness Linear": 7e7, "Damping Linear": 3.5e4, "Stiffness Rotational": 1e5, "Damping Rotational": 500, "DOF": { "Stiffness Linear": 0, "Damping Linear": 0, "Stiffness Rotational": 900, "Damping Rotational": 45 } }, "Leafspring Bushing Data": { "Stiffness Linear": 5e7, "Damping Linear": 2.5e4, "Stiffness Rotational": 8e4, "Damping Rotational": 400, "DOF": { "Stiffness Linear": 0, "Damping Linear": 0, "Stiffness Rotational": 500, "Damping Rotational": 30 } },', '"Lateral Stiffness":           1026438.85771329', '"Lateral Stiffness": 1e5', '[0.000532413, 0.000655461, 0.0011722]', '[1, 1, 1]'],
    "sae-toebar-bushings": ["uaz/suspension/UAZBUS_FrontSAELeafspringAxle.json", '"Stiffness Bias":                             1,', '"Stiffness Bias": 1, "Shackle Bushing Data": { "Stiffness Linear": 3e7, "Damping Linear": 1.5e4, "Stiffness Rotational": 6e4, "Damping Rotational": 300, "DOF": { "Stiffness Linear": 0, "Damping Linear": 0, "Stiffness Rotational": 400, "Damping Rotational": 20 } }, "Clamp Bushing Data": { "Stiffness Linear": 7e7, "Damping Linear": 3.5e4, "Stiffness Rotational": 1e5, "Damping Rotational": 500, "DOF": { "Stiffness Linear": 0, "Damping Linear": 0, "Stiffness Rotational": 900, "Damping Rotational": 45 } }, "Leafspring Bushing Data": { "Stiffness Linear": 5e7, "Damping Linear": 2.5e4, "Stiffness Rotational": 8e4, "Damping Rotational": 400, "DOF": { "Stiffness Linear": 0, "Damping Linear": 0, "Stiffness Rotational": 500, "Damping Rotational": 30 } },', '"Lateral Stiffness":           947482.0', '"Lateral Stiffness": 1e5', '[0.000532413, 0.000655461, 0.0011722]', '[1, 1, 1]'],
    "vehicle-frame": ["hmmwv/suspension/HMMWV_DoubleWishboneFront.json", '"Vehicle-Frame Inertia": false', '"Vehicle-Frame Inertia": true'],
};
const tables = {
    rigid: "axle-rigid.csv", leaf: "axle-leaf.csv", sae: "axle-sae.csv", guided: "axle-guided.csv", truck: "axle-truck.csv",
    solid: "axle-solid.csv", generic: "axle-generic.csv", double: "axle-double.csv", strut: "axle-strut.csv",
    "trailer-hitch": "trailer-hitch.csv", "trailer-fifth": "trailer-fifth.csv",
    single: "axle-single.csv", multilink: "axle-multilink.csv", three: "axle-three.csv", semi: "axle-semi.csv", unsolved: "axle-unsolved.csv", arb: "axle-arb.csv",
};
const methods = {
    RigidSuspension: "addRigidAxle", RigidPinnedAxle: "addRigidAxle",
    LeafspringAxle: "addLeafspringAxle", ToeBarLeafspringAxle: "addLeafspringAxle",
    SAELeafspringAxle: "addSaeAxle", SAEToeBarLeafspringAxle: "addSaeAxle",
    DeDionAxle: "addGuidedAxle", ToeBarDeDionAxle: "addGuidedAxle", PushPipeAxle: "addGuidedAxle",
    ToeBarPushPipeAxle: "addGuidedAxle", RigidPanhardAxle: "addGuidedAxle", ToeBarRigidPanhardAxle: "addGuidedAxle",
    SolidThreeLinkAxle: "addTruckAxle", SolidBellcrankThreeLinkAxle: "addTruckAxle", SolidAxle: "addSolidAxle",
    GenericWheeledSuspension: "addGenericAxle", HendricksonPRIMAXX: "addGenericAxle",
    DoubleWishbone: "addDoubleWishbone", DoubleWishboneReduced: "addReducedAxle", SingleWishbone: "addSingleWishbone",
    MacPhersonStrut: "addMacPhersonStrut", MultiLink: "addMultiLink", ThreeLinkIRS: "addThreeLinkIRS",
    SemiTrailingArm: "addSemiTrailingArm",
};

const qmul = (a, b) => [
    a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3], a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
    a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1], a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0]];
const qaxis = (axis, angle) => [Math.cos(angle / 2), ...axis.map(v => v * Math.sin(angle / 2))];
const qconj = q => [q[0], -q[1], -q[2], -q[3]];
const qrot = (q, v) => qmul(qmul(q, [0, ...v]), qconj(q)).slice(1);
const rotationError = (a, b) => {
    const d = qmul(a, qconj(b));
    return 2 * Math.hypot(d[1], d[2], d[3]);
};
const position = [0.7, -0.4, 0.3];
const orientation = qmul(qmul(qaxis([0, 0, 1], 0.4), qaxis([0, 1, 0], -0.05)), qaxis([1, 0, 0], 0.05));

const worst = {};
let context = "";
function check(name, error, tolerance) {
    assert.ok(error <= tolerance, `${context}: ${name}: error ${error} above ${tolerance}`);
    worst[name] = Math.max(worst[name] ?? 0, error);
}

// "suspension.json+bar.json" also installs an anti-roll bar at (1.4, 0, -0.1) and loads the right spindle with -0.5 times the left load.
async function trailerStand(spec, read) {
    const fifth = spec.startsWith("trailer:fifth:");
    const file = spec.slice(fifth ? 14 : 8);
    const text = await read(file);
    // Every input file that the manifest or a file that it names mentions, to two levels. A mesh counts where the file exists.
    const parts = {};
    const queue = [text];
    while (queue.length) {
        for (const field of queue.pop().split('"').filter((_, i) => i % 2 === 1)) {
            if (field in parts || !/\.(json|obj)$/.test(field)) continue;
            let body;
            try { body = await read(field); } catch { continue; }
            parts[field] = body;
            if (field.endsWith(".json")) queue.push(body);
        }
    }
    if (fifth) {
        const connector = text.match(/"Connector"\s*:\s*\{\s*"Input File"\s*:\s*"([^"]+)"/)[1];
        assert.ok(parts[connector].includes("ChassisConnectorHitch"));
        parts[connector] = parts[connector].replace("ChassisConnectorHitch", "ChassisConnectorFifthWheel");
    }
    const system = await createShaftCoupledSystem(module, [0, 0, -9.81]);
    const { world } = system;
    world.setJointSolver("bb");
    const front = world.addChassis(await read("hmmwv/chassis/HMMWV_Chassis.json"),
        { position, rotation: orientation, fixed: true, omitContact: true });
    const trailer = system.addTrailer(front, text, parts);
    const brakes = trailer.axles.flatMap(a => a.brakes).filter(b => b !== null).length;
    return { system, world, axle: trailer.axles[0].axle, scale: 1, rear: trailer.chassis.body, brakes };
}

async function stand(spec, spin = [4, -6]) {
    const read = name => readFile(new URL("../../data/vehicle/" + name, import.meta.url), "utf8");
    if (spec.startsWith("trailer:")) return trailerStand(spec, read);
    const [name, barFile] = spec.split("+");
    const compiled = name.startsWith("compiled:"), file = name.replace("compiled:", "");
    let json;
    if (file.startsWith("variant:")) {
        const [source, ...pairs] = variants[file.slice(8)];
        json = await read(source);
        for (let k = 0; k < pairs.length; k += 2) {
            assert.ok(json.includes(pairs[k]), `${file}: nothing to replace`);
            json = json.replaceAll(pairs[k], () => pairs[k + 1]);
        }
    } else json = await read(file);
    const template = json.match(/"Template"\s*:\s*"([^"]+)"/)[1];
    const system = await createShaftCoupledSystem(module, [0, 0, -9.81]);
    const { world } = system;
    world.setJointSolver("bb");
    const chassis = world.addBody({ mass: 2000, position, fixed: true });
    world.setOrientation(chassis, orientation);
    // SAELeafspringAxle::Create stores "Leafspring Bushing Data" in the shackle bushings: the compiled quirks of addSuspension.
    const axle = compiled || file.startsWith("variant:sae-")
        ? system.addSuspension(chassis, json, [1.3, 0, 0.05], spin, undefined, { compiledQuirks: true })
        : system[methods[template]](chassis, json, [1.3, 0, 0.05], spin);
    if (barFile) {
        const supports = file.includes("Reduced") ? axle.uprights : axle.lower;
        world.addAntirollBar(chassis, supports, await read(barFile), [1.4, 0, -0.1]);
    }
    return { system, world, axle, scale: barFile ? -0.5 : 1 };
}

// Bodies and spring-dampers are listed until the handle is out of range.
function count(read) {
    let n = 0;
    for (;;) {
        try { read(n); } catch (error) { assert.ok(error instanceof RangeError); return n; }
        n++;
    }
}
const bodyStates = world => Array.from({ length: count(i => world.state(i)) }, (_, i) => world.state(i));
const springs = world => Array.from({ length: count(i => world.springState(i)) }, (_, i) => {
    const s = world.springState(i);
    return [s.length, s.velocity, s.force];
});
// The spring-damper of each TSDA of the table (rows of kind 3, in system order), matched by unordered end points and
// rest length in the assembled state, as the native replay matches them; the samples keep this match.
function matchSprings(rows, world) {
    const free = Array.from({ length: count(i => world.springState(i)) }, (_, i) => i);
    const distance = (p, q) => Math.hypot(p[0] - q[0], p[1] - q[1], p[2] - q[2]);
    return rows.filter(r => r[1] === 3).map(row => {
        const ends = [row.slice(2, 5), row.slice(5, 8)];
        let best = 0, cost = Infinity;
        free.forEach((i, k) => {
            const { points: [a, b], restLength } = world.springGeometry(i);
            const straight = Math.max(distance(a, ends[0]), distance(b, ends[1]));
            const swapped = Math.max(distance(a, ends[1]), distance(b, ends[0]));
            const c = Math.min(straight, swapped) + Math.abs(restLength - row[8]);
            if (c < cost) [best, cost] = [k, c];
        });
        check("spring anchors and rest length", cost, ASSEMBLY);
        return free.splice(best, 1)[0];
    });
}

function compareAssembly(rows, { world }, rotationTolerance) {
    const summary = rows.find(r => r[1] === 0);
    const states = bodyStates(world).slice(1);
    assert.equal(states.length, summary[2], `${context}: bodies`);
    assert.equal(count(i => world.springState(i)), summary[4], `${context}: TSDA`);
    const free = states.slice();
    for (const row of rows.filter(r => r[1] === 1)) {
        const [p, q0] = [row.slice(3, 6), row.slice(6, 10)];
        const norm = Math.hypot(...q0), q = q0.map(v => v / norm);
        // A body with products of inertia holds the principal frame of its tensor, so its axes differ from
        // Chrono's; the native replay compares its world tensor instead.
        const full = row.slice(13, 16).some(v => Math.abs(v) >= 1e-12);
        let best = 0, cost = Infinity;
        free.forEach((s, k) => {
            const c = Math.hypot(...s.position.map((v, j) => v - p[j])) + (full ? 0 : rotationError(s.orientation, q));
            if (c < cost) [best, cost] = [k, c];
        });
        const [s] = free.splice(best, 1);
        check("body position", Math.hypot(...s.position.map((v, j) => v - p[j])), ASSEMBLY);
        if (!full) check("body rotation", rotationError(s.orientation, q), rotationTolerance);
    }
}

function sample({ world, axle }) {
    const values = [], lateral = [], toe = [], camber = [];
    axle.spindles.forEach((id, side) => {
        const s = world.state(id);
        values.push(...s.position, ...s.orientation, ...s.velocity, ...s.angularVelocity);
        const a = qrot(qconj(orientation), qrot(s.orientation, [0, 1, 0]));
        toe.push(Math.atan2(-a[0], a[1]));
        camber.push(Math.asin(a[2]));
        lateral.push(qrot(qconj(orientation), s.position.map((v, j) => v - position[j]))[1]);
    });
    return [...values, lateral[0] - lateral[1], toe[0], camber[0], toe[1], camber[1]];
}

function compareSample(row, stand, tolerance) {
    const ours = sample(stand);
    for (let side = 0; side < 2; side++) {
        const a = ours.slice(13 * side, 13 * side + 13), b = row.slice(5 + 13 * side, 18 + 13 * side);
        check("spindle position", Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]), tolerance);
        check("spindle rotation", rotationError(a.slice(3, 7), b.slice(3, 7)), tolerance);
        for (let k = 7; k < 13; k++) check("spindle velocity", Math.abs(a[k] - b[k]), Math.max(bounds.velocity, tolerance));
    }
    for (let k = 0; k < 5; k++) check("track, toe, camber", Math.abs(ours[26 + k] - row[31 + k]), tolerance);
    const expected = Array.from({ length: row[36] }, (_, i) => row.slice(37 + 3 * i, 40 + 3 * i));
    const actual = springs(stand.world);
    assert.equal(actual.length, expected.length, `${context}: spring count`);
    assert.equal(stand.pairing.length, expected.length, `${context}: spring count`);
    expected.forEach((e, i) => {
        const a = actual[stand.pairing[i]];
        check("spring length", Math.abs(a[0] - e[0]), tolerance);
        check("spring velocity", Math.abs(a[1] - e[1]), Math.max(bounds.velocity, tolerance));
        check("spring force", Math.abs(a[2] - e[2]), bounds.force);
    });
    if (stand.rear !== undefined) {
        // The 13 values of the trailer chassis follow the springs.
        const at = 37 + 3 * row[36], e = row.slice(at, at + 13), s = stand.world.state(stand.rear);
        check("trailer position", Math.hypot(...s.position.map((v, j) => v - e[j])), tolerance);
        check("trailer rotation", rotationError(s.orientation, e.slice(3, 7)), tolerance);
        [...s.velocity, ...s.angularVelocity].forEach((v, j) =>
            check("trailer velocity", Math.abs(v - e[7 + j]), Math.max(bounds.velocity, tolerance)));
    }
}

function step(stand, load) {
    stand.axle.spindles.forEach((id, side) => stand.world.applyForce(id, [0, 0, side === 1 ? load * stand.scale : load]));
    stand.system.step(DT);
}

async function replay(family, files, rotationTolerance = ASSEMBLY) {
    const table = (await readFile(new URL(tables[family], import.meta.url), "utf8"))
        .trim().split("\n").map(line => line.split(",").map(Number));
    assert.equal(table.at(-1)[0] + 1, files.length);
    for (const [index, file] of files.entries()) {
        if (file === null) continue;
        const rows = table.filter(r => r[0] === index);
        const s = await stand(file);
        context = file;
        compareAssembly(rows, s, rotationTolerance);
        s.pairing = matchSprings(rows, s.world);
        const samples = rows.filter(r => r[1] === 5)[Symbol.iterator]();
        context = `${file} step 0`;
        compareSample(samples.next().value, s, ASSEMBLY);
        // The front wishbone of the HMMWV with an anti-roll bar reaches a dead centre of its droplink at step 33 (axle_replay.rs).
        const steps = file.startsWith("hmmwv/suspension/HMMWV_DoubleWishboneFront.json+") ? 10 : 160;
        let done = 0;
        for (const load of LOADS) {
            for (let k = 1; k <= 40 && done < steps; k++) {
                done++;
                step(s, load);
                if (![1, 10, 40].includes(k)) continue;
                const row = samples.next().value;
                assert.equal(row[4], load);
                context = `${file} step ${row[2]} load ${load}`;
                compareSample(row, s, bounds.position);
            }
        }
        assert.ok(steps < 160 || samples.next().done);
    }
    return table.length;
}

let total = 0;
for (const [family, files] of Object.entries(families)) total += await replay(family, files);

// Every template with bushing data, restarted from the compiled state of each row (axle_replay.rs). Each window installs a new
// axle whose spins give the axle shafts their speeds, sets the body states and steps to the next row.
{
    const files = ["tierod-bushing", "semi-bushing", "strut-bushings", "multilink-bushings", "single-bushings",
        "primaxx-bushings", "three-bushings", "sae-bushings", "sae-toebar-bushings"].map(name => `variant:${name}`);
    const table = (await readFile(new URL("axle-restart.csv", import.meta.url), "utf8"))
        .trim().split("\n").map(line => line.split(",").map(Number));
    assert.equal(table.at(-1)[0] + 1, files.length);
    total += table.length;
    const limit = { position: 1e-6, velocity: 1e-4 };
    for (const [index, file] of files.entries()) {
        const rows = table.filter(r => r[0] === index);
        const parts = rows.filter(r => r[1] === 1);
        const states = rows.filter(r => r[1] === 6);
        assert.equal(states.length, 9);
        let bodies;
        for (let w = 0; w + 1 < states.length; w++) {
            const [from, to] = [states[w], states[w + 1]];
            context = `${file} steps ${from[2]} to ${to[2]}`;
            // The speed of an axle shaft (ChShaftBodyRotation) is opposite to the spin of its spindle.
            const s = await stand(file, from.slice(5, 7).map(v => -v));
            // The first window starts at the assembly: its spinning spindles tell apart bodies with one center of mass. The
            // later axles have the same body IDs.
            if (w === 0) {
                const free = bodyStates(s.world).map((state, id) => ({ id, ...state })).slice(1);
                assert.equal(free.length, parts.length);
                bodies = parts.map((row, i) => {
                    const spin = from.slice(17 + 13 * i, 20 + 13 * i);
                    const k = free.findIndex(b => Math.hypot(...b.position.map((v, j) => v - row[3 + j])) < 1e-9
                        && Math.hypot(...b.angularVelocity.map((v, j) => v - spin[j])) < 1e-9);
                    assert.ok(k >= 0, `${context}: a body for each row`);
                    const [b] = free.splice(k, 1);
                    // The turn from the Chrono axes to the principal axes that a body with products of inertia has here.
                    return { id: b.id, turn: qmul(qconj(row.slice(6, 10)), b.orientation) };
                });
            }
            bodies.forEach(({ id, turn }, k) => {
                const v = from.slice(7 + 13 * k, 20 + 13 * k);
                s.world.setPosition(id, v.slice(0, 3));
                s.world.setOrientation(id, qmul(v.slice(3, 7), turn));
                s.world.setVelocity(id, v.slice(7, 10));
                s.world.setAngularVelocity(id, v.slice(10, 13));
            });
            for (let k = 0; k < 20; k++) step(s, from[4]);
            bodies.forEach(({ id, turn }, k) => {
                const v = to.slice(7 + 13 * k, 20 + 13 * k), b = s.world.state(id);
                check("restarted position", Math.hypot(...b.position.map((x, j) => x - v[j])), limit.position);
                check("restarted rotation", rotationError(b.orientation, qmul(v.slice(3, 7), turn)), limit.position);
                check("restarted velocity", Math.hypot(...b.velocity.map((x, j) => x - v[7 + j])), limit.velocity);
                check("restarted angular velocity",
                    Math.hypot(...b.angularVelocity.map((x, j) => x - v[10 + j])), limit.velocity);
            });
        }
    }
}

// The VW van arm diverges in Chrono and in Rust alike (axle_replay.rs): both reach speeds above 20 m/s within 10 steps.
{
    const s = await stand("VW_microbus/json/van_SemiTrailingArm.json");
    let fastest = 0;
    for (let k = 0; k < 10; k++) {
        step(s, 0);
        for (const state of bodyStates(s.world)) fastest = Math.max(fastest, Math.hypot(...state.velocity));
    }
    assert.ok(fastest > 20, `van: fastest body ${fastest}`);
}
console.log(`Replayed ${total} rows of ${Object.keys(families).length} suspension families`);
for (const [name, error] of Object.entries(worst)) console.log(`  ${name}: largest error ${error.toExponential(2)}`);

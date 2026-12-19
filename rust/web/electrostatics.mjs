// Reproduce src/demos/fea/demo_FEA_electrostatics.cpp. Redirect stdout to a
// legacy VTK file. Diagnostics go to stderr so they cannot corrupt the grid.
import { readFile } from "node:fs/promises";
import { parseMesh } from "./chrono.mjs";

const file = name => new URL(name, import.meta.url);
const source = await readFile(file("chrono_rs.wasm"));
const text = await readFile(file("electrostatics.INP"), "utf8");
const quadratic = process.argv[2] === "--quadratic";
const grid = await parseMesh(source, quadratic ? "abaqus10" : "abaqus", text);

// Match Chrono's unit permittivity and electrode voltages. The input deck
// also contains an unrelated heat-transfer step with a different offset.
const voltage = 21;
const prescribed = new Map();
for (const [name, potential] of [["IMPV1", 0], ["IMPV2", voltage]]) {
    const nodes = grid.sets.get(name);
    if (!nodes?.length) throw new Error(`Missing electrode ${name}`);
    for (const id of nodes) {
        if (prescribed.has(id)) throw new Error(`Overlapping electrodes at node ${id}`);
        prescribed.set(id, potential);
    }
}

const { values, reactions, energy } = grid.solveField({ coefficient: 1, prescribed, tolerance: 1e-10 });
for (const [id, potential] of prescribed) {
    if (values[id] !== potential) throw new Error(`Incorrect potential at electrode node ${id}`);
}
const charge = name => grid.sets.get(name).reduce((sum, id) => sum + reactions[id], 0);
const groundCharge = charge("IMPV1");
const highCharge = charge("IMPV2");
const chargeError = Math.abs(groundCharge + highCharge) / Math.abs(highCharge);
// For a source-free dielectric, U = 1/2 sum_i V_i Q_i.
const energyError = Math.abs(energy - 0.5 * voltage * highCharge) / energy;
console.error(JSON.stringify({
    nodes: grid.points.length, elements: grid.tetrahedra.length,
    groundCharge_C: groundCharge, highCharge_C: highCharge,
    energy_J: energy, capacitance_F: highCharge / voltage,
    relativeChargeError: chargeError, relativeEnergyError: energyError,
}));
if (!(groundCharge < 0 && highCharge > 0 && energy > 0 && chargeError < 1e-7 && energyError < 1e-7)) {
    throw new Error("Electrode charge or field energy is inconsistent");
}
process.stdout.write(grid.fieldVtk(values, "potential_V", "electric_field_V_m"));

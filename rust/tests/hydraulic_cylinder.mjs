// The cylinder geometry of createHydraulic: the replay of hydraulic_cylinder.rs on the same compiled rows. Tolerance as
// hydraulic_cylinder.rs.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createHydraulic } from "../web/chrono.mjs";

const source = await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm");
const TOL = 1e-15;
let worst = 0, count = 0;
for (const line of (await readFile(new URL("hydraulic-cylinder.csv", import.meta.url), "utf8")).trim().split("\n")) {
    const v = line.split(",").map(Number), [pistonDiameter, rodDiameter, a, b, stroke, speed] = v;
    const circuit = await createHydraulic(source, { cylinder: { pistonDiameter, rodDiameter, lengths: [a, b] } });
    const force = circuit.evaluate({ spool: 0, pressure: [v[6], v[7], 0], stroke, speed }).force;
    const got = [...circuit.getAreas(), ...circuit.computeChamberLengths(stroke), ...circuit.computeChamberVolumes(stroke), force];
    got.forEach((g, i) => {
        const e = Math.abs((g - v[8 + i]) / v[8 + i]);
        assert.ok(e <= TOL, `column ${8 + i}: ${g} against ${v[8 + i]}`);
        worst = Math.max(worst, e);
    });
    // A closed chamber and a stroke that is not a number.
    for (const bad of [-a, b, NaN]) assert.throws(() => circuit.computeChamberLengths(bad), RangeError);
    assert.throws(() => circuit.computeChamberVolumes(b), RangeError);
    count++;
}
assert.equal(count, 9);
console.log(`hydraulic cylinder: ${count} states, largest relative error ${worst.toExponential(3)}`);

// Replay models-generic-suspension.csv through WebAssembly: the descriptions of the Generic suspension classes from
// createVehicleModels, installed with addSuspension on the chassis of the generator. The native replay is
// models_generic_suspension.rs; the tolerance is the same.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createVehicleModels } from "../web/chrono.mjs";
import { compare, dump, rowsOf, stand } from "./common/installed.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const TOLERANCE = 1e-13;
const CLASSES = [["Generic_RigidSuspension", 5], ["Generic_RigidPinnedAxle", 10], ["Generic_MacPhersonStrut", 19],
    ["Generic_SolidAxle", 35], ["Generic_HendricksonPRIMAXX", 26]];
const text = await readFile(new URL("models-generic-suspension.csv", import.meta.url), "utf8");
const models = await createVehicleModels(module);
let count = 0, worst = 0;
for (const [variant, [name, getters]] of CLASSES.entries()) {
    const expected = rowsOf(text, variant), json = models.json(name);
    assert.equal(expected.filter(r => r.kind === "G").length, getters, name);
    const s = await stand(module, json);
    worst = Math.max(worst, compare(dump(s, expected), expected, TOLERANCE, name));
    count += expected.length;
    // A damaged description adds nothing.
    for (const [old, now] of [['"Mass":', '"Mass":-'], ['"Mass":', '"Weight":'], ['"Template":"', '"Template":"No']]) {
        assert.throws(() => s.system.addSuspension(0, json.replace(old, now), [0, 0, 0], [0, 0]), name);
        assert.throws(() => s.world.state(1 + expected.filter(r => r.kind === "B").length), RangeError);
    }
}
assert.equal(count, text.trim().split("\n").length);
assert.throws(() => models.json("Generic_RigidSuspensio"));
console.log(`${count} rows, largest relative error ${worst.toExponential(1)}`);

// ChParserOpenSim stand-in joints and controller records through Wasm against
// parser-opensim-standin.csv (src/tests/rust/parser-opensim-standin.sh): body
// reference frames, joint types, stand-in flags, kinds and frames within 1e-12.
// Usage: node rust/tests/parser_opensim_standin.mjs path/to/chrono_rs.wasm
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import { parseOpenSim } from "../web/chrono.mjs";

const wasm = await WebAssembly.compile(readFileSync(process.argv[2]));
const read = path => readFileSync(new URL(path, import.meta.url), "utf8");
const decks = ["../../data/opensim/triple_revolute.osim", "../../data/opensim/test.osim", "../../data/opensim/point-actuator.osim",
    "../../data/opensim/torque-actuator.osim", "parser-opensim-standin.osim"].map(read);
const csv = read("parser-opensim-standin.csv").trim().split("\n").map(l => l.split(","));
const rows = (c, kind) => csv.filter(f => f[0] === String(c) && f[1] === kind).map(f => f.slice(2));
const kinds = ["PinJoint", "BallJoint", "UniversalJoint", "WeldJoint"];
let largest = 0;
const compare = (frame, want) => [...frame.position, ...frame.rotation].forEach((x, i) => {
    largest = Math.max(largest, Math.abs(x - Number(want[i])));
});
for (const [c, deck] of decks.entries()) {
    const model = await parseOpenSim(wasm, deck);
    const bodies = rows(c, "body");
    assert.equal(model.bodies.length, bodies.length);
    model.bodies.forEach((b, i) => { assert.equal(b.name, bodies[i][1]); compare(b.reference, bodies[i].slice(2)); });
    const joints = rows(c, "joint");
    assert.equal(model.joints.length, joints.length);
    model.joints.forEach((j, i) => {
        const [, name, type, standin, kind, ...frame] = joints[i];
        assert.deepEqual([j.name, j.type, j.standin, j.kind], [name, type, standin === "1", kinds[Number(kind)]]);
        compare(j.frame, frame);
    });
    assert.deepEqual(model.actuators, rows(c, "force").map(r => r[1]));
    // The C++ reads no ControllerSet; the records come back as data.
    const value = [undefined, undefined, 9.8, 1, undefined][c];
    assert.deepEqual(model.controllers, value === undefined ? [] :
        [{ type: "PrescribedController", name: "prescribedcontroller_", actuators: ["grav"], constants: [value] }]);
}
assert.ok(largest <= 1e-12, `largest error ${largest}`);
await assert.rejects(parseOpenSim(wasm, decks[4].replace("<FreeJoint name=\"free3\">", "<Free name=\"free3\">").replace("</FreeJoint>", "</Free>")));
console.log(`parser opensim standin: ${csv.length} rows, largest error ${largest}`);

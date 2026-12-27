// Same live assembly, clock and refusal as system_output.rs.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const s = await createSystem(await readFile(process.argv[2]));
const a = s.addBody({}), old = s.addBody({ position: [0, 1, 0] }), b = s.addBody({ position: [2, 0, 0] });
s.removeBody(old);
s.setChTime(0.25);
s.addSpring(a, b, 1, 10, 0);
s.addDistance(a, b, 1.5);
const x = s.addShaft({ angle: 3, speed: 2, torque: 4 });
const y = s.addShaft();
s.addShaftGear(x, y, 2);
for (const [kind, index, name] of [["body", a, "base"], ["spring", 0, "elastic"], ["joint", 0, "rod"], ["shaft", x, "rotor"]])
    s.setItemName({ kind, index }, name);
assert.throws(() => s.writeOutput(7), RangeError);
s.openOutput({ format: "ascii" });
assert.throws(() => s.writeOutput(2 ** 31), RangeError);
assert.equal(s.writeOutput(7), true);
const text = s.finishOutput();
assert.equal(text.match(/^Body /gm).length, 2);
for (const expected of ["Time: 0.25\n", "'base'", "'elastic'", "'rod'", "'rotor'", "POS/VEL/ACC: 3 2 0"])
    assert.ok(text.includes(expected), text);
s.openOutput({ format: "ascii", mode: "series" });
assert.equal(s.writeOutput(7), true);
const before = s.finishOutput();
s.removeSpring(0);
assert.equal(s.writeOutput(8), false);
assert.equal(s.finishOutput(), before);
s.openOutput();
assert.equal(s.writeOutput(7), true);
assert.deepEqual(Array.from(s.finishOutput().slice(0, 4)), [137, 72, 68, 70]);

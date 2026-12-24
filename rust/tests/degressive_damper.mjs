// Replays degressive-damper.csv through the browser API, as degressive_damper.rs does natively: addTsda with the port
// keys of DegressiveDamperForce, the checkpoint of a shock with a coefficient per stroke, and describeMbsYaml with the
// matching YAML keys. Usage: node degressive_damper.mjs [chrono_rs.wasm]
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem, describeMbsYaml } from "../web/chrono.mjs";

const here = new URL(".", import.meta.url);
const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? new URL("../../target/wasm32-unknown-unknown/release/chrono_rs.wasm", here)));
// Relative to max(1, |force|): the bodies carry the speed, so the sampled extension speed is exact.
const TOLERANCE = 1e-14;
const rows = (await readFile(new URL("degressive-damper.csv", here), "utf8")).trim().split("\n").map(l => l.split(",").map(Number));
assert.equal(rows.length, 66);
let worst = 0;
for (const [id, c, e, dc, de, speed, force] of rows) {
    const law = {
        ...(id === 0 || id === 2 ? { "Damping Coefficient": c }
            : { "Damping Coefficient Compression": c, "Damping Coefficient Expansion": e }),
        ...(id >= 2 ? { "Degressivity Compression": dc, "Degressivity Expansion": de } : {}),
    };
    const world = await createSystem(module, [0, 0, 0]);
    const a = world.addBody({ fixed: true }), b = world.addBody({ mass: 1, position: [1, 0, 0] });
    world.setVelocity(b, [speed, 0, 0]);
    const spring = world.addTsda(a, b, [0, 0, 0], [0, 0, 0], JSON.stringify(law));
    const error = Math.abs(world.springState(spring).force - force) / Math.max(1, Math.abs(force));
    assert.ok(error <= TOLERANCE, `${id} at ${speed}: ${error}`);
    worst = Math.max(worst, error);
    if (id === 3 && Math.abs(speed) === 2) {
        const copy = await createSystem(module, [0, 0, 0]);
        copy.restore(world.checkpoint());
        for (let i = 0; i < 3; i++) { world.step(1e-3); copy.step(1e-3); }
        assert.deepEqual(copy.state(b), world.state(b));
    }
    for (const bad of [{ ...law, "Damping Coefficient Expansion": -1 }, { "Damping Coefficient Compression": 1 },
        { "Damping Coefficient": 1, "Damping Coefficient Compression": 1, "Damping Coefficient Expansion": 1 }])
        assert.throws(() => world.addTsda(a, b, [0, 0, 0], [0, 0, 0], JSON.stringify(bad)));
}
const yaml = `chrono-version: 11.0
model:
  bodies:
    - name: a
      location: [0, 0, 0]
      fixed: true
    - name: b
      location: [1, 0, 0]
      mass: 1
      inertia:
        moments: [1, 1, 1]
  tsdas:
    - name: shock
      body1: a
      body2: b
      point1: [0, 0, 0]
      point2: [1, 0, 0]
      damping_coefficient_compression: 12
      damping_coefficient_expansion: 26
      degressivity_compression: 3
      degressivity_expansion: 1
`;
const { rows: description } = await describeMbsYaml(module, "model", "model.yaml", yaml);
const force = Object.fromEntries((description instanceof Map ? [...description] : Object.entries(description))
    .filter(([k]) => k.includes(".force.")).map(([k, v]) => [k.split(".force.")[1], v]));
assert.equal(force.type, "DegressiveDamper");
assert.deepEqual([force.c, force.c_expansion, force.compression, force.expansion].map(Number), [12, 26, 3, 1]);
console.log(`degressive damper: ${rows.length} rows, largest relative error ${worst.toExponential(2)}`);

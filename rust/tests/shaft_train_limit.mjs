// The limit of the shaft train exports: 65,536 shafts, links, converters, engines and transmissions in one instance.
// The largest accepted train steps with the Wasm memory below 96 MiB, one more item is refused with the train unchanged,
// and invalid shafts and links are refused.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";

const module = await WebAssembly.compile(await readFile(process.argv[2] ??
    "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const raw = (await WebAssembly.instantiate(module, {})).exports;
const limit = 65536;

// Invalid shafts and links change nothing.
assert.equal(raw.shaft_add(0, 0, 0, 0, false), 0);
assert.equal(raw.shaft_add(1, NaN, 0, 0, false), 0);
assert.equal(raw.shaft_add(1, 0, 0, 0, false), 1);
assert.equal(raw.shaft_link(0, 0, false, 2, 0), 0);
assert.equal(raw.shaft_link(0, 1, false, 2, 0), 0);
assert.equal(raw.shaft_link_count(), 0);
assert.equal(raw.shaft_add(1, 0, 0, 0, true), 1);
// Fill the train: two shafts, then gears up to the limit.
for (let i = 2; i < limit; ++i) assert.equal(raw.shaft_link(0, 1, false, 2, 0), 1, `link ${i}`);
assert.equal(raw.shaft_link_count(), limit - 2);
// One item more is refused by every adder, with the train unchanged.
assert.equal(raw.shaft_add(1, 0, 0, 0, false), 0);
assert.equal(raw.shaft_link(0, 1, true, 1, 1), 0);
assert.equal(raw.shaft_motor_add(0, 1, 0, 1, Infinity), -1);
assert.equal(raw.shaft_torsion_load_add(0, 1, 1, 1), -1);
assert.equal(raw.shaft_clutch_add(0, 1), -1);
assert.equal(raw.shaft_torsion_compiled_add(0, 1, 1, 1, 0), 0);
assert.equal(raw.shaft_elastic_gear(0, 1, 1, 1, 1, 1, 0, 1), 0);
assert.equal(raw.phased_gear_add(0, 1, 2), -1);
assert.equal(raw.shaft_link_count(), limit - 2);
assert.equal(raw.shaft_read(1, 0), 0);
// The largest train steps (the gears hold shaft 0 at rest against the fixed shaft 1).
assert.equal(raw.shaft_step(1e-3), 1);
const bytes = raw.memory.buffer.byteLength;
assert.ok(bytes <= 96 * 2 ** 20, `${bytes} bytes`);
console.log(`shaft_train_limit: ${limit} items, ${(bytes / 2 ** 20).toFixed(1)} MiB`);

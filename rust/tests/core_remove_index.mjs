// ChSystem::RemoveBody at the start, the middle and the end of the body list through Wasm: the same table as
// core_remove_index.rs (core-remove-index.csv). Integers: every value must match exactly.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("core-remove-index.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 27);

const sys = await createSystem(module, [0, 0, 0]);
for (let m = 1; m <= 6; ++m) assert.equal(sys.addBody({ mass: m }), m - 1);
for (let change = 0; change <= 5; ++change) {
    if (change === 1) sys.removeBody(sys.bodyList()[0]);
    if (change === 2) sys.removeBody(sys.bodyList()[2]);
    if (change === 3) sys.removeBody(sys.bodyList().at(-1));
    if (change >= 4) assert.equal(sys.addBody({ mass: change + 3 }), change + 2);
    const list = sys.bodyList();
    const expected = rows.filter(r => r[0] === change);
    assert.equal(list.length, expected.length);
    expected.forEach(([, position, mass, cppIndex, count], k) => {
        assert.equal(position, k);
        assert.equal(sys.itemCounts().bodies, count);
        // A body added before the removals keeps its index in both programs; a body added later gets the C++ list
        // size as index (ChSystem.cpp:179), here an index not used before.
        assert.equal(list[k], mass <= 6 ? cppIndex : mass - 1);
    });
}
// A removed handle is refused, and the list of an empty world is empty.
assert.throws(() => sys.removeBody(0));
sys.clear();
assert.deepEqual(sys.bodyList(), []);
console.log("core_remove_index: list positions match");
// A removed body has no sleep limits: the raw export refuses its index as it refuses an unknown one.
{
    let exports = null;
    const real = WebAssembly.instantiate.bind(WebAssembly);
    WebAssembly.instantiate = async (...args) => {
        const result = await real(...args);
        exports = (result.instance ?? result).exports;
        return result;
    };
    const world = await createSystem(module, [0, 0, 0]);
    WebAssembly.instantiate = real;
    world.addBody({ mass: 1 });
    world.addBody({ mass: 2 });
    world.removeBody(0);
    assert.equal(exports.body_sleep_limits(0), 0);
    assert.equal(exports.body_sleep_limits(9), 0);
    assert.equal(exports.body_sleep_limits(1), 4);
}

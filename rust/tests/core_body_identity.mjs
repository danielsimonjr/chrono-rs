// Replays rust/tests/core-body-identity.csv (src/tests/rust/core-body-identity.sh) through Wasm: the ChObj
// identity of bodies, the ChBody copy constructor and ChAssembly::SearchBody and SearchBodyID. Exact comparison.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("core-body-identity.csv", import.meta.url), "utf8");
const table = csv.trim().split("\n").map(line => line.split(",").map(Number));
const world = await createSystem(module, [0, 0, -9.81]);
const bodies = [];
const code = b => {
    const name = world.bodyName(b);
    if (name === `_obj_${world.bodyIdentifier(b)}`) return 1;
    return { arm: 2, "": 3, wheel: 4 }[name] ?? 0;
};
const rows = step => {
    const base = world.bodyIdentifier(bodies[0]);
    const out = bodies.map((b, i) => [step, 0, i, world.bodyIdentifier(b) - base, code(b), world.bodyTag(b)]);
    const largest = Math.max(...bodies.map(b => world.bodyIdentifier(b)));
    const found = [world.searchBody("arm"), world.searchBody("wheel"), world.searchBody("none"),
        world.searchBodyId(world.bodyIdentifier(bodies[1])), world.searchBodyId(largest + 1000)];
    found.forEach((f, q) => out.push([step, 1, q, f ?? -1, 0, 0]));
    return out;
};
bodies.push(world.addBody({ mass: 1 }), world.addBody({ mass: 1 }));
const actual = rows(0);
world.setBodyTag(bodies[0], 7);
world.setBodyName(bodies[0], "arm");
actual.push(...rows(1));
bodies.push(world.duplicateBody(bodies[0]));
actual.push(...rows(2));
world.step(0.01);
actual.push(...rows(3));
world.setBodyName(bodies[1], "");
world.setBodyTag(bodies[1], -5);
world.setBodyName(bodies[2], "wheel");
world.setBodyTag(bodies[2], 3);
actual.push(...rows(4));
assert.deepEqual(actual, table);

// Rejections leave the state unchanged: a name of 4097 bytes, a tag outside int, an unknown body.
world.setBodyName(bodies[0], "x".repeat(4096));
assert.throws(() => world.setBodyName(bodies[0], "x".repeat(4097)));
assert.equal(world.bodyName(bodies[0]), "x".repeat(4096));
assert.throws(() => world.setBodyTag(bodies[0], 2 ** 31));
assert.equal(world.bodyTag(bodies[0]), 7);
assert.throws(() => world.bodyName(99));
assert.throws(() => world.duplicateBody(99));
assert.equal(world.searchBody("y".repeat(5000)), null);
// A removed body leaves both searches, as ChAssembly::RemoveBody takes it off the list.
{
    const other = await createSystem(module);
    const b = other.addBody({ mass: 1 });
    other.setBodyName(b, "arm");
    const identifier = other.bodyIdentifier(b);
    assert.deepEqual([other.searchBody("arm"), other.searchBodyId(identifier)], [b, b]);
    other.removeBody(b);
    assert.deepEqual([other.searchBody("arm"), other.searchBodyId(identifier)], [null, null]);
}
console.log("core_body_identity: ok");

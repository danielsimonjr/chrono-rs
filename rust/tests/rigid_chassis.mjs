// RigidChassis and RigidChassisRear replayed through Wasm from the real classes. The CSV and the file list are those
// of the native test (rigid_chassis.rs). Tolerance: 1e-12 relative to max(1, |value|).
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const instances = [];
const instantiate = WebAssembly.instantiate;
WebAssembly.instantiate = async (...args) => {
    const result = await instantiate(...args);
    instances.push(result.exports ?? result.instance.exports);
    return result;
};
const world = await createSystem(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
WebAssembly.instantiate = instantiate;
const native = await readFile(new URL("rigid_chassis.rs", import.meta.url), "utf8");
const files = [...native.matchAll(/^ {4}"(.*\.json)",$/gm)].map(m => m[1]);
const rows = (await readFile(new URL("rigid-chassis.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, files.length);
let worst = 0;
for (const [i, r] of rows.entries()) {
    const spec = world.chassisSpec(await readFile(new URL(`../../data/vehicle/${files[i]}`, import.meta.url), "utf8"));
    assert.equal(spec.rear, r[1] === 1, files[i]);
    assert.equal(spec.numbers.length, r.length - 2);
    spec.numbers.forEach((a, k) => {
        const e = r[2 + k], error = Math.abs(a - e) / Math.max(1, Math.abs(e));
        worst = Math.max(worst, error);
        assert.ok(error <= 1e-12, `${files[i]} number ${k}: ${a} vs ${e}`);
    });
}
// Rejections: not a chassis, a text above 1 MiB.
assert.throws(() => world.chassisSpec('{"Type": "Chassis", "Template": "Other"}'));
const text = await readFile(new URL("../../data/vehicle/generic/chassis/Chassis.json", import.meta.url), "utf8");
assert.throws(() => world.chassisSpec(text + " ".repeat(2 ** 20 - text.length + 1)));
assert.equal(world.chassisSpec(text + " ".repeat(2 ** 20 - text.length)).rear, false);
assert.ok(instances[0].memory.buffer.byteLength < 96 * 2 ** 20);
console.log(`rigid chassis through Wasm: ${rows.length} files, largest relative error ${worst.toExponential(3)}`);

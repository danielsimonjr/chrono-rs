// The counts of ChShaft through WebAssembly, against shaft-coordinates.csv. Integers: exact.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShaftSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const row = (await readFile(new URL("shaft-coordinates.csv", import.meta.url), "utf8")).trim().split(",").map(Number);
const train = await createShaftSystem(module);
const c = train.shaftCoordinates(), late = train.shaftCoordinates(3);
assert.deepEqual([c.numCoordsPosLevel, c.loadableNumCoordsPosLevel, c.loadableNumCoordsVelLevel, c.numFieldCoords,
    c.numSubBlocks, c.subBlockSize, late.subBlockSize], row);
assert.equal(train.shaftCoordinates(2 ** 32 - 1).subBlockSize, 1);
for (const bad of [-1, 0.5, 2 ** 32, NaN]) assert.throws(() => train.shaftCoordinates(bad), RangeError);
console.log("shaft coordinates: exact");

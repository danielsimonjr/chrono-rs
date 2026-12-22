// Replay rust/tests/tdpf-bemio.csv through Wasm with the same exact comparison as
// tdpf_bemio.rs, then check that the heave model read from the file steps exactly
// like the generated sphere tables of createHeave.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createHeave, readBemio, readBemioHeaveModel } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const here = name => new URL(name, import.meta.url);
const files = await Promise.all(["sphere_5.0", "sphere_0.12"].map(async d =>
    new Uint8Array(await readFile(here(`../../data/fsi-tdpf/${d}/sphere.h5`)))));
const data = await Promise.all(files.map(bytes => readBemio(module, bytes)));
const strided = (a, s) => [...a.dims, ...a.values.filter((_, i) => i % s === 0)];
const rows = (await readFile(here("tdpf-bemio.csv"), "utf8")).trim().split("\n").map(l => l.split(",").map(Number));
assert.equal(rows.length, 26);
for (const row of rows) {
    const d = data[row[0]];
    const b = d.bodies[0];
    const actual = [
        [d.rho, d.g, d.waterDepth, ...d.waveDirections], [b.dispVol, b.rirfTimestep], b.cg, b.cb,
        strided(b.linMatrix, 1), strided(b.infAddedMass, 1), b.rirfTime, strided(b.rirf, 7), b.frequencies,
        strided(b.excitationMag, 1), strided(b.excitationPhase, 1), b.excitationIrfTime, strided(b.excitationIrf, 7),
    ][row[1]];
    assert.equal(actual.length, row[2], `field ${row[1]}`);
    assert.deepEqual(actual, row.slice(3), `field ${row[1]}`);
}

const model = await readBemioHeaveModel(module, files[0]);
assert.equal(model.excitation.length, 240);
assert.equal(model.radiation.length, 1001);
const fromFile = await createHeave(module, { model });
const tables = await createHeave(module);
for (let i = 0; i < 50; ++i) assert.deepEqual(fromFile.step(), tables.step());

await assert.rejects(readBemio(module, files[1], { bodies: 2 }), RangeError);
await assert.rejects(readBemio(module, files[1].slice(0, 4096)), RangeError);
await assert.rejects(readBemioHeaveModel(module, files[0], { body: 1 }), RangeError);
await assert.rejects(readBemio(module, new Uint8Array(await readFile(here("hdf5-h5py-v110.h5")))), RangeError);
assert.deepEqual((await readBemio(module, files[1], { bodies: 0 })).bodies, []);

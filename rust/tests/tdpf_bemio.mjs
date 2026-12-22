// Replay rust/tests/tdpf-bemio.csv through Wasm with the same exact comparison as
// tdpf_bemio.rs (spheres, OSWEC flap, water depth strings), then check that the heave
// model read from the file steps exactly like the generated sphere tables of createHeave.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createHeave, readBemio, readBemioHeaveModel } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const here = name => new URL(name, import.meta.url);
const files = await Promise.all([["sphere_5.0", "sphere"], ["sphere_0.12", "sphere"], ["oswec", "oswec"]].map(async ([d, f]) =>
    new Uint8Array(await readFile(here(`../../data/fsi-tdpf/${d}/${f}.h5`)))));
const data = await Promise.all(files.map(bytes => readBemio(module, bytes)));
const strided = (a, s) => [...a.dims, ...a.values.filter((_, i) => i % s === 0)];
const rows = (await readFile(here("tdpf-bemio.csv"), "utf8")).trim().split("\n").map(l => l.split(",").map(Number));
assert.equal(rows.length, 3 * 13 + 14);
for (const row of rows) {
    if (row[0] >= 3) {
        // Water depth strings, with the compiled quirks; field 13 is a refusal.
        const bytes = new Uint8Array(await readFile(here(`tdpf-bemio-depth.${row[0]}.h5`)));
        const read = readBemio(module, bytes, { bodies: 0, compiledQuirks: true });
        if (row[1] === 13) {
            await assert.rejects(read, RangeError);
            continue;
        }
        const d = await read;
        const infinite = d.waterDepth === Infinity;
        assert.deepEqual([d.rho, d.g, infinite ? 1 : 0, infinite ? 0 : d.waterDepth], row.slice(3), `file ${row[0]}`);
        continue;
    }
    const d = data[row[0]];
    const b = d.bodies[0];
    const dense = row[0] < 2 ? 1 : 7;
    const actual = [
        [d.rho, d.g, d.waterDepth, ...d.waveDirections], [b.dispVol, b.rirfTimestep], b.cg, b.cb,
        strided(b.linMatrix, 1), strided(b.infAddedMass, 1), b.rirfTime, strided(b.rirf, 7), b.frequencies,
        strided(b.excitationMag, dense), strided(b.excitationPhase, dense), b.excitationIrfTime, strided(b.excitationIrf, 7),
    ][row[1]];
    assert.equal(actual.length, row[2], `file ${row[0]} field ${row[1]}`);
    assert.deepEqual(actual, row.slice(3), `file ${row[0]} field ${row[1]}`);
}
const vlen = new Uint8Array(await readFile(here("tdpf-bemio-depth.16.h5")));
assert.equal((await readBemio(module, vlen, { bodies: 0 })).waterDepth, 250);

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

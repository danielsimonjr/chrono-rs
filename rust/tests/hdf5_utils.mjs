// Replay rust/tests/hdf5-utils.csv through Wasm: the same files, cases and exact
// comparison (tolerance 0) as hdf5_utils.rs.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { readHdf5 } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const here = name => new URL(name, import.meta.url);
const files = [
    await readFile(here("../../data/fsi-tdpf/sphere_5.0/sphere.h5")),
    ...await Promise.all(["earliest", "v108", "v110"].map(v => readFile(here(`hdf5-h5py-${v}.h5`)))),
].map(b => new Uint8Array(b));
const sphere = [
    ["double", "simulation_parameters/rho"], ["double", "simulation_parameters/g"],
    ["double", "body1/properties/disp_vol"], ["vector", "body1/properties/cg"],
    ["matrix", "body1/hydro_coeffs/linear_restoring_stiffness"],
    ["matrix", "body1/hydro_coeffs/added_mass/inf_freq"], ["matrix", "simulation_parameters/w"],
    ["vector", "simulation_parameters/missing"],
];
const h5py = [
    ["double", "mat/one"], ["double", "mat/one_f32"], ["double", "num/scalar"], ["double", "num/f64be"],
    ["double", "chunk/gz_only"], ["matrix", "mat/m23be"], ["matrix", "mat/m32i"], ["vector", "mat/m32i"],
    ["matrix", "mat/pair"], ["vector", "mat/missing"],
];
const rows = (await readFile(here("hdf5-utils.csv"), "utf8")).trim().split("\n").map(l => l.split(",").map(Number));
assert.equal(rows.length, 38);
for (const row of rows) {
    const [kind, path] = (row[0] === 0 ? sphere : h5py)[row[1]];
    for (const compiledQuirks of [false, true]) {
        const read = readHdf5(module, files[row[0]], path, { kind, compiledQuirks });
        if (row[2] === 0) {
            await assert.rejects(read, RangeError);
            continue;
        }
        const { rows: r, columns, values } = await read;
        assert.deepEqual([r, columns], row.slice(3, 5), path);
        assert.deepEqual(values, row.slice(5), path);
    }
}

// Documented and compiled results where the C++ overflows its buffers.
const v110 = files[3];
const ints = Array.from({ length: 12 }, (_, i) => i - 6);
assert.deepEqual((await readHdf5(module, v110, "num/i16be", { kind: "vector" })).values, ints);
assert.deepEqual((await readHdf5(module, v110, "num/i16be", { kind: "vector", compiledQuirks: true })).values, []);
assert.equal((await readHdf5(module, v110, "mat/pair", { kind: "double", compiledQuirks: true })).values[0], 1.5);
await assert.rejects(readHdf5(module, v110, "mat/pair", { kind: "double" }), RangeError);
const grid = await readHdf5(module, v110, "chunk/gz_shuf");
assert.deepEqual(grid.shape, [3, 4, 5]);
assert.deepEqual(grid.values, Array.from({ length: 60 }, (_, i) => i * 0.5 - 7));
await assert.rejects(readHdf5(module, v110.slice(0, 900), "chunk/gz_shuf"), RangeError);
await assert.rejects(readHdf5(module, v110, "text/vstr"), RangeError);
await assert.rejects(readHdf5(module, v110, "num", { kind: "matrix" }), RangeError);
await assert.rejects(readHdf5(module, v110, "", {}), RangeError);
await assert.rejects(readHdf5(module, v110, "num/scalar", { kind: "table" }), RangeError);

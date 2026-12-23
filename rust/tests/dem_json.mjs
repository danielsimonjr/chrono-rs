// ParseJSON of ChDemJsonParser.h through Wasm on the files of dem-json.csv,
// as dem_json.rs: every value must agree exactly.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { parseDemJson } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("dem-json.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const data = name => readFile(new URL(`../../data/dem/${name}.json`, import.meta.url), "utf8");
const edge = `{
  // A comment, then members of the wrong type that ParseJSON skips.
  "sphere_radius": "1", "box_X": [1], "psi_T": 2.5, "psi_L": 3000000000, "cohesion_ratio": null,
  /* block */ "sphere_density": 0.1, "grav_Z": -9.81, "psi_R": 0.3333333333333333,
  "time_integrator": "chung", "friction_mode": "single_step", "rolling_mode": "schwartz",
  "run_mode": "one_step", "write_mode": "hdf5", "output_dir": "out", "checkpoint_file": "c.dat",
  "normalStiffS2M": 1.2345678901234567e9, "tangentDampS2W": 0.1, "verbose": 7
}`;
const modes = `{"time_integrator": "centered_difference", "friction_mode": "frictionless", "rolling_mode": "no_resistance",
 "run_mode": "frictionless", "write_mode": "none", "psi_T": 16, "psi_L": 0, "verbose": -1, "step_size": 2e-6}`;
const unknown = `{"sphere_radius": 2, "time_integrator": "extended_taylor", "friction_mode": "two_step", "step_size": 1}`;
const negative = `{"sphere_radius": 3, "psi_T": -1, "write_mode": "binary", "time_integrator": "forward_euler"}`;
const files = [...await Promise.all(["ballCosim", "fixedTerrain", "mixer", "movingBoundary", "repose"].map(data)),
    edge, modes, unknown, negative];
assert.equal(rows.length, files.length);
for (const [i, text] of files.entries()) {
    if (i >= 7) {
        // C++ writes the members before an unknown name (7) and wraps psi_T -1 (8); the port rejects both.
        await assert.rejects(parseDemJson(source, text), RangeError);
        // compiledQuirks gives the wrapped psi_T of the C++.
        if (i === 8)
            assert.deepEqual((await parseDemJson(source, text, { compiledQuirks: true })).values, rows[i].slice(2));
        continue;
    }
    const p = await parseDemJson(source, text);
    assert.deepEqual(p.values, rows[i].slice(2), `file ${i}`);
}
const e = await parseDemJson(source, edge);
assert.deepEqual([e.timeIntegrator, e.frictionMode, e.rollingMode, e.runMode, e.writeMode, e.verbose], [1, 1, 1, 1, 2, 7]);
assert.deepEqual([e.outputDir, e.checkpointFile, e.gravity[2]], [3, 5, Math.fround(-9.81)]);
for (const bad of ["[1]", "{", '{"verbose": 1, "verbose": 2}', '{"psi_L": -2}', '{"write_mode": "HDF5"}'])
    await assert.rejects(parseDemJson(source, bad), RangeError, bad);
// The largest text and one byte more.
const largest = `{"box_X": 1${" ".repeat((1 << 20) - 12)}}`;
assert.equal((await parseDemJson(source, largest)).box[0], 1);
await assert.rejects(parseDemJson(source, largest + " "), RangeError);
// A rejected text leaves the output of the last call in place.
{
    const { exports: raw } = await WebAssembly.instantiate(source, {});
    const put = text => {
        const bytes = new TextEncoder().encode(text);
        const at = raw.input_buffer(bytes.length) >>> 0;
        new Uint8Array(raw.memory.buffer, at, bytes.length).set(bytes);
    };
    put('{"box_X": 5}');
    assert.equal(raw.dem_parse_json(0), 42);
    // A quirks value above 1 is refused and keeps the output.
    assert.equal(raw.dem_parse_json(2), 0);
    put('{"run_mode": "x"}');
    assert.equal(raw.dem_parse_json(0), 0);
    const kept = new Float64Array(raw.memory.buffer, raw.output_buffer() >>> 0, 42);
    assert.equal(kept[2], 5);
    assert.ok(raw.memory.buffer.byteLength <= 96 << 20, `${raw.memory.buffer.byteLength >> 20} MiB`);
}
console.log(`${files.length} DEM settings files`);

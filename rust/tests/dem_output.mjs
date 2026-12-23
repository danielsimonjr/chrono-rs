// Output settings and particle files of ChSystemDem through Wasm, on the
// scene of rust/tests/dem_output.rs. Exact.
// Run from the repository root after building the release Wasm module.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createDem, demOutputFlags, resumeDem } from "../web/chrono.mjs";

const bytes = await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm");
const module = await WebAssembly.compile(bytes);
const { ABSV, VEL_COMPONENTS, FIXITY, ANG_VEL_COMPONENTS, FORCE_COMPONENTS } = demOutputFlags;
assert.deepEqual([ABSV, VEL_COMPONENTS, FIXITY, ANG_VEL_COMPONENTS, FORCE_COMPONENTS], [1, 2, 4, 8, 16]);
const sim = await createDem(module, { radius: 0.5, mass: 2, stiffness: 1e3, damping: 0, gravity: [0, 0, -9.81],
    min: [-5, -5, 0], max: [5, 5, 5], particles: [{ position: [0.1, 0.2, 0.3], velocity: [3, 4, 0] },
        { position: [1 / 3, 2, 1e-5] }] });
assert.deepEqual(sim.output, { verbosity: "info", meshVerbosity: "quiet", mode: "csv", flags: ABSV });
assert.equal(sim.particleFile(), "x,y,z,absv\n0.1,0.2,0.3,5\n0.333333,2,1e-05,0\n");
sim.setOutput({ flags: VEL_COMPONENTS | FIXITY | FORCE_COMPONENTS });
sim.setFixed(1, true);
assert.equal(sim.particleFile(),
    "x,y,z,vx,vy,vz,fixed,fx,fy,fz\n0.1,0.2,0.3,3,4,0,0,0,0,19.62\n0.333333,2,1e-05,0,0,0,1,0,0,19.62\n");
for (const bad of [{ flags: 32 }, { flags: -1 }, { verbosity: "loud" }, { meshVerbosity: "metrics" }, { mode: "xml" }]) {
    assert.throws(() => sim.setOutput(bad), RangeError);
}
assert.equal(sim.output.flags, VEL_COMPONENTS | FIXITY | FORCE_COMPONENTS);
sim.setOutput({ verbosity: "metrics", meshVerbosity: "info", mode: "binary", flags: ABSV });
const raw = new Float32Array(sim.particleFile().buffer);
assert.deepEqual([...raw], [0.1, 0.2, 0.3, 5, 1 / 3, 2, 1e-5, 0].map(Math.fround));
const back = await resumeDem(module, sim.checkpoint());
assert.deepEqual(back.output, { verbosity: "metrics", meshVerbosity: "info", mode: "binary", flags: ABSV });
sim.setOutput({ mode: "hdf5" });
assert.throws(() => sim.particleFile(), RangeError);
sim.setOutput({ mode: "none" });
assert.equal(sim.particleFile().length, 0);
console.log("dem_output.mjs passed");

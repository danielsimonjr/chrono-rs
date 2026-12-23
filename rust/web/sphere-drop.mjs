// Drop a sphere into a tank with the explicit SPH step of Chrono::FSI, built from the YAML files of
// data/yaml/fsi/sphere_drop (ChParserFsiYAML::CreateFsiSystem): the multibody model of mbs.yaml (a sphere of radius
// 0.12 m), the 0.8 x 0.8 x 1.2 m tank of fluid of sph.yaml, and the
// ChFsiSystemSPH that couples them with the CONCURRENT scheme, ten fluid steps of 1e-4 s per coupling step of 1e-3 s.
// The spacing of sph_solver.yaml is coarsened from 0.025 m to 0.05 m, so that the system stays within the 2^15
// markers of a Wasm instance; the kernel support then grows to 0.1 m, more than the 0.06 m between the sphere and the
// free surface, so the sphere centre is lifted from 1.38 m to 1.5 m and the sphere falls freely before it reaches
// the fluid. Prints one CSV row per coupling step: time (s), sphere height and vertical velocity
// (m, m/s), and the vertical fluid force on the sphere (N), with its buoyancy when fully submerged in the last
// column. Run from rust/web: node sphere-drop.mjs chrono_rs.wasm > sphere-drop.csv
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSphFsiFromYaml } from "./chrono.mjs";

const source = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const folder = new URL("../../data/yaml/fsi/sphere_drop/", import.meta.url);
const catalog = {};
for (const name of ["mbs.yaml", "mbs_model.yaml", "mbs_solver.yaml", "sph.yaml", "sph_model.yaml", "sph_solver.yaml"]) {
    catalog[name] = await readFile(new URL(name, folder), "utf8");
}
catalog["sph_solver.yaml"] = catalog["sph_solver.yaml"].replace("initial_spacing: 0.025", "initial_spacing: 0.05");
catalog["mbs_model.yaml"] = catalog["mbs_model.yaml"].replace("location: [0, 0, 1.38]", "location: [0, 0, 1.5]");
const wrapper = await readFile(new URL("fsi_sphere_drop.yaml", folder), "utf8");
const fsi = await createSphFsiFromYaml(source, wrapper, catalog);
const steps = Number(process.argv[3] ?? 250);
const radius = 0.12, buoyancy = 1000 * 9.8 * 4 / 3 * Math.PI * radius ** 3;
console.log("time_s,z_m,vz_m_s,fz_n,buoyancy_n");
let entered = false;
for (let k = 0; k < steps; k++) {
    fsi.step();
    const { time, bodies: [b] } = fsi.state();
    assert.ok([...b.position, ...b.velocity, ...b.force].every(Number.isFinite));
    // Above the surface (z > 1.2 + radius + one support of 0.1 m) the sphere falls freely.
    if (b.position[2] > 1.2 + radius + 0.1) assert.deepEqual(b.force, [0, 0, 0]);
    entered ||= b.force[2] > 0;
    console.log([time, b.position[2], b.velocity[2], b.force[2], buoyancy].map(v => v.toPrecision(10)).join(","));
}
assert.ok(steps < 100 || entered, "the sphere reaches the fluid");

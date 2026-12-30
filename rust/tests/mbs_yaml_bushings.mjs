// HHT and linearized Euler with SPARSE_LU and SPARSE_QR for elastic YAML bushings. See mbs_yaml_bushings.rs.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { parseMbsYaml } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const read = path => readFile(new URL(path, import.meta.url), "utf8");
const scene = "chrono-version: 11.0\ntype: MBS\nmodel: model\nsolver: solver\n" +
    "simulation:\n  end_time: 1\n  gravity: [0.5, -1, -9.81]\n";
const [head, ...parts] = (await read("mbs-yaml-bushings.yaml")).split(/^# case /m);
const settings = await read("mbs-yaml-bushing-solver.yaml");
const rows = (await read("mbs-yaml-bushings.csv")).trim().split("\n").map(line => line.split(",").map(Number));
const load = (i, solver) => parseMbsYaml(source, scene, {
    model: head + parts[i].slice(parts[i].indexOf("\n") + 1), solver,
});
for (const kind of ["SPARSE_LU", "SPARSE_QR"]) {
    const input = settings.replace("SPARSE_LU", kind);
    let index = 0;
    for (const [method, type, cases] of [[0, "HHT", 6], [1, "HHT", 6], [4, "EULER_IMPLICIT_LINEARIZED", 7]]) {
        for (let i = 0; i < cases; ++i) {
            for (const r of [0, 1]) {
                const solver = input.replace("HHT", type).replaceAll("false", String(method === 1)).replace("1e-3", r ? "5e-4" : "1e-3");
                const sim = await load(i, solver);
                for (let step = 1; step <= (4 << r); ++step) {
                    const row = rows[index++];
                    const state = sim.step();
                    assert.equal(row.length, 34);
                    assert.equal(state.bodies.length, 3);
                    assert.deepEqual(row.slice(0, 5), [i, method, r, step, state.time]);
                    assert.equal(sim.integrator().type, type);
                    if (method === 4) assert.deepEqual(row.slice(5, 8), [1, 1, 1]);
                    else assert.deepEqual(sim.integrator().counts, { iterations: row[5], setups: row[6], solves: row[7] });
                    for (const [id, b] of state.bodies.slice(1).entries()) {
                        const values = [...b.position, ...b.rotation, ...b.velocity, ...b.angularVelocity];
                        values.forEach((v, k) => {
                            const bound = method !== 4 ? 1e-12 : k < 7 ? 5e-11 : 8e-8;
                            assert.ok(Math.abs(v - row[8 + 13 * id + k]) <= bound,
                                `${kind} ${type} row ${index}, body ${id}, field ${k}`);
                        });
                    }
                }
            }
        }
    }
    assert.equal(index, rows.length);
    const limited = await load(0, input.replace("iterations: 16", "iterations: 1"));
    const before = limited.state();
    assert.throws(() => limited.step(), /HHT/);
    assert.deepEqual(limited.state(), before);
    console.log("mbs_yaml_bushings:", kind, index, "C++ samples");
}
await assert.rejects(load(0, settings.replace("SPARSE_LU", "PSOR")), /HHT/);
await assert.rejects(load(0, settings.replace("HHT", "EULER_IMPLICIT")), /EULER_IMPLICIT/);
await assert.rejects(load(0, settings.replace("HHT", "EULER_IMPLICIT_PROJECTED")), /EULER_IMPLICIT_PROJECTED/);

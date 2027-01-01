// HHT and Euler methods with direct solvers for elastic YAML bushings. See mbs_yaml_bushings.rs.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { test } from "node:test";
import { parseMbsYaml } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const read = path => readFile(new URL(path, import.meta.url), "utf8");
const scene = "chrono-version: 11.0\ntype: MBS\nmodel: model\nsolver: solver\n" +
    "simulation:\n  end_time: 1\n  gravity: [0.5, -1, -9.81]\n";
const [head, ...parts] = (await read("mbs-yaml-bushings.yaml")).split(/^# case /m);
const settings = await read("mbs-yaml-bushing-solver.yaml");
const load = (i, solver) => parseMbsYaml(source, scene, {
    model: head + parts[i].slice(parts[i].indexOf("\n") + 1), solver,
});
const methods = ["HHT", "HHT", "EULER_IMPLICIT", "EULER_IMPLICIT_PROJECTED", "EULER_IMPLICIT_LINEARIZED"];
async function readRows(fixture, rowCount) {
    const rows = (await read(fixture)).trim().split("\n").map(line => line.split(",").map(Number));
    assert.equal(rows.length, rowCount);
    return rows;
}

async function compareBushings(kind, fixture, modes) {
    for (const mode of modes) {
        const method = methods[mode];
        const rows = fixture.filter(row => row[1] === mode);
        let index = 0;
        const count = mode < 2 ? 6 : 7;
        // Position, quaternion, velocity and spin. See the C++ solver cross-check.
        const bounds = mode === 4 ? [5e-11, 5e-11, 8e-8, 8e-8]
            : mode === 3 ? [2.5e-11, 6e-11, 1.2e-8, 7e-8]
            : [1e-12, 1e-12, 1e-12, mode === 2 ? 5e-12 : 1e-12];
        for (let i = 0; i < count; ++i) {
            for (const r of [0, 1]) {
                const solver = settings.replace("SPARSE_LU", kind).replace("HHT", method).replaceAll("false", String(mode === 1)).replace("1e-3", r ? "5e-4" : "1e-3");
                const sim = await load(i, solver);
                // Keep current bushing loads at build time and use the last
                // ChLinkLock setup for the reaction residual during the step.
                if (mode !== 4) sim.setCompiledQuirks(true);
                assert.equal(sim.integrator().type, method);
                for (let step = 1; step <= (4 << r); ++step) {
                    const row = rows[index++];
                    const state = sim.step();
                    assert.equal(row.length, 34);
                    assert.equal(state.bodies.length, 3);
                    assert.deepEqual(row.slice(0, 5), [i, mode, r, step, state.time]);
                    if (mode === 4) assert.deepEqual(row.slice(5, 8), [1, 1, 1]);
                    else assert.deepEqual(sim.integrator().counts, { iterations: row[5], setups: row[6], solves: row[7] });
                    for (const [id, b] of state.bodies.slice(1).entries()) {
                        const values = [...b.position, ...b.rotation, ...b.velocity, ...b.angularVelocity];
                        values.forEach((v, k) => {
                            const bound = bounds[k < 3 ? 0 : k < 7 ? 1 : k < 10 ? 2 : 3];
                            assert.ok(Math.abs(v - row[8 + 13 * id + k]) <= bound,
                                `${kind} ${method} row ${index}, body ${id}, field ${k}`);
                        });
                    }
                }
            }
        }
        assert.equal(index, rows.length);
    }
}
await test("direct_bushing_blocks_match_cpp", async () => {
    const rows = await readRows("mbs-yaml-bushings.csv", 312);
    await compareBushings("SPARSE_LU", rows, [0, 1, 2, 3]);
});
const sharedRows = await readRows("mbs-yaml-bushings-both.csv", 396);
for (const kind of ["SPARSE_LU", "SPARSE_QR"]) {
    for (const modes of [[0, 1], [2], [3], [4]]) {
        const method = methods[modes[0]];
        const name = `${kind.toLowerCase()}_${method.toLowerCase()}_bushing_replay`;
        await test(name, () => compareBushings(kind, sharedRows, modes));
    }
}
await test("psor_bushing_rejection", async () => {
    for (const method of ["HHT", "EULER_IMPLICIT", "EULER_IMPLICIT_PROJECTED"]) {
        const psor = settings.replace("HHT", method).replace("SPARSE_LU", "PSOR");
        await assert.rejects(load(0, psor), new RegExp(`${method}.*bushings only under SPARSE_LU or SPARSE_QR`));
    }
});
await test("failed_bushing_step_restores_state", async () => {
    for (const [method, kind] of [["HHT", "SPARSE_LU"], ["HHT", "SPARSE_QR"], ["EULER_IMPLICIT", "SPARSE_LU"], ["EULER_IMPLICIT", "SPARSE_QR"]]) {
        const limited = await load(0, settings.replace("SPARSE_LU", kind).replace("HHT", method).replace("iterations: 16", "iterations: 1"));
        const before = limited.state();
        assert.throws(() => limited.step(), new RegExp(method));
        assert.deepEqual(limited.state(), before);
    }
});

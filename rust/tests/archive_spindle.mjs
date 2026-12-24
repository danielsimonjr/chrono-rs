// Replay archived rotation motors with CYLINDRICAL, OLDHAM and FREE spindles from archive-spindle.sh.
// node archive_spindle.mjs [WASM [INPUT [OUTPUT]]]: OUTPUT receives the checkpoints of the port for the C++ restart.
import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { join } from "node:path";
import { loadSystemArchive, loadSystemCheckpoint } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const [input, output] = process.argv.slice(3);
const read = (table, name = table) => readFile(input ? join(input, name) : new URL(table, import.meta.url), "utf8");
const rows = (await read("archive-spindle.csv", "cpp.csv")).trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 240);
const dt = 1 / 128;
const worst = [0, 0];

function compare(scene, state, row) {
    assert.equal(row.length, 39);
    assert.equal(state.time, row[3]);
    const note = (slot, bound, actual, expected) => {
        const error = Math.abs(actual - expected);
        worst[slot] = Math.max(worst[slot], error);
        assert.ok(error <= bound, row.slice(0, 3) + ": " + actual + " expected " + expected);
    };
    [state.bodies[1], state.bodies.at(-1)].forEach((body, i) => {
        const values = [...body.position, ...body.rotation, ...body.velocity, ...body.angularVelocity];
        assert.equal(values.length, 13);
        values.forEach((value, j) => note(0, 1e-12, value, row[4 + 13 * i + j]));
    });
    note(1, 1e-9, state.torques[0], row[30]);
    if (scene.motorKind(0) === "torque") {
        const motor = scene.torqueMotorState(0);
        note(0, 1e-12, motor.angle, row[31]);
        note(0, 1e-12, motor.speed, row[32]);
        [...motor.reaction.force, ...motor.reaction.torque].forEach((value, j) => note(1, 1e-9, value, row[33 + j]));
    }
}

const motorOf = text => JSON.parse(text).sys.assembly.links.find(link => link.m_func);
for (let id = 0; id < 10; ++id) {
    const block = rows.slice(24 * id, 24 * id + 24);
    const scene = await loadSystemArchive(source, await read("archive-spindle-" + id + ".json"));
    assert.equal(scene.motorKind(0), ["speed", "angle", "torque"][Math.floor(id % 9 / 3)]);
    for (const row of block.slice(0, 8)) compare(scene, scene.step(dt), row);
    const saved = scene.checkpointJson();
    const resume = await read("archive-spindle-resume-" + id + ".json");
    assert.ok(Math.abs(motorOf(saved).mrot - motorOf(resume).mrot) < 1e-12);
    if (output) await writeFile(join(output, "archive-spindle-resume-" + id + ".json"), saved);
    for (const row of block.slice(8, 16)) compare(scene, scene.step(dt), row);
    for (const text of [resume, saved]) {
        const restored = await loadSystemCheckpoint(source, text);
        for (const row of block.slice(16)) compare(restored, restored.step(dt), row);
    }
}

const bad = JSON.parse(await read("archive-spindle-0.json"));
bad.sys.assembly.links[0].c_rx = false;
await assert.rejects(loadSystemArchive(source, JSON.stringify(bad)), RangeError);
console.log("archive spindle: state " + worst[0].toExponential(2) + ", reaction " + worst[1].toExponential(2));

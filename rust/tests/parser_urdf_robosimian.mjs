// The Wasm replay of parser_urdf_robosimian.rs: createUrdfParser builds data/robot/robosimian/rs.urdf with the body poses and
// links that the compiled ChParserURDF gave to RoboSimianURDF (kinds 0 and 1 of robot-robosimian-urdf.csv).
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createUrdfParser } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const data = path => readFile(new URL(`../../data/robot/robosimian/${path}`, import.meta.url));
const rows = (await readFile(new URL("robot-robosimian-urdf.csv", import.meta.url), "utf8")).trimEnd().split("\n")
    .map(line => line.split(",").map(Number));
const [bodies, links] = [0, 1].map(kind => rows.filter(r => r[0] === kind));
// The bound of parser_urdf_robosimian.rs.
const BOUND = 1e-12;
const like = (q, r) => q.reduce((s, v, i) => s + v * r[i], 0) < 0 ? q.map(v => -v) : q;
const worst = (actual, expected) => {
    assert.equal(actual.length, expected.length);
    return Math.max(...actual.map((v, i) => Math.abs(v - expected[i])));
};

const meshes = new Map([["./stl/robosim_sled_coll.stl", new Uint8Array(await data("stl/robosim_sled_coll.stl"))]]);
const text = (await data("rs.urdf")).toString("utf8");
const parser = await createUrdfParser(module, text, { filename: "robot/robosimian/rs.urdf", meshes });
parser.setRootInitPose({ position: [0, 0, 1.5], rotation: [1, 0, 0, 0] });
parser.setAllJointsActuationType("position");
for (const limb of [1, 2, 3, 4]) parser.setJointActuationType(`limb${limb}_joint8`, "speed");
const made = parser.populate({ gravity: [0, 0, -9.81] }), world = parser.world;
assert.deepEqual(made.warnings, []);
assert.deepEqual([bodies.length, made.bodies.length, links.length, made.joints.length], [43, 43, 42, 42]);
let error = 0;
for (const [i, v] of bodies.entries()) {
    const base = world.referenceFrame(i);
    error = Math.max(error, worst([...world.state(i).position, ...base.position, ...like(base.orientation, v.slice(11, 15))],
        v.slice(5, 15)));
}
const kinds = { speed: 2, position: 3 };
for (const [i, v] of links.entries()) {
    const link = parser.link(made.joints[i].name);
    assert.deepEqual([link.actuation === null ? 0 : kinds[link.actuation], ...link.bodies], v.slice(2, 5));
    error = Math.max(error, worst([...link.position, ...like(link.rotation, v.slice(8))], v.slice(5)));
}
console.log(`RoboSimian: 43 bodies and 42 links, largest difference ${error}`);
assert.ok(error <= BOUND);
// The comparison sees a change of one value above the bound.
assert.ok(worst([1, 2], [1, 2 + 2 * BOUND]) > BOUND);

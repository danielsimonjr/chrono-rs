// ChParserOpenSim regression at the original demo's 1 ms time step.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { parseOpenSim } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const read = path => readFile(new URL(path, import.meta.url), "utf8");
const rows = (await read("parser-opensim.csv")).trim().split("\n").map(line => line.split(",").map(Number));
const double = await read("../../data/opensim/double_pendulum.osim");
const ball = await read("../../data/opensim/spherical_revolute.osim");
const offset = await read("parser-opensim.osim");
const kinds = ["PinJoint", "BallJoint", "UniversalJoint", "WeldJoint"];
const pose = ({ position, rotation, orientation }) => [...position, ...(rotation ?? orientation)];
const close = (actual, expected) => {
    assert.equal(actual.length, expected.length);
    actual.forEach((value, i) => assert.ok(Math.abs(value - expected[i]) < 1e-11, value + " vs " + expected[i]));
};

let cursor = 0;
for (const [trial, xml] of [double, ball, offset].entries()) {
    const { name, gravity, world, bodies, joints, ignoredCoordinateActuators } = await parseOpenSim(source, xml);
    assert.equal(name, ["double_pendulum", "ball_pin_double_pendulum", "offset_chain"][trial]);
    assert.deepEqual(bodies.map(b => b.name),
        trial === 2 ? ["ground", "lever", "weight"] : ["ground", "rod1", "rod2"]);
    assert.deepEqual(joints.map(j => j.name), trial === 2 ? ["cross", "bond"] : ["pin1", "pin2"]);
    assert.deepEqual(ignoredCoordinateActuators, trial === 0 ? ["Torq1", "Torq2"] : []);
    assert.equal(bodies[0].mass, 0);
    world.setChronoPsorSettings({ maxIterations: 2048 });
    const anchors = joints.map(j => world.frameToLocal(j.parent, j.frame));
    let checkpoint;
    for (let step = 0; step <= 16; step++) {
        if (step > 0) world.step(0.001);
        if (step === 8) checkpoint = world.checkpoint();
        for (const [index, body] of bodies.entries()) {
            const row = rows[cursor++];
            assert.equal(row.length, 44);
            const state = world.state(index);
            // A massless OpenSim ground keeps Chrono's fixed-body unit mass.
            close([trial, step, index, world.time, bodies.length, joints.length, 0, ...gravity,
                Number(body.fixed), body.fixed ? 1 : body.mass, ...body.inertia,
                ...pose(state), ...pose(world.referenceFrame(index)), ...state.velocity, ...state.angularVelocity],
            row.slice(0, 35));
            if (step === 0) {
                close(pose(body.reference), row.slice(22, 29));
                const com = world.frameToLocal(index, body.reference).position;
                close(com.map(x => -x), body.massCenter);
            }
            if (body.fixed) {
                assert.equal(index, 0);
                close([-1, -1, 0, 0, 0, 1, 0, 0, 0], row.slice(35));
            } else {
                const j = joints[index - 1];
                assert.equal(j.child, index);
                close([j.parent, kinds.indexOf(j.kind), ...pose(world.frameToWorld(j.parent, anchors[index - 1]))],
                    row.slice(35));
            }
        }
    }
    const final = bodies.map((_, i) => world.state(i));
    world.restore(checkpoint);
    for (let step = 9; step <= 16; step++) world.step(0.001);
    assert.deepEqual(bodies.map((_, i) => world.state(i)), final);
}
assert.equal(cursor, 153);
assert.equal(cursor, rows.length);
const malformed = double.replace("<parent_body>ground", "<parent_body>rod2");
const mislabelled = double.replace("<gravity>", '<gravity units="cm/s2">');
const underflow = double.replace("<mass>1", "<mass>1e-320");
const dangling = double.replace("<coordinate>q2", "<coordinate>missing");
// The C++ skips a CoordinateActuator and reads only the default value of a
// coordinate: these decks load.
for (const skipped of [dangling, double.replace("<locked>false", "<locked>true")])
    assert.ok((await parseOpenSim(source, skipped)).bodies.length > 0);
for (const invalid of [null, "", malformed, mislabelled, underflow, double.replace("30000", "40000"),
    double.replaceAll("CoordinateActuator", "PointActuator"), ball.replaceAll("BallJoint", "CustomJoint"),
    offset.replace("<mass>2", "<mass>NaN"),
    offset.replace("<inertia_xy>0", "<inertia_xy>0.5"), "x".repeat(8 * 1024 * 1024 + 1)]) {
    await assert.rejects(parseOpenSim(source, invalid), RangeError);
}

const { exports: wasm } = await WebAssembly.instantiate(source);
const load = xml => {
    const bytes = new TextEncoder().encode(xml);
    const buffer = wasm.input_buffer(bytes.length);
    new Uint8Array(wasm.memory.buffer, buffer, bytes.length).set(bytes);
    return wasm.parse_opensim();
};
assert.equal(load(offset), 68);
assert.equal(wasm.step(0.001), 1);
const speed = wasm.state(2, 3);
assert.ok(Math.abs(speed) > 1e-8);
for (const invalid of [malformed, mislabelled, underflow]) assert.equal(load(invalid), 0);
assert.equal(wasm.body_count(), 3);
assert.equal(wasm.state(2, 3), speed);
assert.equal(wasm.time(), 0.001);

// The rig node (createCosimRigNode) and the vehicle node with a fixed chassis (createCosimWheeledVehicle) in
// WebAssembly against the C++ run of vehicle_cosim_rig_node.rs, with its bounds.
import assert from "node:assert/strict";
import fs from "node:fs";
import { createCosimRigNode, createCosimWheeledVehicle } from "../web/chrono.mjs";

const wasm = fs.readFileSync(process.argv[2]);
const here = new URL(".", import.meta.url);
const scenes = [];
for (const line of fs.readFileSync(new URL("vehicle-cosim-rig-node.csv", here), "utf8").trim().split("\n")) {
    const [head, ...fields] = line.split(",");
    if (head === "C") scenes.push({ M: [], P: [], Q: [], S: [], W: [], R: [], F: [], D: [] });
    else scenes.at(-1)[head].push(fields);
}
const trace = k => scenes[k].M.map(r => `M,${r.join(",")}\n`).join("");
const POSE = 1e-12, VELOCITY = 2e-9, REACTION = 5e-4, CAR = [1e-7, 3e-7];
const slip = { kind: "slip", actuation: "SET_ANG_VEL", baseVel: 2, slip: 0.25 };
const angvel = { kind: "angvel", angVel: 3, forceRate: 400 };
const filters = { dbpWindow: 0.02, slipWindow: 0.05, delay: 0.01, ramp: 0.02, compiledQuirks: true };
const options = [
    { mass: 100, toeAngle: 0.2, rig: { ...slip, ...filters } },
    { mass: 0.5, toeAngle: -0.35, rig: { ...angvel, ...filters } },
    { mass: 100, toeAngle: 0, chassisFixed: true, rig: { ...angvel, ...filters } },
].map(o => ({ ...o, location: [1, 0.1, 0.425], stepSize: 0.7e-3 }));

const tokens = text => text.trim().split(/\s+/);
const largest = (got, want) => Math.max(...got.map((x, i) => Math.abs(x - want[i])));
const worst = { pose: 0, velocity: 0, reaction: 0, message: 0 };
const keep = (name, e) => { worst[name] = Math.max(worst[name], e); };
// The tokens of a printed line: each value within `tol(i)` plus half a unit of its last digit.
function line(text, want, tol, digit) {
    const got = tokens(text);
    assert.equal(got.length, want.length);
    got.forEach((g, i) => {
        const [x, y] = [Number(g), Number(want[i])];
        assert.ok(Math.abs(x - y) <= tol(i) + digit * Math.max(Math.abs(x), Math.abs(y)), `${i}: ${g} against ${want[i]}`);
    });
}

let memory = 0;
for (let k = 0; k < 3; k++) {
    const { Q: [q], S, W, R, F, D, P, M } = scenes[k];
    const node = await createCosimRigNode(wasm, trace(k), options[k]);
    let s = node.state();
    assert.deepEqual([1, s.spindleLoad, s.spindle.mass, Number(s.spindle.fixed), Number(s.chassis.fixed)], q.map(Number));
    assert.equal(s.totalMass, s.spindleLoad);
    assert.deepEqual(node.settingsInfo.split("\n").filter(l => l !== "").map(tokens), W);
    // The path: the points that the terrain node sent, and none in scene 1.
    const sent = M.find(r => r[2] === "1" && r[3] === "1" && r[6] === "12");
    assert.deepEqual(node.path.flat(), sent === undefined ? [] : sent.slice(7).map(Number));
    assert.equal(P.length > 0, node.path.length === 4);
    let frame = 0, drawbar = 0;
    S.forEach((row, step) => {
        node.advance(1, 1e-3);
        s = node.state();
        const want = row.map(Number);
        assert.equal(s.steps, want[0]);
        assert.ok(Math.abs(s.time - want[1]) < 1e-15);
        [s.spindle, s.chassis].forEach((b, i) => {
            const w = want.slice(2 + 13 * i, 15 + 13 * i);
            keep("pose", largest([...b.position, ...b.rotation], w));
            keep("velocity", largest([...b.velocity, ...b.angularVelocity], w.slice(7)));
        });
        if (step !== 0 && step % 20 !== 19) return;
        const r = R[frame];
        const reaction = [...s.motorReaction.force, ...s.motorReaction.torque];
        reaction.forEach((x, i) => keep("reaction", Math.abs(x - r[13 + i]) - 1e-7 * Math.abs(r[13 + i])));
        const tol = i => i === 0 || i > 18 ? 0 : i <= 3 || (i >= 10 && i <= 12) ? POSE : i <= 9 ? VELOCITY : REACTION;
        line(node.results(r.slice(19).map(Number)), r, tol, 1e-7);
        const rows = F.slice(3 * frame, 3 * frame + 3).map(f => f.slice(1));
        const lines = node.frame([Number(rows[1][0]), Number(rows[2][0])]).split("\n").filter(l => l !== "");
        lines.forEach((l, i) => line(l, rows[i], () => VELOCITY, 1e-5));
        frame++;
        const dbp = node.dbp();
        if (dbp !== null) line(dbp, D[drawbar++], () => REACTION, 1e-7);
    });
    assert.deepEqual([frame, drawbar], [R.length, D.length]);
    const e = node.errors();
    assert.ok(e.velocity <= VELOCITY && e.pose <= POSE && e.other <= POSE && e.force === 0, JSON.stringify(e));
    keep("message", Math.max(e.pose, e.other));
    // A refused call keeps the node.
    const before = JSON.stringify(node.state());
    assert.throws(() => node.advance(-1));
    assert.throws(() => node.advance(1, NaN));
    assert.throws(() => node.advance(2 ** 16, 1));
    assert.throws(() => node.advance(1, 1e-3), /-3/); // the trace has ended
    assert.throws(() => node.results([0, 0, 0, NaN]));
    assert.throws(() => node.frame([1]));
    if (k === 0) assert.equal(JSON.stringify(node.state()), before);
    memory = Math.max(memory, node.memoryBytes());
}
assert.ok(worst.pose <= POSE && worst.velocity <= VELOCITY && worst.reaction <= REACTION, JSON.stringify(worst));

for (const bad of [{ rig: undefined }, { mass: NaN }, { toeAngle: Infinity }, { location: [0, 0] }, { stepSize: 0 }, { chassisFixed: 1 }, { rig: { kind: "other" } }]) {
    await assert.rejects(createCosimRigNode(wasm, trace(0), { ...options[0], ...bad }), undefined, JSON.stringify(bad));
}
await assert.rejects(createCosimRigNode(wasm, "M,0", options[0]));

const data = path => fs.readFileSync(new URL(`../../data/vehicle/hmmwv/${path}.json`, here), "utf8");
const parts = Object.fromEntries(["chassis/HMMWV_Chassis", "suspension/HMMWV_DoubleWishboneFront", "suspension/HMMWV_DoubleWishboneRear",
    "steering/HMMWV_PitmanArm", "driveline/HMMWV_Driveline4WD", "wheel/HMMWV_Wheel", "brake/HMMWV_BrakeSimple_Front",
    "brake/HMMWV_BrakeSimple_Rear"].map(p => [`hmmwv/${p}.json`, data(p)]));
const car = await createCosimWheeledVehicle(wasm, data("vehicle/HMMWV_Vehicle_4WD"), parts, {
    engine: data("powertrain/HMMWV_EngineShafts"), transmission: data("powertrain/HMMWV_AutomaticTransmissionShafts"), initLoc: [3, 0, 0.45],
});
car.setCompiledQuirks(true);
assert.throws(() => car.replay(trace(3), { chassisFixed: "yes" }));
const replay = car.replay(trace(3), { stepSize: 0.7e-3, chassisFixed: true });
replay.setMaxIterations(4096);
const start = replay.state().chassisCom;
// Steps of 1 ms, each in two substeps.
replay.advance(20, 1e-3);
const e = replay.error();
assert.ok(e.pose <= CAR[0] && e.velocity <= CAR[1] && e.other <= 1e-11, JSON.stringify(e));
assert.deepEqual(replay.state().chassisCom, start);
memory = Math.max(memory, car.memoryBytes());
assert.ok(memory < 96 * 2 ** 20);
console.log(`rig node: pose ${worst.pose.toExponential(1)}, velocity ${worst.velocity.toExponential(1)}, reaction ${worst.reaction.toExponential(1)} N, messages ${worst.message.toExponential(1)}; vehicle with a fixed chassis: ${e.pose.toExponential(1)}, ${e.velocity.toExponential(1)}; ${memory / 2 ** 20} MiB`);

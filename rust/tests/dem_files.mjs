// Text files of Chrono::DEM through Wasm against dem-files.txt, byte for
// byte: WriteMesh, WriteMeshes, WriteContactHistoryFile and
// ReadContactHistoryFile, ShowJSONUsage; WriteContactInfoFile against the
// contacts of the same step.
// Run from the repository root after building the release Wasm module.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createDem, demJsonUsage, resumeDem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const text = await readFile(new URL("dem-files.txt", import.meta.url), "utf8");
const sections = new Map(text.split(/^== /m).slice(1).map(s => {
    const end = s.indexOf("\n");
    return [s.slice(0, end), s.slice(end + 1)];
}));
assert.equal(sections.size, 9);
assert.equal(await demJsonUsage(module), sections.get("usage"));

const scene = { radius: 0.5, mass: 2, stiffness: 1e4, damping: 1, min: [-5, -5, -5], max: [5, 5, 5],
    particles: [0, 1, 2, 3].map(x => ({ position: [x, 0, 0] })) };
const friction = { coefficient: 0.5, stiffness: 1e3, damping: 1 };
{
    const small = { positions: [0, 0, 0, 0.1, 0, 0, 0, 0.2, 0], indices: [2, 0, 1], mass: 1 };
    const sim = await createDem(module, { ...scene, meshes: [
        { positions: [-1.5, -1, 0, 1.25, -1, 1 / 3, 0, 2.000001, 1e-7, 123456.75, 1, 2], indices: [0, 1, 2, 1, 3, 2], mass: 1 },
        { ...small, position: [0.1, -2.7, 3.3], rotation: [0.5, 0.1, -0.7, 0.5] }, { ...small, position: [1, 1, 1] }] });
    assert.equal(sim.meshFile(0), sections.get("mesh 0"));
    assert.equal(sim.meshFile(1), sections.get("mesh 1"));
    assert.equal(sim.meshesFile(), sections.get("meshes"));
    assert.throws(() => sim.meshFile(3), RangeError);
    sim.setOutput({ mode: "none" });
    assert.equal(sim.meshesFile(), "");
    assert.throws(() => sim.contactInfoFile(), RangeError);
    assert.equal(sim.contactHistoryFile(), "");
}
{
    const sim = await createDem(module, { ...scene, friction: { ...friction, mode: "multi" } });
    assert.throws(() => sim.meshesFile(), RangeError);
    const multi = sections.get("history multi");
    assert.equal(sim.readContactHistory(multi), 4);
    assert.equal(sim.contactHistoryFile(), multi);
    const before = sim.checkpoint();
    for (const bad of ["x", multi.replace("1 9 ", "1 11 "), multi.split("\n").slice(0, 4).join("\n"), 7]) {
        assert.throws(() => sim.readContactHistory(bad), RangeError);
        assert.deepEqual(sim.checkpoint(), before);
    }
    assert.equal((await resumeDem(module, before)).contactHistoryFile(), multi);
}
{
    const particles = [{ position: [0, 0, 0], velocity: [0, 0.3, 0] }, { position: [0.9, 0, 0] }, { position: [0.45, 0.8, 0] }];
    const sim = await createDem(module, { ...scene, particles, friction, rollingResistance: { pair: 0.1, wall: 0 } });
    sim.setRecordingContactInfo(true);
    await sim.step(1e-4, 5);
    const lines = sim.contactInfoFile().split("\n");
    assert.equal(lines[0], "bi, bj, n_mag, fx, fy, fz, mx, my, mz");
    const contacts = sim.contacts().sort((a, b) => a.particle - b.particle || a.partner - b.partner);
    assert.equal(contacts.length, 3);
    contacts.forEach((c, i) => {
        const [bi, bj, n, ...f] = lines[i + 1].split(", ").map(Number);
        assert.deepEqual([bi, bj], [c.particle, c.partner]);
        const torque = sim.contactValue("rollingFrictionTorque", bi, bj, false);
        [Math.hypot(...c.normalForce), ...c.tangentialForce, ...torque].forEach((v, k) =>
            assert.ok(Math.abs([n, ...f][k] - v) <= 6e-6 * Math.abs(v), `${v}`));
    });
    assert.equal(lines.length, 5);
}
console.log("dem_files.mjs passed");

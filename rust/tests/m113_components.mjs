import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const world = await createSystem(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const before = world.checkpoint();
const rows = (await readFile(new URL("m113-components.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 6);
rows.forEach((row, scenario) => {
    assert.equal(row.length, 616);
    assert.equal(row[0], scenario);
    const chassis = { position: row.slice(1, 4), rotation: row.slice(4, 8) };
    const travel = i => ({ angles: Float64Array.from(row.slice(i, i + 5)), speeds: row.slice(i + 5, i + 10),
        idlerPosition: row[i + 10], idlerSpeed: row[i + 11] });
    const model = scenario === 0 ? world.m113Components() :
        world.m113Components({ chassis, left: travel(8), right: travel(20) });
    let i = 32;
    function check(x, tolerance = 1e-12) {
        const expected = row[i];
        assert.ok(Math.abs(x - expected) < tolerance + 1e-13 * Math.abs(expected),
            `case ${scenario} field ${i}: ${x} vs ${expected}`);
        i++;
    }
    function xyz(p) {
        assert.equal(p.length, 3);
        for (const x of p) check(x);
    }
    function frame({ position, rotation }) {
        xyz(position);
        const dot = rotation.reduce((s, x, j) => s + x * row[i + j], 0);
        for (const x of rotation) check(Math.sign(dot) * x);
    }
    function part(body) {
        frame(body);
        check(body.mass);
        xyz(body.inertia);
    }
    function load(l) { xyz(l ? [l.length, l.velocity, l.force] : [0, 0, 0]); }
    function properties({ mass, com, inertia }) {
        check(mass);
        xyz(com);
        for (const [j, k] of [[0, 0], [1, 1], [2, 2], [0, 1], [0, 2], [1, 2]]) {
            check(inertia[j][k], 4e-9);
            assert.equal(inertia[j][k], inertia[k][j]);
        }
    }
    part(model.chassis);
    frame(model.driver);
    for (const { sprocket, idler, suspensions, shoes, properties: aggregate } of [model.left, model.right]) {
        part(sprocket);
        part(idler.carrier);
        part(idler.wheel);
        xyz(idler.carrierChassis);
        xyz(idler.tsdaChassis);
        xyz(idler.tsdaCarrier);
        load(idler.tensioner);
        assert.deepEqual(suspensions.map(s => s.shock !== null), [true, true, false, false, true]);
        for (const s of suspensions) {
            part(s.arm);
            part(s.wheel);
            xyz(s.armChassis);
            xyz(s.armWheel);
            xyz(s.shockC);
            xyz(s.shockA);
            xyz([s.angle, s.speed, s.springTorque]);
            load(s.shock);
        }
        check(shoes.length);
        part(shoes[0]);
        part(shoes.at(-1));
        properties(aggregate);
    }
    properties(model.properties);
    assert.equal(i, row.length);
});
for (const options of [
    null, [], { front: {} }, { chassis: { rotation: [2, 0, 0, 0] } },
    { left: null }, { right: { speed: 1 } }, { left: { angles: [0] } },
    { right: { angles: [0, 0, Math.PI, 0, 0] } },
    { left: { speeds: [0, 0, 0, NaN, 0] } },
    { right: { idlerPosition: .5 } }, { left: { idlerSpeed: Number.MAX_VALUE } },
]) {
    assert.throws(() => world.m113Components(options), RangeError);
}
assert.deepEqual(world.checkpoint(), before);

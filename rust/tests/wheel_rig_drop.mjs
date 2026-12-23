// Replays rust/tests/wheel-rig-drop.csv (src/tests/rust/wheel-rig-drop.sh) through Wasm with the windows and
// tolerance of wheel_rig_drop.rs: the compiled ChWheelTestRig in DROP mode with the HMMWV rigid tire, its free fall
// and the step of its first contact on the default (Bullet) contact path.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("wheel-rig-drop.csv", import.meta.url), "utf8");
const table = csv.trim().split("\n").map(line => line.split(",").map(Number));
const rows = kind => table.filter(r => r[0] === kind).map(r => r.slice(1));
const [info] = rows(0), bodies = rows(1), materials = rows(2), steps = rows(3);
assert.equal(steps.length, 100);
const firstContact = 45;
// The hub axis is local Z turned onto world Y (a turn of -pi/2 about X).
const turn = [Math.cos(-Math.PI / 4), Math.sin(-Math.PI / 4), 0, 0];

async function scene(patchLift = 0) {
    const [dt, gravity, terrain, center, offset, radius] = info;
    assert.deepEqual(info.slice(6, 12), [1, 0, 1, 1, 1, 1e-4]);
    const world = await createSystem(module, [0, 0, -gravity]);
    world.setJointSolver("chrono-psor");
    world.setSmc();
    const add = (b, shape = {}) => {
        const id = world.addBody({ mass: b[1], position: b.slice(5, 8), fixed: b[14] !== 0, inertia: b.slice(2, 5), ...shape });
        return id;
    };
    const material = (id, m) => {
        world.setMaterial(id, { friction: m[1], restitution: m[2] });
        world.setHertzMaterial(id, { young: m[3], poisson: m[4] });
        world.setSmcMaterial(id, { kn: m[5], kt: m[6], gn: m[7], gt: m[8], adhesion: m[9], adhesionDmt: m[10] });
    };
    for (const b of bodies.slice(0, 4)) add(b);
    const h = bodies[4];
    const hub = add([...h.slice(0, 2), h[2], h[4], h[3], ...h.slice(5)], { cylinder: [radius, 0.254] });
    world.setOrientation(hub, turn);
    material(hub, materials[0]);
    const p = bodies[5];
    const patch = world.addBody({ mass: p[1], fixed: true, box: [1.6, 1, 0.1], position: [center, offset, terrain - 0.05 + patchLift] });
    material(patch, materials[1]);
    const point = h.slice(5, 8);
    world.addPrismatic(1, 0, [0, 0, 0], [1, 0, 0]);
    world.addPrismatic(1, 2, [0, 0, 0], [0, 0, 1]);
    world.addWeld(2, 3);
    world.addRevolute(hub, 3, point, [0, 1, 0]);
    return { world, dt, hub };
}

// Hub state in the table columns: the C++ hub frame is this hub frame turned back.
function state(world, hub) {
    const { position, orientation: [w, x, y, z], velocity, angularVelocity } = world.state(hub);
    const [tw, tx] = [turn[0], -turn[1]];
    const q = [w * tw - x * tx, w * tx + x * tw, y * tw + z * tx, z * tw - y * tx];
    return [...position, ...q, ...velocity, ...angularVelocity];
}

let worst = 0;
{
    const { world, dt, hub } = await scene();
    for (let step = 0; step <= firstContact; ++step) {
        world.step(dt);
        const row = steps[step];
        assert.equal(row[0], step);
        const contacts = world.contactReports().length;
        if (step < firstContact) {
            assert.deepEqual([row[2], contacts], [0, 0], `step ${step}`);
            state(world, hub).forEach((v, k) => { worst = Math.max(worst, Math.abs(v - row[3 + k])); });
        } else {
            assert.ok(row[2] > 0 && contacts > 0, `step ${step}`);
        }
    }
    assert.ok(worst < 2.8e-13, `${worst}`);
}
// A rig step of 2 ms or a patch 1 mm higher parts from the table before the first contact.
{
    const { world, dt, hub } = await scene();
    world.step(2 * dt);
    assert.ok(Math.abs(state(world, hub)[9] - steps[0][12]) > 1e-3);
    const raised = await scene(1e-3);
    let first;
    for (let step = 0; step < firstContact && first === undefined; ++step) {
        raised.world.step(raised.dt);
        if (raised.world.contactReports().length) first = step;
    }
    assert.ok(first !== undefined && first < firstContact, `${first}`);
}
console.log(`wheel_rig_drop: free fall of ${firstContact} steps within ${worst}, first contact at step ${firstContact}`);

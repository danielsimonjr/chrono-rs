// Moving three-body loop with a universal or sliding guide closed by an offset rod.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const dot = (a, b) => a.reduce((sum, x, i) => sum + x * b[i], 0);
await compare(false, "./joint-loop.csv");
await compare(true, "./joint-slider-loop.csv");

async function compare(slider, file) {
    const world = await createSystem(module, [0,0,0]);
    const period = slider ? 128 : 256;
    world.setNsc();
    world.setJointSolver("chrono-psor");
    world.setChronoPsorSettings({ maxIterations: slider ? 300 : 50, tolerance: 0 });
    const masses = [2, 1, 3];
    for (const [i, position] of [[0,0,.375], [.625,-.125,.125], [1.25,.25,-.375]].entries()) {
        const id = world.addBody({ mass: masses[i], position });
        world.setInertia(id, [.5,.5,.5]);
        world.setVelocity(id, [.125,.25,-.0625]);
    }
    const guide = slider ? world.addPrismatic(0,1,[.25,.125,0],[0,0,1])
        : world.addUniversal(0,1,[.25,.125,0],[1,0,0],[0,1,0]);
    const joint = world.addUniversal(1,2,[1,.125,0],[1,0,0],[0,1,0]);
    const rod = world.addDistanceAt(0, 2, [0,.25,.125], [1,.25,.5], Math.hypot(1, .375));
    const csv = await readFile(new URL(file, import.meta.url), "utf8");
    const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
    assert.throws(() => world.distanceReactions(rod), RangeError);
    assert.throws(() => world.prismaticReactions(guide), RangeError);
    assert.throws(() => world.prismaticReactions(joint), RangeError);
    let index = 0, work = 0;
    for (let step = 1; step <= 4 * period; step++) {
        const load = slider ? (step > period && step <= 3 * period ? -8 : 8)
            : step <= period ? 8 : step <= 2 * period ? -8 : 0;
        const force = [slider ? .25 * load : 0, 0, load];
        world.applyForce(0, force);
        world.applyForce(2, force.map(x => -x));
        world.step(1 / 1024);
        const first = slider ? world.prismaticReactions(guide) : world.universalReactions(guide);
        if (slider) {
            const { force, torque } = first[0];
            assert.deepEqual(world.prismaticReaction(guide), { force, torque });
            for (const [i, r] of first.entries()) {
                const body = world.state(i);
                work += (dot(r.force, body.velocity) + dot(r.centerTorque, body.angularVelocity)) / 1024;
            }
        }
        if (step % 16 !== 0 && step % period !== 1) continue;
        const energy = masses.reduce((sum, mass, i) => {
            const state = world.state(i);
            return sum + .5 * mass * Math.hypot(...state.velocity)**2 + .25 * Math.hypot(...state.angularVelocity)**2;
        }, 0);
        const a = world.pointToWorld(0, [0,.25,-.25]);
        const c = world.pointToWorld(2, [-.25,0,.875]);
        const distance = Math.hypot(...a.map((v, i) => v - c[i]));
        const values = [step, world.time, energy, distance, world.distanceReaction(rod)];
        for (const pair of [first, world.universalReactions(joint), world.distanceReactions(rod)]) {
            for (const r of pair) values.push(...r.anchor, ...r.force, ...r.torque);
        }
        if (slider) values.push(work);
        const expected = rows[index++];
        assert.equal(values.length, expected.length);
        values.forEach((x, i) => {
            const tolerance = i < 2 ? 0 : i === 59 ? 1e-12 : i < 4 || (i >= 5 && (i - 5) % 9 < 3) ? 1e-10 : 1e-8;
            assert.ok(Math.abs(x - expected[i]) <= tolerance, `step ${step} field ${i} ${x} vs ${expected[i]}`);
        });
        if (step === 2 * period) {
            world.restore(world.checkpoint());
            assert.throws(() => world.prismaticReactions(guide), RangeError);
        }
    }
    assert.equal(index, rows.length);
}

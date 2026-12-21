// Warm shaft and rigid-body solves from shaft-coupled-sweep.sh.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShaftCoupledSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(process.argv[2] ??
    "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("shaft-coupled-sweep.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(row => row.split(",").map(Number));

let index = 0, maxError = 0;
for (const jacobi of [false, true]) {
    for (const angled of [false, true]) {
        const system = await createShaftCoupledSystem(module, [0, 0, -1]);
        const { world, train } = system;
        world.setJointSolver(jacobi ? "pjacobi" : "chrono-psor");
        const settings = { maxIterations: 6, omega: jacobi ? 0.25 : 0.75, sharpness: 0.875 };
        if (jacobi) world.setJacobiSettings(settings);
        else world.setChronoPsorSettings(settings);
        const body = world.addBody({ mass: 3, inertia: [2, 3, 4], position: [1, -0.5, 2] });
        world.setOrientation(body, [0.8, 0, 0.6, 0]);
        world.setVelocity(body, [0.5, 0.25, -0.5]);
        world.setAngularVelocity(body, [0.25, -0.125, 0.5]);
        world.accumulateTorque(body, world.addAccumulator(body), [0.5, -0.25, 1], true);
        const a = train.addShaft({ inertia: 2, angle: 8, speed: 0.25 });
        const b = train.addShaft({ inertia: 0.5, angle: -4, speed: -0.125 });
        const c = train.addShaft({ inertia: 0.75 });
        const clutch = train.addClutch(a, b, 2.5, 0.25);
        const gear = system.addGearbox(a, b, body, -0.75, [0, 0, 1], angled ? [1, 0, 0] : undefined);
        const rot = system.coupleRotation(b, body, [1, 0, 0]);
        const slide = system.coupleTranslation(c, body, [0, -1, 0], [0, 0.25, 0.5]);
        for (let n = 1; n <= 32; ++n) {
            const row = rows[index++];
            assert.equal(row.length, 45);
            assert.deepEqual(row.slice(0, 3), [+jacobi, +angled, n]);
            system.setGearboxRatio(gear, row[4]);
            train.setModulation(clutch, row[5]);
            for (const shaft of [a, b, c]) train.setTorque(shaft, row[6 + shaft]);
            if (n === 25) {
                const options = { ...settings, tolerance: 0.005 };
                if (jacobi) world.setJacobiSettings(options);
                else world.setChronoPsorSettings(options);
            }
            if (n === 17 || n === 25) {
                const bytes = system.checkpoint();
                system.restore(bytes);
                assert.deepEqual(system.checkpoint(), bytes);
            }
            system.step(row[3], { warmStart: true });
            const truss = world.state(body);
            const torque = system.gearboxReactions(gear);
            const got = [];
            for (const shaft of [a, b, c]) {
                const { angle, speed } = train.state(shaft);
                got.push(angle, speed);
            }
            got.push(...truss.position, ...truss.velocity, ...truss.orientation, ...truss.angularVelocity,
                train.reaction(clutch), torque.input, torque.output, ...torque.housing);
            for (const id of [rot, slide]) {
                const reaction = system.shaftBodyState(id).chronoReaction;
                got.push(reaction.shaft, ...reaction.body);
            }
            const stats = jacobi ? world.jacobiSolveStats() : world.chronoPsorSolveStats();
            got.push(stats.iterations, stats.maxViolation, stats.maxDelta);
            assert.equal(got.length, 36);
            got.forEach((v, i) => {
                const error = Math.abs(v - row[i + 9]);
                maxError = Math.max(maxError, error);
                assert.ok(error < 1e-10, `row ${index}, col ${i + 9}: ${v} vs ${row[i + 9]}`);
            });
        }
        const before = system.checkpoint();
        assert.throws(() => system.step(0, { warmStart: true }));
        assert.throws(() => system.step(1 / 128, { warmStart: 1 }));
        assert.throws(() => system.step(1 / 128, { warm: true }));
        assert.deepEqual(system.checkpoint(), before);
        world.setJointSolver("psor");
        const cold = system.checkpoint();
        assert.throws(() => system.step(1 / 128, { warmStart: true }));
        assert.deepEqual(system.checkpoint(), cold);
    }
}
assert.equal(index, rows.length);
console.log({ steps: index, maxError });

// Evolve both the fluid states and rigid mechanisms. Only command inputs come from Chrono.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";
import { dt, measure, setup } from "./common/hydraulic.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
async function rows(file) {
    const text = await readFile(new URL(file, import.meta.url), "utf8");
    return text.trim().split("\n").map(row => row.split(",").map(Number));
}

async function triple() {
    const w = await setup(module, false);
    const id = w.addBody({ mass: 250, position: [1, .25, .5] });
    w.setVelocity(id, [.0078125, 0, .0625]);
    w.setAngularVelocity(id, [0, .25, 0]);
    w.setInertia(id, [12, 15, 20]);
    assert.equal(w.addHydraulic(1, id, { anchorA: [.125, 0, .25], anchorB: [-.125, 0, -.25], throttle: true }), 1);
    return w;
}

function sample(w, two) {
    const single = measure(w);
    if (!two) return single;
    const values = [];
    for (const id of [0, 1]) {
        const { spool, pressure, stroke, force } = w.hydraulicState(id);
        values.push(spool, ...pressure, stroke, force);
    }
    const body = w.state(2), applied = w.appliedLoad(2);
    return [...values, ...single.slice(7), ...body.position, ...body.orientation, ...body.velocity,
        ...body.angularVelocity, ...applied.force, ...applied.torque];
}

function replay(w, data, solver, two, throttle = false) {
    assert.equal(data.length, 24);
    const circuits = two ? 12 : 7;
    for (let step = 1; step <= data.length; ++step) {
        const row = data[step - 1];
        assert.equal(row.length, two ? 72 : 48);
        if (two) {
            assert.equal(row[0], step);
            w.setHydraulicCommand(0, row[1]);
            w.setHydraulicCommand(1, row[2]);
        } else {
            assert.deepEqual(row.slice(0, 2), [+throttle, step]);
            w.setHydraulicCommand(0, row[2]);
        }
        if ([9, 13, 21].includes(step)) {
            // The command just changed. The cached sample still drives the next solve.
            const saved = w.checkpoint();
            w.restore(saved);
            assert.deepEqual(w.checkpoint(), saved);
        }
        w.stepLinearizedHydraulics(dt, solver);
        assert.equal(w.time, step * dt);
        const values = sample(w, two);
        assert.equal(values.length, row.length - 3);
        values.forEach((value, i) => {
            const entry = i % (two ? 6 : 7);
            const tolerance = i < circuits
                ? entry < 4 ? 0 : entry === (two ? 5 : 6) ? 1e-9 : 1e-14
                : (i - circuits) % 19 >= 13 ? 1e-9 : 1e-14;
            assert.ok(Math.abs(value - row[i + 3]) <= tolerance,
                `two=${two}, throttle=${throttle}, step ${step} field ${i + 3}: ${value} vs ${row[i + 3]}`);
        });
    }
}

const single = await rows("hydraulic-applied.csv");
for (const solver of ["reduced", "sparse-qr"]) {
    replay(await setup(module, false), single.slice(0, 24), solver, false);
    replay(await setup(module, true), single.slice(24), solver, false, true);
    replay(await triple(), await rows("hydraulic-linearized.csv"), solver, true);
}

// 21 moving bodies and three ODE states exceed the QR limit by one.
{
    const world = await setup(module, false);
    for (let i = 2; i <= 20; ++i) world.addBody({ position: [i, 0, 0] });
    const before = world.checkpoint();
    for (const invalid of ["sparse-qr", "qr", 1, null, {}]) {
        assert.throws(() => world.stepLinearizedHydraulics(dt, invalid), RangeError);
        assert.deepEqual(world.checkpoint(), before);
    }
    world.stepLinearizedHydraulics(dt);
}

// Bad time, chamber collapse, invalid history and unsupported assemblies are atomic.
{
    const w = await triple();
    w.setHydraulicCommand(0, .5);
    w.stepLinearizedHydraulics(dt);
    w.applyForce(1, [100, 0, 0]);
    const saved = w.checkpoint(), values = sample(w, true);
    for (const bad of [0, -dt, NaN, Infinity, Number.MAX_VALUE, 1, "1"]) {
        assert.throws(() => w.stepLinearizedHydraulics(bad), RangeError);
        assert.deepEqual(w.checkpoint(), saved);
        assert.deepEqual(sample(w, true), values);
    }
    const offset = Buffer.from(saved).indexOf("HY02");
    assert.ok(offset >= 0);
    for (const [where, value] of [[4, 1], [8, -.2], [16, Infinity], [24, NaN]]) {
        const damaged = saved.slice();
        const view = new DataView(damaged.buffer, damaged.byteOffset);
        if (where === 4) view.setUint32(offset + where, value, true);
        else view.setFloat64(offset + where, value, true);
        assert.throws(() => w.restore(damaged), RangeError);
        assert.deepEqual(w.checkpoint(), saved);
    }
    w.stepLinearizedHydraulics(dt);
    const after = w.checkpoint();
    w.restore(saved);
    w.stepLinearizedHydraulics(dt);
    assert.deepEqual(w.checkpoint(), after);
    w.addLockRevolute(0, 1, [0, 0, 0], [1, 0, 0, 0]);
    const joined = w.checkpoint();
    assert.throws(() => w.stepLinearizedHydraulics(dt), RangeError);
    assert.deepEqual(w.checkpoint(), joined);
}

{
    const w = await createSystem(module, [0, 0, 0]);
    const a = w.addBody({ fixed: true }), b = w.addBody({ mass: 500, position: [1, 0, 0] });
    assert.throws(() => w.stepLinearizedHydraulics(dt), RangeError);
    w.addHydraulic(a, b);
    w.setHydraulicCommand(0, .5);
    w.stepLinearizedHydraulics(dt);
    assert.deepEqual(w.state(a).position, [0, 0, 0]);
    assert.ok(w.state(b).velocity[0] < 0);
    assert.ok(Buffer.from(w.checkpoint()).includes("HY02"));
    w.step(dt);
    assert.ok(!Buffer.from(w.checkpoint()).includes("HY02"));
}

// ChShaftsFreewheel through WebAssembly: the table and tolerances of shaft_freewheel.rs.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShaftSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const DT = 1e-3, ANGLE = 1e-10, TORQUE = 1e-7;
const rows = (await readFile(new URL("shaft-freewheel.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 7 * 122);
const options = [{ teeth: 24 }, { teeth: 16, phase: 0.05, forward: false }, { pitch: 0 }, { pitch: 0.5, phase: -0.2 }, {},
    { forward: false }, { pitch: 0.1, phase: 0.1, compiledQuirks: true }];
const worst = [0, 0];
for (let id = 0; id < 7; id++) {
    const train = await createShaftSystem(module);
    const a = train.addShaft({ inertia: 2, speed: [1, -1, 1, 0.5, 1, -1, 0][id], angle: id === 3 || id === 6 ? 0.3 : 0 });
    const b = train.addShaft({ inertia: 3 });
    const wheel = train.addFreewheel(a, b, options[id]);
    const sign = id === 1 || id === 5 ? -1 : 1;
    let done = 0;
    for (const row of rows.filter(r => r[0] === id)) {
        for (; done < row[1]; done++) {
            if (done === 500 && (id === 4 || id === 5)) {
                train.setShaftMotion(a, { angle: train.state(a).angle - sign * 0.4 });
            }
            train.setTorque(a, sign * (40 * Math.sin(2 * Math.PI * done * DT / 0.6) - 10));
            train.setTorque(b, -1);
            train.step(DT);
        }
        const q = train.freewheelQuery(wheel), [sa, sb] = [train.state(a), train.state(b)];
        const near = [[sa.angle, 0], [sb.angle, 0], [sa.speed, 0], [sb.speed, 0], [q.reactions[0], 1], [q.reactions[1], 1],
            [q.violation, 0], [q.maxReached, 0]];
        near.forEach(([value, kind], i) => {
            const error = Math.abs(value - row[3 + i]);
            worst[kind] = Math.max(worst[kind], error);
            assert.ok(error <= [ANGLE, TORQUE][kind], `case ${id} step ${done} field ${i}: ${value} vs ${row[3 + i]}`);
        });
        assert.deepEqual([q.teethVane, +q.engaged, q.ratchetingStep, +q.jamming, +q.ratcheting, +q.freeForward, q.phase,
            q.bilateralConstraints], row.slice(11).map(v => v + 0), `case ${id} step ${done}`); // -0 of C++ as 0
        assert.equal(q.free, false);
    }
}
// Rejections: another link kind, zero teeth, teeth beyond 32 bits; the train keeps its links.
const train = await createShaftSystem(module);
const a = train.addShaft(), b = train.addShaft();
const gear = train.addGear(a, b, 2);
assert.throws(() => train.freewheelQuery(gear), RangeError);
assert.throws(() => train.addFreewheel(a, b, { teeth: 0 }), RangeError);
assert.throws(() => train.addFreewheel(a, b, { teeth: 2 ** 32 }), RangeError);
assert.throws(() => train.addFreewheel(a, b, { compiledQuirks: 1 }), RangeError);
for (const compiledQuirks of [false, true]) {
    for (const options of [
        { teeth: -2 }, { pitch: -0.25 }, { pitch: Number.MIN_VALUE },
        { pitch: Infinity }, { pitch: -Infinity }, { pitch: NaN },
        { phase: Infinity }, { phase: -Infinity }, { phase: NaN }
    ]) {
        assert.throws(() => train.addFreewheel(a, b, { ...options, compiledQuirks }), RangeError);
    }
}
// Invalid requests leave the next link slot free. Zero pitch explicitly selects jamming.
const jam = train.addFreewheel(a, b, { pitch: 0, phase: -0.125, forward: false });
assert.equal(jam, gear + 1);
const state = train.freewheelQuery(jam);
assert.equal(state.jamming, true);
assert.equal(state.ratcheting, false);
assert.equal(state.teethVane, 0);
assert.equal(state.violation, 0);
// The largest count is accepted.
assert.equal(train.freewheelQuery(train.addFreewheel(a, b, { teeth: 2 ** 32 - 1 })).ratchetingStep, 2 * Math.PI / (2 ** 32 - 1));
// The default keeps a tooth at 0.3 rad that the compiled floor loses.
{
    const t = await createShaftSystem(module);
    const [c, d] = [t.addShaft({ angle: 0.3 }), t.addShaft()];
    const vane = options => t.freewheelQuery(t.addFreewheel(c, d, { pitch: 0.1, phase: 0.1, ...options })).teethVane;
    assert.deepEqual([vane({}), vane({ compiledQuirks: true })], [2, 1]);
}
assert.equal(train.freewheelQuery(train.addFreewheel(a, b, { teeth: 4 })).ratchetingStep, Math.PI / 2);
console.log(`freewheel: ${rows.length} rows, angle ${worst[0].toExponential(2)}, torque ${worst[1].toExponential(2)}`);

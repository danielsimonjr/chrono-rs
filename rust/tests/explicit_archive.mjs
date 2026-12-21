// CHRONO_EXPLICIT_REWRITE_DIR exports records for C++ reload via explicit-archive.sh.
import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { join } from "node:path";
import { createExplicitStepper, readExplicitArchive, writeExplicitArchive,
    readImplicitArchive } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const fixture = name => readFile(new URL(name, import.meta.url), "utf8");
const rows = (await fixture("explicit-archive.csv")).trim().split("\n").map(line => line.split(",").map(Number));
const methods = ["EULER_EXPLICIT_I", "EULER_EXPLICIT_II", "EULER_SEMI_IMPLICIT",
    "RUNGE_KUTTA", "HEUN", "LEAPFROG"];
const initial = { position: [0.25, -0.5], velocity: [-1.2, 0.7], acceleration: [0.1, -0.3] };
for (let id = 0; id < 18; id++) {
    const name = `explicit-archive-${id}.json`;
    const text = await fixture(name);
    const a = await readExplicitArchive(source, text);
    const method = Math.floor(id / 3);
    assert.equal(a.timestepperType, methods[method]);
    assert.equal(a.objectId, id % 2 ? 1000000001 : null);
    assert.equal(a.penaltyId, id % 3 ? 1000000001 + id % 2 : null);
    const rewrite = await writeExplicitArchive(source, a);
    assert.deepEqual(await readExplicitArchive(source, rewrite), a);
    await assert.rejects(readImplicitArchive(source, text), RangeError);
    if (process.env.CHRONO_EXPLICIT_REWRITE_DIR)
        await writeFile(join(process.env.CHRONO_EXPLICIT_REWRITE_DIR, name), rewrite);
    if (id === 1) {
        for (const [from, to] of [
            ["ChTimestepperEulerExplicitIorder", "ChTimestepperHHT"], ["1000000002", "1000000001"],
            ['"_version":1', '"_version":0'], ['"Ck_penalty":1000', '"Ck_penalty":-1'],
            ['"c_penalty"', '"verbose":true,"c_penalty"'], ["Cr_penalty", "error"],
        ]) {
            const invalid = rewrite.replace(from, to);
            assert.notEqual(invalid, rewrite);
            await assert.rejects(readExplicitArchive(source, invalid), RangeError);
        }
        for (const edit of [{ objectId: 0 }, { penaltyId: null }, { penaltyId: a.objectId },
            { timestepperType: "NEWMARK" }, { options: { penalty: { error: 1 } } }])
            await assert.rejects(writeExplicitArchive(source, { ...a, ...edit }), RangeError);
    }
    const stepper = await createExplicitStepper(source,
        { ...initial, timestepperType: a.timestepperType, ...a.options });
    assert.equal(stepper.timestepperType, a.timestepperType);
    assert.deepEqual(stepper.penalty, a.options.penalty);
    assert.equal(stepper.lumpingError, 0);
    let calls = 0, ck = 0, cr = 0;
    for (let frame = 1; frame <= 16; frame++) {
        if (frame === 9) stepper.resetLumpingError();
        const result = stepper.step(frame <= 8 ? 1 / 32 : 1 / 64, (t, x, v, p) => {
            ++calls;
            if (p) {
                ck = p.stiffness;
                cr = p.damping;
                p.error += 0.125;
            }
            return [(1 + Math.cos(t) - 3.5 * x[0] - 0.25 * v[0] + 0.75 * x[1]) / 2,
                (0.5 * t - 2 * x[1] - 0.125 * v[1] + 0.75 * x[0]) / 3];
        });
        const r = rows.shift();
        assert.equal(r.length, 14);
        assert.deepEqual(stepper.state(), result);
        assert.deepEqual(r.slice(0, 8), [id, frame, method, calls, result.time, ck, cr, stepper.lumpingError]);
        [...result.position, ...result.velocity, ...result.acceleration].forEach((x, i) => {
            assert.ok(Math.abs(x - r[8 + i]) < 2e-14, `case ${id} frame ${frame} field ${i}: ${x} vs ${r[8 + i]}`);
        });
    }
}
assert.equal(rows.length, 0);
const model = await createExplicitStepper(source, { ...initial, timestepperType: "RUNGE_KUTTA" });
model.setConstraintsAsPenalty();
assert.deepEqual(model.penalty, { stiffness: 1000, damping: 0 });
const before = model.state();
let calls = 0;
assert.throws(() => model.step(0.1, (t, x, v, p) => {
    p.error = 7;
    if (++calls === 3) throw new Error("callback failed");
    return [0, 0];
}), /callback failed/);
assert.equal(calls, 3);
for (const invalid of [() => [1], () => [NaN, 0], () => model.resetLumpingError(),
    () => model.step(0.1, () => [0, 0]), () => model.setConstraintsAsPenalty(null)])
    assert.throws(() => model.step(0.1, invalid), RangeError);
assert.deepEqual(model.state(), before);
assert.equal(model.lumpingError, 0);
model.setConstraintsAsPenalty(null);
assert.equal(model.penalty, null);
model.step(0.01, () => new Float64Array(2));
for (const invalid of [{ position: [] }, { acceleration: [0] }, { timestepperType: "BAD" },
    { position: Array(129).fill(0) }, { penalty: { damping: -1 } }, { time: NaN }])
    await assert.rejects(createExplicitStepper(source, { ...initial, ...invalid }), RangeError);
console.log("Explicit integrators matched 288 C++ frames and all penalty settings");

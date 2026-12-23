// Replay bullet-compound.csv through Wasm: a cylinder carried with a shape frame (a Bullet compound of one child)
// has no contact while its world box and the world box of the floor are apart (TestAabbAgainstAabb2, closed boxes).
// No tolerance: the checks compare contact counts and the Boolean of the box test.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("bullet-compound.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 2 * 4 * (41 + 29));
const tilts = [0, 0.1, 0.3, 0.785398163397448];
const multiply = ([a, b, c, d], [e, f, g, h]) => [a * e - b * f - c * g - d * h, a * f + b * e + c * h - d * g,
    a * g - b * h + c * e + d * f, a * h + b * g - c * f + d * e];
const rotate = (q, v) => multiply(multiply(q, [0, ...v]), [q[0], -q[1], -q[2], -q[3]]).slice(1);
const touch = (a, b) => [0, 1, 2].every(i => a.min[i] <= b.max[i] && b.min[i] <= a.max[i]);

async function boxes(tilt, lift) {
    const turn = [Math.cos(tilt / 2), 0, Math.sin(tilt / 2), 0];
    const rotation = multiply(turn, [Math.SQRT1_2, Math.SQRT1_2, 0, 0]);
    const center = rotate(turn, [0, 0.1, 0]);
    const az = Math.abs(rotate(rotation, [0, 0, 1])[2]);
    const support = 0.125 * az + 0.25 * Math.sqrt(Math.max(0, 1 - az * az));
    const world = await createSystem(source, [0, 0, 0]);
    // ChSystemNSC: the envelope 0.03 m enters the boxes.
    world.setNsc();
    const floor = world.addBody({ box: [2, 2, 0.5], fixed: true });
    const cylinder = world.addBody({ mass: 10, cylinder: [0.25, 0.25],
        position: [center[0], center[1], center[2] + 0.25 + lift + support] });
    world.setOrientation(cylinder, rotation);
    return [world.modelBounds(cylinder), world.modelBounds(floor)];
}

let culled = 0, band = 0;
for (const [part, mode, tilt, , lift, count] of rows) {
    const [child, floor] = await boxes(tilts[tilt], lift);
    if (touch(child, floor)) continue;
    if (mode === 0) {
        assert.equal(count, 0, `part ${part} tilt ${tilt} lift ${lift}`);
        culled++;
    } else if (count > 0) {
        band++;
    }
}
// 24 framed rows lie apart and have no contact; at 3 lifts the centered cylinder has one.
assert.deepEqual([culled, band], [24, 3]);
// The framed cylinder keeps one contact per step, the centered one gathers two.
const most = mode => Math.max(...rows.filter(r => r[0] === 1 && r[1] === mode).map(r => r[5]));
assert.deepEqual([most(0), most(1)], [1, 2]);

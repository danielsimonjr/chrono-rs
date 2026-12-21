import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createPathView } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
async function fixture(file) {
    const text = await readFile(new URL(file, import.meta.url), "utf8");
    return text.trim().split("\n").map(line => line.split(",").map(Number));
}
const poses = await fixture("irrlicht-paths.csv");
const frames = poses.map(row => [2, 15, 28].map(i => ({
    position: row.slice(i, i + 3), rotation: row.slice(i + 3, i + 7),
})));
const markers = [
    { body: 0, local: [.5,-.5,0], color: [255,0,0] },
    { body: 1, local: [0,.5,0], color: [0,255,0] },
    { body: 2, local: [0,.5,0], color: new Uint8Array([0,0,255]) },
];
const events = await fixture("irrlicht-window.csv");
assert.equal(events.length, 115);
const view = await createPathView(module, { frames, dt: .01 });
const codes = ["", "Space", "KeyN", "KeyR", "Escape"];
let presses = 0, releases = 0;
for (const row of events) {
    assert.equal(row.length, 20);
    const [op, index, paused, downs, ups] = row;
    if (op === 0) view.tick();
    else {
        if (op < 0) presses++;
        else releases++;
        assert.equal(view.key(codes[Math.abs(op)], op < 0), op !== 4);
    }
    assert.deepEqual([downs, ups], [presses, releases]);
    if (op === 4) {
        assert.ok(row.slice(5).every(v => v === 0));
        assert.throws(() => view.renderMarkers(markers), RangeError);
        continue;
    }
    assert.deepEqual(view.state(), { index, time: index * .01, paused: !!paused });
    const { width, height, rgba } = view.renderMarkers(markers);
    assert.deepEqual([width, height], [800, 600]);
    const expected = Buffer.alloc(4 * width * height, Buffer.from([0,0,0,255]));
    markers.forEach(({ color }, i) => {
        const x = row[5 + i * 2], y = row[6 + i * 2];
        const j = 11 + 3 * i;
        assert.deepEqual(row.slice(j, j + 3), [25, 25 * x, 25 * y]);
        for (let v = y - 2; v <= y + 2; v++) for (let u = x - 2; u <= x + 2; u++)
            expected.set(color, (v * width + u) * 4);
    });
    assert.ok(expected.equals(Buffer.from(rgba.buffer, rgba.byteOffset, rgba.length)), "pixels at " + index);
}
assert.deepEqual([presses, releases], [6, 6]);
assert.throws(() => view.key("Escape", false), RangeError);
view.dispose();

const other = await createPathView(module, { frames, dt: .01, camera: { width: 7, height: 5 } });
for (const args of [["X", true], ["Space", 1], ["Space"]])
    assert.throws(() => other.key(...args), RangeError);
for (const m of [{ body: 3 }, { local: [0,0,NaN] }, { color: [0,0,-1] }, { color: [1.5,1,1] }])
    assert.throws(() => other.renderMarkers([{ ...markers[0], ...m }]), RangeError);
assert.throws(() => other.renderMarkers(Array(16385).fill(markers[0])), RangeError);
assert.throws(() => other.renderMarkers([], [256,0,0]), RangeError);
const copy = other.renderMarkers([], [20,30,40]).rgba;
other.renderMarkers(markers);
assert.deepEqual(Array.from(copy.slice(0,4)), [20,30,40,255]);
other.setCamera({ width: 8192, height: 513 });
assert.throws(() => other.renderMarkers([]), RangeError);
other.dispose();

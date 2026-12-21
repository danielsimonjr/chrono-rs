import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createPathView } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("irrlicht-paths.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 101);
const frames = rows.map(row => [2, 15, 28].map(i => ({
    position: row.slice(i, i + 3), orientation: row.slice(i + 3, i + 7),
})));
const view = await createPathView(module, { dt: .01, frames });
const markers = [[.5, -.5, 0], [0, .5, 0], [0, .5, 0]];
const snapshot = () => markers.map((marker, i) => view.track(i, marker));
const initial = snapshot();
assert.equal(view.tick().index, 0);
view.play();
for (const row of rows) {
    const { index, time } = view.state();
    assert.equal(index, row[0]);
    assert.ok(Math.abs(time - row[1]) < 2e-15);
    snapshot().forEach(({ point, projection }, i) => {
        assert.equal(projection.visible, true);
        assert.deepEqual(view.project(point), projection);
        [...point, ...projection.pixel, projection.depth].forEach((x, j) => {
            assert.ok(Math.abs(x - row[9 + 13 * i + j]) < 1e-10, `step ${index}, body ${i}, field ${j}`);
        });
    });
    if (index === 32) {
        const stopped = snapshot();
        view.pause();
        assert.equal(view.tick().index, 32);
        assert.deepEqual(snapshot(), stopped);
        assert.equal(view.singleStep().index, 33);
        assert.equal(view.tick().paused, true);
        assert.notDeepEqual(snapshot(), stopped);
        view.play();
    } else view.tick();
}
assert.equal(view.state().paused, true);
assert.equal(view.singleStep().index, 100);
assert.deepEqual(view.reset(), { index: 0, time: 0, paused: true });
assert.deepEqual(snapshot(), initial);
assert.throws(() => view.track(-1), RangeError);
assert.throws(() => view.setCamera({ target: [0, 4, -6] }), RangeError);
assert.deepEqual(snapshot(), initial);
view.setCamera({ eye: [0,0,0], target: [0,0,1], width: 320, height: 240 });
assert.equal(view.project([0,0,-1]), null);
assert.deepEqual(view.project([0,0,1]).pixel, [160,120]);
assert.equal(view.project([0,0,.01]).visible, false);
view.dispose();
view.dispose();
assert.throws(() => view.state(), RangeError);
assert.throws(() => view.track(0), RangeError);
await assert.rejects(createPathView(module, { dt: .01, frames: [frames[0], []] }), RangeError);
await assert.rejects(createPathView(module, { dt: .01, frames: [[{ position: [0,0,0], rotation: [0,0,0,0] }]] }), RangeError);

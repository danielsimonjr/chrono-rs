// ChModalVisualSystemIrrlicht with its panel through Wasm against irrlicht-modes.csv, as irrlicht_modes.rs.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createRenderScene } from "../web/render.mjs";

const wasm = await WebAssembly.compile(await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("irrlicht-modes.csv", import.meta.url), "utf8")).trim().split("\n").map(l => l.split(",").map(Number));
assert.equal(rows.length, 102);
const scene = await createRenderScene(wasm);
const poses = v => [0, 7].map(i => ({ position: v.slice(i, i + 3), rotation: v.slice(i + 3, i + 7) }));
let modes = [], start, view, largest = 0, count = 0, texts = 0;
for (const [kind, ...r] of rows) {
    if (kind === 1) {
        if (view) [view, modes] = [undefined, []];
        modes.push({ frequency: r[2], real: r.slice(4, 16), imaginary: r.slice(16), ...r[1] && { damping: r[3] } });
    } else if (kind === 2) {
        start = poses(r.slice(2));
    } else if (kind === 3) {
        view ??= scene.modes(modes);
        const [, mode, amplitude, speed, fixed, time, shown, ...expected] = r;
        assert.equal(view.show({ mode, amplitude, speed, fixedFrequency: fixed === 1 }), shown);
        view.poses(start, time).forEach((p, i) => {
            const e = poses(expected)[i], scale = Math.max(1, Math.hypot(...p.position));
            const sign = p.rotation.reduce((sum, x, k) => sum + x * e.rotation[k], 0) < 0 ? -1 : 1;
            largest = Math.max(largest, Math.hypot(...p.position.map((x, k) => x - e.position[k])) / scale,
                Math.hypot(...p.rotation.map((x, k) => sign * x - e.rotation[k])));
            count++;
        });
    } else {
        const { mode, amplitude, speed } = view.panel({ compiledQuirks: true });
        assert.equal([mode, amplitude, speed, ""].join("\0"), String.fromCharCode(...r));
        texts++;
    }
}
assert.deepEqual([count, texts], [84, 42]);
assert.ok(largest < 1e-14, `${largest}`);
{
    const shape = { real: [1, 1, 1, 1, 1, 1], frequency: 12.3456 };
    const panel = scene.modes([shape, shape].map(s => ({ ...s, damping: 0.0001234 })));
    panel.show({ mode: 2, amplitude: 0.25 });
    assert.deepEqual(panel.panel(), { mode: "n = 2\nf = 12.3\nz = 0.00012", amplitude: "0.25", speed: "1" });
    assert.equal(panel.panel({ compiledQuirks: true }).mode, "n = 2\nf = 12.3");
}
const mode = damping => ({ real: [1, 1, 1, 1, 1, 1], frequency: 1, damping });
assert.throws(() => scene.modes([mode(NaN)]), RangeError);
assert.throws(() => scene.modes([mode(0.1), mode()]), RangeError);
for (const bad of [0.5, NaN, 2 ** 31]) assert.throws(() => scene.modes([mode()]).show({ mode: bad }), RangeError);
console.log(`irrlicht modes: ${count} poses, ${texts} panels, ${largest.toExponential(1)}`);

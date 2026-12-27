// createTdpfWaveView through Wasm against tdpf-view.csv (src/tests/rust/tdpf-view.sh), the replay of tdpf_view.rs.
// Run from the repository root after building the release Wasm module.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createTdpfWaveView, fluidViewSettings, palettes } from "../web/chrono.mjs";
import { createRenderScene } from "../web/render.mjs";

const module = await WebAssembly.compile(await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("./tdpf-view.csv", import.meta.url), "utf8")).trim().split("\n").map(l => l.split(",").map(Number));
const components = rows.filter(r => r[0] === 10).map(([, omega, k, direction, amplitude, phase]) => ({ omega, k, direction, amplitude, phase }));
const modes = ["none", "height", "velocity", "velocityX", "velocityY", "velocityZ"];
const bounds = { positions: 1e-6, normals: 1.2e-7, colors: 2e-7 };
const errors = { positions: 0, normals: 0, colors: 0 };
let corners = 0;
for (let id = 0; id < 7; id++) {
    const own = rows.filter(r => r[0] === id), of = code => own.filter(r => r[1] === code).map(r => r.slice(2));
    const [s] = of(0);
    const view = await createTdpfWaveView(module, { components, center: s.slice(0, 2), size: s.slice(2, 4), resolution: s[4], wireframe: s[5] === 1,
        color: { by: modes[s[6]], range: s.slice(7, 9) }, colormap: palettes[s[9]], opacity: s[10], updateFrequency: s[12], compiledQuirks: true });
    assert.deepEqual([view.visible, view.colorBar], [false, null]);
    view.setVisible(true);
    const [bar] = of(4);
    assert.deepEqual(view.colorBar, { title: String.fromCharCode(...bar.slice(4)), range: bar.slice(0, 2), colormap: palettes[bar[2]] });
    const { uv } = view.geometry();
    for (const [k, u, v] of of(3)) assert.deepEqual([...uv.subarray(2 * k, 2 * k + 2)], [u, v]);
    let updates = 0;
    for (const [step, time, moved, drawn] of of(1)) {
        if (step >= 0) {
            view.setVisible(s[11] === 1 || step !== 2);
            assert.deepEqual([view.update(time), view.visible], [moved === 1, drawn === 1]);
            updates += moved;
        }
        const mesh = view.mesh();
        for (const r of of(2).filter(r => r[0] === step)) {
            const parts = { positions: [3, 2], normals: [3, 5], colors: [4, 8] };
            // The shader multiplies the alpha of the vertex and the opacity of the material.
            r[11] *= s[10];
            for (const [name, [n, at]] of Object.entries(parts)) {
                // The C++ has zero normals before its first update and in a wireframe.
                if (name === "normals" && (updates === 0 || s[5] === 1)) continue;
                for (let i = 0; i < n; i++) {
                    const e = Math.abs(mesh[name][n * r[1] + i] - r[at + i]);
                    errors[name] = Math.max(errors[name], e);
                    assert.ok(e <= bounds[name], `${name} ${e}`);
                }
            }
            corners++;
        }
    }
    assert.ok(updates >= 2);
}
assert.equal(corners, 936);

// Settings of a simulation file against Settings and PrintInfo of the C++.
const catalog = { "m.yaml": "chrono-version: 11.0\nmodel:\n  h5_file: a.h5\n", "s.yaml": "chrono-version: 11.0\n" };
const chars = r => String.fromCharCode(...r.slice(2)), kind = code => rows.filter(r => r[0] === code);
const [compiled, printed] = [kind(21), kind(22)];
for (const [i, yaml] of kind(23).map(chars).entries()) {
    const block = yaml && "visualization:\n" + yaml.replace(/^(?=.)/gm, "  ");
    const { options, text } = await fluidViewSettings(module, "tdpf", "x/sim.yaml",
        `chrono-version: 11.0\ntype: TDPF\nmodel: m.yaml\nsolver: s.yaml\n${block}`, catalog);
    const [, , map, low, high, frequency, mode] = compiled[i];
    assert.deepEqual(options, { color: { by: modes[mode], range: [low, high] }, colormap: palettes[map], updateFrequency: frequency });
    assert.equal(text, chars(printed[i]));
}
assert.equal(compiled.length, 5);

// The documented defaults: visible, 30 updates per second, the opacity of the caller.
const view = await createTdpfWaveView(module, { components, resolution: 12, opacity: .5, color: { by: "height", range: [-1, 1] } });
assert.deepEqual([view.visible, view.update(0.033), view.update(0.034), view.triangles], [true, false, true, 2 * 11 * 11]);
assert.ok(view.mesh().colors.every((v, i) => i % 4 !== 3 || v === .5));
assert.throws(() => view.update(NaN));
for (const bad of [{ resolution: 1 }, { resolution: 257 }, { size: [0, 1] }, { center: [1e300, 0] }, { opacity: 1.1 }, { updateFrequency: 0 }, { colormap: "None" },
    { color: { by: "speed" } }, { color: { by: "height", range: [1, 1] } }, { depth: -1 }, { components: [{ ...components[0], phase: NaN }] }]) {
    await assert.rejects(createTdpfWaveView(module, { components, ...bad }), JSON.stringify(bad));
}
// The finest grid.
const fine = await createTdpfWaveView(module, { components, resolution: 256, color: { by: "velocity", range: [0, 1] } });
assert.ok(fine.update(1));
const { positions, normals, colors } = fine.geometry();
assert.deepEqual([positions.length, normals.length, colors.length], [3, 3, 4].map(n => n * 3 * 2 * 255 * 255));
assert.ok(fine.memoryBytes() < 96 * 2 ** 20, `${fine.memoryBytes()}`);
// Both ways of drawing go into a scene.
const scene = await createRenderScene(module);
const material = scene.material({});
const surface = scene.mesh(view.geometry());
scene.object(surface, material, {});
assert.ok(view.update(1));
scene.updateMesh(surface, view.mesh());
const edges = view.lines(), wires = scene.lines(edges);
assert.equal(edges.length, 12 * (3 * 11 * 11 + 2 * 11));
const heights = new Set(Array.from(view.mesh().positions).filter((_, i) => i % 3 === 2));
assert.ok(edges.every((v, i) => i % 12 !== 2 && i % 12 !== 5 || heights.has(Math.fround(v))));
scene.updateLines(wires, edges);
// Waves over the limit of work: 256 x 256 vertices take 2048 components.
const list = n => Array.from({ length: n }, () => components[0]);
assert.ok(await createTdpfWaveView(module, { components: list(2048), resolution: 256 }));
await assert.rejects(createTdpfWaveView(module, { components: list(2049), resolution: 256 }));
// 256 x 256 x 65536 is 2^32, which a 32-bit product would wrap to 0.
await assert.rejects(createTdpfWaveView(module, { components: list(65536), resolution: 256 }));
await assert.rejects(createTdpfWaveView(module, { components: list(65537), resolution: 2 }));

console.log(`tdpf view: ${corners} corners, errors ${JSON.stringify(errors)}, ${(fine.memoryBytes() / 2 ** 20).toFixed(1)} MiB`);

// The defaults of ChVisualSystem::Settings through Wasm, against
// src/tests/rust/assets-visual-settings.sh, field by field and exact: the settings that
// describeMbsYaml gives for a file without a visualization section.
// node rust/tests/assets_visual_settings.mjs chrono_rs.wasm
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { describeMbsYaml } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const table = (await readFile(new URL("assets-visual-settings.txt", import.meta.url), "utf8")).trim().split("\n");
const text = `chrono-version: 11.0
contact_method: NSC
integrator:
    type: Euler_implicit_linearized
    time_step: 1e-3
solver:
    type: BARZILAI_BORWEIN
`;
const settings = async yaml => {
    const { rows } = await describeMbsYaml(module, "solver", "s.yaml", yaml);
    return Object.fromEntries([...rows].filter(([path]) => path.startsWith("visual."))
        .map(([path, value]) => [path.slice("visual.".length), value]));
};
const defaults = await settings(text);
let compared = 0;
for (const line of table) {
    const [name, ...expected] = line.split(" ");
    const vector = expected.length === 3;
    const ours = vector ? ["x", "y", "z"].map(k => defaults[`${name}.${k}`]) : [defaults[name]];
    const same = (a, b) => (Number.isNaN(Number(b)) ? a === b : a !== undefined && Number(a) === Number(b));
    assert.ok(ours.every((v, k) => same(v, expected[k])), `${name}: ${ours} against ${expected}`);
    compared += ours.length;
}
assert.equal(compared, Object.keys(defaults).length);
console.log(`assets_visual_settings: ${compared} values; exact`);

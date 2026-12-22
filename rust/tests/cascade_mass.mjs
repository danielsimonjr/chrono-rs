// ChCascadeDoc::GetVolumeProperties from cascade-mass.sh through Wasm; the
// bound is the one of cascade_mass.rs (OCCT's own spread between its default
// and adaptive integrations, twice, plus 1e-7 of the scale).
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { parseStep } from "../web/chrono.mjs";

const wasm = await WebAssembly.compile(await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const files = await Promise.all(["assembly.stp", "IRB7600_23_500_m2000_rev1_01_decorated.stp"]
    .map(f => readFile(new URL("../../data/cascade/" + f, import.meta.url), "utf8")));
const rows = (await readFile(new URL("cascade-mass.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 43);
const SPREAD = 2, FLOOR = 1e-7, DENSITY = 1000;
const bound = (spread, scale) => SPREAD * spread + FLOOR * scale;
const pairs = [[0, 0], [1, 1], [2, 2], [0, 1], [0, 2], [1, 2]];
for (const [file, text] of files.entries()) {
    const shapes = await parseStep(wasm, text, { density: DENSITY });
    const mine = rows.filter(r => r[0] === file);
    assert.equal(mine.length, shapes.length);
    for (const [i, s] of shapes.entries()) {
        const r = mine[i];
        assert.ok(Math.abs(s.volume - r[13]) <= bound(Math.abs(r[2] - r[13]), r[13]), s.path);
        s.center.forEach((c, k) => assert.ok(Math.abs(c - r[14 + k]) <= bound(Math.abs(r[4 + k] - r[14 + k]), 1), s.path));
        const scale = Math.max(...r.slice(17, 23).map(Math.abs));
        const spread = Math.max(...pairs.map((_, k) => Math.abs(r[7 + k] - r[17 + k])));
        pairs.forEach(([a, b], k) => assert.ok(Math.abs(s.inertia[a][b] - r[17 + k]) <= bound(spread, scale), s.path));
    }
}
// A cavity shell that is not a closed shell, and a void list that is empty.
await assert.rejects(parseStep(wasm, files[1].replace("#1036 = BREP_WITH_VOIDS( 'IRB7600_23_500_m2000_rev1_01-2', #1932, ( #1933 ) );",
    "#1036 = BREP_WITH_VOIDS( 'IRB7600_23_500_m2000_rev1_01-2', #1932, ( ) );")));
console.log("cascade mass ok:", rows.length, "rows");

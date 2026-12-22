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
let robotSeconds = 0;
for (const [file, text] of files.entries()) {
    const begin = performance.now();
    const shapes = await parseStep(wasm, text, { density: DENSITY });
    robotSeconds = (performance.now() - begin) / 1000;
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
// A vertex between two B-spline edges moved 5e-5 m off both curves:
// beyond the 3e-5 m vertex tolerance (3.3 times the robot's largest offset).
await assert.rejects(parseStep(wasm, files[1].replace("#54890 = CARTESIAN_POINT( '', ( 1.12345795380144,",
    "#54890 = CARTESIAN_POINT( '', ( 1.12350795380144,")));
// A cavity shell that is not a closed shell, and a void list that is empty.
await assert.rejects(parseStep(wasm, files[1].replace("#1036 = BREP_WITH_VOIDS( 'IRB7600_23_500_m2000_rev1_01-2', #1932, ( #1933 ) );",
    "#1036 = BREP_WITH_VOIDS( 'IRB7600_23_500_m2000_rev1_01-2', #1932, ( ) );")));
// The robot with 50 more solids on the shell of IRB…-6: the shell is
// measured once and reused, so the import takes about the robot's time,
// IRB…-6 holds 51 times its volume, and Wasm memory stays below 96 MiB.
{
    const ids = Array.from({ length: 50 }, (_, i) => `#${3000001 + i}`);
    const shared = files[1].replace("( #1024 ), #94 );", `( #1024, ${ids.join(", ")} ), #94 );`);
    const stop = shared.lastIndexOf("ENDSEC;");
    const text = shared.slice(0, stop) + ids.map(id => `${id} = MANIFOLD_SOLID_BREP( 'x', #1920 );\n`).join("") + shared.slice(stop);
    let memory;
    const instantiate = WebAssembly.instantiate;
    WebAssembly.instantiate = async (...args) => {
        const result = await instantiate(...args);
        memory = (result.exports ?? result.instance.exports).memory;
        return result;
    };
    const begin = performance.now();
    const before = await parseStep(wasm, files[1]);
    const after = await parseStep(wasm, text);
    const seconds = (performance.now() - begin) / 1000;
    WebAssembly.instantiate = instantiate;
    assert.ok(memory.buffer.byteLength <= 96 << 20, `${memory.buffer.byteLength >> 20} MiB`);
    const six = before.findIndex(s => s.path.endsWith("-6"));
    assert.ok(six > 0);
    {
        const ratio = after[six].volume / before[six].volume;
        assert.ok(Math.abs(ratio - 51) < 1e-9, String(ratio));
    }
    // Two imports, the second with the cache: well under four robot times.
    assert.ok(seconds < 4 * robotSeconds, `${seconds} s against ${robotSeconds} s`);
    console.log(`shared shell measured once: ${seconds.toFixed(1)} s for both imports, ${memory.buffer.byteLength >> 20} MiB`);
}
console.log("cascade mass ok:", rows.length, "rows");

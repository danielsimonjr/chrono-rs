import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createIntegral } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(process.argv[2]));
const data = await readFile(new URL("core-integral.csv", import.meta.url), "utf8");
const rows = data.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 84);
for (let i = 0; i < rows.length; i += 21) {
    const [start, end, samples, offset, y, slope] = rows[i];
    const f = await createIntegral(source, x => y + slope * x, { start, end, samples, offset });
    for (const row of rows.slice(i, i + 21)) {
        assert.deepEqual(f.sample(row[6]), row.slice(7));
        assert.equal(f.value(row[6]), row[7]);
    }
}
let calls = 0;
const g = await createIntegral(source, x => { calls++; return x * x; }, { samples: 3, offset: 2 });
assert.equal(calls, 4);
assert.equal(g.value(0.25), 2.03125);
assert.equal(g.value(1), 2.375);
assert.throws(() => g.sample(NaN), RangeError);
for (const options of [{samples: 1}, {samples: 1.5}, {samples: 2 ** 32 + 2}, {end: 0}, {start: 2}, {offset: NaN}]) {
    await assert.rejects(createIntegral(source, x => x, options), RangeError);
}
await assert.rejects(createIntegral(source, () => Infinity), RangeError);

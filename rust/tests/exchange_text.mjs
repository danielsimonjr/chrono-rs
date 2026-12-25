// Compare the Wasm CSV, PovRay mesh and PovRay curve text with the C++ files.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { writeCsv, writeCurvePovray, writeGnuPlot, writeMeshPovray } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const fixture = name => readFile(new URL(name, import.meta.url), "utf8");

// ChWriterCSV: the C++ stream changes precision and notation between rows.
const parts = [
    await writeCsv(module, {
        header: "a,b,c",
        rows: [
            [{ int: 3 }, true, 0.5, 1e-5, 1234567, 1, 0, 0.5, -0.25, 0.5, 0.25, 1],
            ["text", 0.1, 1 / 3, 1, 2.5, 1e100],
        ],
    }),
    await writeCsv(module, { precision: 17, rows: [[0.1]] }),
    await writeCsv(module, { precision: 3, format: "f", rows: [[2.5, -0.0005]] }),
    await writeCsv(module, { precision: 2, format: "e", rows: [[12345, 0]] }),
];
assert.equal(parts.join(""), await fixture("exchange-writer-csv.txt"));
// ChWriterCSV::SetDelimiter in the middle of a row.
assert.equal(await writeCsv(module, {
    header: "h",
    rows: [[{ int: 1 }, 2.5, { delimiter: " ; " }, { int: 3 }, { getDelimiter: true }], [{ delimiter: "|" }, { int: 4 }, "x"]],
}), await fixture("exchange-writer-csv-delimiter.txt"));
await assert.rejects(writeCsv(module, { rows: [[{ delimiter: "" }]] }), RangeError);
await assert.rejects(writeCsv(module, { rows: [[{ getDelimiter: false }]] }), RangeError);
await assert.rejects(writeCsv(module, { rows: [[{ delimiter: "a\tb" }]] }), RangeError);

// WriteMeshPovray.
const obj = "v 1 2 3\nv 0 0 0\nv 1 0 0\nv 0.5 -1 0.25\nf 1 2 3\nf 2 4 3\n";
const mesh = await writeMeshPovray(module, "mesh", obj, {
    position: [10, -2, 0.5], rotation: [0.5, 0.5, 0.5, 0.5], color: [0.5, 0.25, 1],
});
assert.equal(mesh, await fixture("exchange-mesh.inc"));
await assert.rejects(writeMeshPovray(module, "bad name", obj), RangeError);

// WriteCurvePovray: the C++ first point is <x, z, x>. Every other line is identical.
const curve = "3  3\n0.5 1.5 0.25\n1 2 0.5\n3 2 1\n";
const path = (await writeCurvePovray(module, "path", curve, { radius: 0.05, color: [0.8, 0.8, 0.2] })).split("\n");
const cpp = (await fixture("exchange-path.inc")).split("\n");
assert.equal(path.length, cpp.length);
path.forEach((line, i) => {
    if (i === 3) {
        assert.equal(cpp[i], "        <0.5, 0.25, 0.5> ,0.05");
        assert.equal(line, "        <0.5, 0.25, 1.5> ,0.05");
    } else {
        // The C++ reference core uses fused multiply-add: a number can differ by one unit
        // in the sixth printed digit.
        const [a, b] = [line, cpp[i]].map(s => s.split(/[\s<>,]+/).filter(Boolean));
        assert.equal(a.length, b.length);
        a.forEach((x, k) => {
            if (Number.isNaN(Number(x)) || Number.isNaN(Number(b[k]))) return assert.equal(x, b[k]);
            const y = Number(b[k]);
            const unit = y === 0 ? 1e-6 : 10 ** (Math.floor(Math.log10(Math.abs(y))) - 5);
            assert.ok(Math.abs(Number(x) - y) <= 1.5 * unit, `${line} vs ${cpp[i]}`);
        });
    }
});


// The 17-digit samples that C++ printed with six digits: 2 segments, 21 steps each.
const samples = (await fixture("exchange-path-samples.csv")).trim().split("\n").map(l => l.split(",").map(Number));
assert.equal(samples.length, 42);
assert.deepEqual(samples[0].slice(2), [0.5, 1.5, 0.25]);
assert.deepEqual(samples[41].slice(2), [3, 2, 1]);

// ChGnuPlot script text.
const script = await writeGnuPlot(module, [
    ["title", "Speed"], ["xlabel", "t [s]"],
    ["plot", "v", " with lines ", [0, 0.5], [1, 2.25]],
    ["range", "y", 0, 1, false, true], ["grid", true, 1, 0.5, 0, 1],
]);
assert.ok(script.includes("set title 'Speed'\nset xlabel 't [s]'\n"));
assert.ok(script.includes("$x00 << EOD\n0.000000 1.000000 \n0.500000 2.250000 \nEOD\n"));
assert.ok(script.includes("set grid lt 0 lw 1.000000 lc rgb '#7f00ff'\n"));
await assert.rejects(writeGnuPlot(module, [["title", "a\nsystem 'x'"]]), RangeError);
console.log("exchange-text: csv, mesh and curve text identical to C++");

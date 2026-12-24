// Every ChGnuPlot command against the compiled class (gnuplot-script.sh), through Wasm.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { runGnuPlot, writeGnuPlot } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const expected = (await readFile(new URL("gnuplot-script.csv", import.meta.url), "utf8"))
    .trimEnd().split("\n").map((row, i) => {
        const [number, hex] = row.split(",");
        assert.equal(Number(number), i);
        return Buffer.from(hex, "hex").toString("utf8");
    });
assert.equal(expected.length, 232);

// Plot(ChFunction, der_order, xmin, xmax, dx) of ChFunctionPoly 1 - 2x + x²/2:
// floor((xmax - xmin) / dx) samples, x accumulated by repeated addition.
const poly = [x => 1 - 2 * x + 0.5 * x * x, x => -2 + x, () => 1];
function sampled(der, min, max, dx, title) {
    const xs = [], ys = [];
    for (let i = 0, x = min; i < Math.floor((max - min) / dx); i++, x += dx) {
        xs.push(x);
        ys.push(poly[der]?.(x) ?? 0);
    }
    return ["plot", title, " with lines ", xs, ys];
}
const program = quirks => [
    ["compiled_quirks", quirks],
    ["command", "set samples 50"], ["command", "set key left"], ["command", "set border 3"],
    ["color_sequence", 0], ["color_sequence", 1],
    ["title", "All commands"], ["xlabel", "t [s]"], ["ylabel", "y [m]"], ["y2label", "v [m/s]"], ["zlabel", "z"],
    ["legend", "bottom right box opaque"], ["hide_legend"],
    ["grid", false, 2.5, 0.25, 1, 0], ["grid", true, 1, 0, 0, 0],
    ["range", "x", -1.5, 2.25, false, false], ["range", "y", -0, 1e20, true, false],
    ["range", "y2", 0.125, -3, false, true], ["range", "z", 0, 0, true, true],
    ["aspect", -1], ["aspect", 0.6180339887], ["square", true], ["square", false], ["equal"],
    ["window_title", "Window"], ["canvas", 800, 600],
    ["plot", "vector", " with points ", [-0, 1e-7, 123456.7890125], [-2.5e-7, 5e-7, -1]],
    ["plot_file", "data.dat", 1, 3, "file", " with points "],
    ["plot", "", " with lines ", [1, 2], [3, 4]],
    ["replot"], ["output_window", 1, false],
    ["plot", "matrix", " with lines ", [3, 6], [1, 4]],
    ["output_window", 2, true],
    ["plot", "table", " with linespoints ", [-1, 0.5, 3], [0.25, 2, -4]],
    ["png", "a.png", 640, 480],
    sampled(0, 0, 1, 0.1, "poly"), sampled(1, -0.5, 0.25, 0.25, "der1"), sampled(2, 0, 0.3, 0.1, "der2"),
    sampled(5, 0, 0.2, 0.1, "der5"), sampled(0, 1, 1, 0.5, "empty"),
    ["pdf", "b.pdf"], ["eps", "c.eps", 5, 2.5, false], ["eps", "d.eps", 4, 3, true],
    ["custom", "e.svg", "set terminal svg size 350,262"], ["png", "f.png", 400, 300],
    ["subplot", 2, 2, 0], ["plot", "s0", " with lines ", [0], [0]],
    ["subplot", 2, 2, 1], ["plot", "s1", " with lines ", [1], [1]], ["plot", "s1b", " with lines ", [1], [2]],
    ["subplot", 2, 2, 2], ["plot", "s2", " with lines ", [2], [2]],
    ["subplot", 2, 2, 3], ["plot", "s3", " with lines ", [3], [3]],
    ["end_subplot"], ["end_subplot"], ["color_sequence", 2], ["color_sequence", 3],
    // Plot 11 of subplot 1 and plot 1 of subplot 11: both $x111 in C++.
    ["subplot", 4, 3, 0], ["subplot", 4, 3, 1],
    ...Array.from({ length: 12 }, (_, k) => ["plot", `p${k}`, " with lines ", [k], [1]]),
    ...Array.from({ length: 10 }, (_, k) => ["subplot", 4, 3, k + 2]),
    ["plot", "q0", " with lines ", [0], [9]], ["plot", "q1", " with lines ", [1], [9]], ["end_subplot"],
];
const quirks = (await writeGnuPlot(module, program(true))).split("\n");
assert.equal(quirks.length, expected.length);
quirks.forEach((line, i) => assert.equal(line, expected[i], `line ${i}`));
const fixed = (await writeGnuPlot(module, program(false))).split("\n");
// The default sets the seventh Matlab linetype and names the two-digit data
// blocks with an underscore, so the names of subplots 1 and 11 differ.
const seventh = [...expected];
seventh[seventh.indexOf("set linetype 6 lc rgb '#a2142f'")] = "set linetype 7 lc rgb '#a2142f'";
// Subplot 1 ends with the plot line of p11; subplot 11 follows it.
const start = seventh.indexOf("set multiplot layout 4,3");
const split = seventh.findIndex(l => l.includes("title 'p11'"));
for (let i = start; i < seventh.length; i++) {
    const names = i <= split ? [["$x110", "$x1_10"], ["$x111", "$x1_11"]] : [["$x110", "$x11_0"], ["$x111", "$x11_1"]];
    for (const [from, to] of names) seventh[i] = seventh[i].replace(from, to);
}
assert.deepEqual(fixed, seventh);
// Rejections: a control character, an unknown axis, a subplot behind the current one.
for (const bad of [[["xlabel", "a\nb"]], [["range", "w", 0, 1, false, false]], [["png", "a\rb", 1, 1]],
    [["subplot", 1, 2, 1], ["subplot", 1, 2, 0]], [["compiled_quirks", 2]], [["plot_file", "`x`.dat", 1, 2, "t", ""]]]) {
    await assert.rejects(writeGnuPlot(module, bad), RangeError);
}
// A quote stays inside its gnuplot string: doubled in '...', escaped in "...".
const quoted = await writeGnuPlot(module, [["title", "a' ; system('x') ; '"], ["plot_file", 'd" ; system("y")', 1, 2, "t\\", ""]]);
assert.ok(quoted.includes("set title 'a'' ; system(''x'') ; '''\n"));
assert.ok(quoted.includes(' "d\\" ; system(\\"y\\")" using 1:2  title "t\\\\" '));

// The destructor run of ChGnuPlot (gnuplot-run.sh): file, gnuplot arguments and script.
const runs = [];
for (const row of (await readFile(new URL("gnuplot-run.csv", import.meta.url), "utf8")).trimEnd().split("\n")) {
    const [scene, part, number, hex] = row.split(",");
    (runs[scene] ??= [[], [], []])[part][Number(number)] = Buffer.from(hex, "hex").toString("utf8");
}
const argumentsOf = command => command.replace(/^gnuplot "([^"]*)"(.*) &$/, "$1$2");
const scenes = [
    [["title", "first"], ["plot", "a", " with lines", [0, 1.5], [2, -3.25]], ["flush"], ["command", "set grid"],
        ["plot", "b", " with lines ", [4], [5]]],
    [["file", "run plot.gpl"], ["persist", false], ["png", "out.png", 320, 200], ["plot", "c", " with lines ", [1, 2], [3, 4]]],
    [["persist", false], ["persist", true]],
];
for (const [i, ops] of scenes.entries()) {
    const run = await runGnuPlot(module, ops);
    const [file, args, script] = runs[i].map(lines => lines.join("\n"));
    assert.equal(run.file, file);
    assert.equal(argumentsOf(run.command), args);
    assert.equal(run.script, script);
    assert.equal(run.windowsCommand, "start /b " + run.command.slice(0, -2));
    assert.equal(await writeGnuPlot(module, ops), script);
}
for (const bad of [[["persist", 2]], [["legend", "left"], ["file", "x.gpl"]], [["file", 'a"b']],
    [["file", "$(touch x).gpl"]], [["file", "`touch x`.gpl"]]]) {
    await assert.rejects(() => runGnuPlot(module, bad));
}
console.log(`gnuplot script: ${expected.length} lines identical to C++`);

// Keep the migration summary and its reference links in sync with the inventory.
// Run with --write to regenerate the summary after editing PARITY.md.
import assert from "node:assert/strict";
import { existsSync, readFileSync, readdirSync, writeFileSync } from "node:fs";

const root = new URL("../", import.meta.url);
const file = path => new URL(path, root);
const read = path => readFileSync(file(path), "utf8");
const report = read("rust/PARITY.md");
const full = existsSync(file("src/chrono"));
const section = (start, end) => {
    const i = report.indexOf(start), j = report.indexOf(end, i + start.length);
    assert.ok(i >= 0 && j > i, `Missing section between ${start} and ${end}`);
    return report.slice(i, j);
};
const areas = new Set();
const totals = ["P0", "P1", "P2", "All"].map(priority =>
    ({ priority, partial: 0, missing: 0, complete: 0 }));
let external = 0;
for (const row of section("## Core library", "## Maintaining the inventory").split("\n")) {
    if (!row.startsWith("| ") || row.startsWith("| ---") || row.startsWith("| C++ area")) continue;
    const [, area, status] = row.split("|").map(x => x.trim());
    assert.ok(area && !areas.has(area), `Duplicate or blank area in ${row}`);
    areas.add(area);
    if (status === "External") {
        external++;
        continue;
    }
    const match = /^(Partial|Missing|Complete) (P[012])$/.exec(status);
    assert.ok(match, `Unknown status in ${row}`);
    for (const group of totals) {
        if (group.priority === "All" || group.priority === match[2]) group[match[1].toLowerCase()]++;
    }
}
assert.ok(areas.size > 0);
if (full) {
    const covered = new Set([...areas].flatMap(area => area.split(", ").map(s => s.split(/[ /]/)[0])));
    for (const dir of ["src", "src/chrono"]) {
        for (const entry of readdirSync(file(dir), { withFileTypes: true })) {
            if (!entry.isDirectory() || (dir === "src" && !entry.name.startsWith("chrono_"))) continue;
            assert.ok(covered.has(entry.name), `Missing area for ${dir}/${entry.name}`);
        }
    }
}

const milestones = section("### Reference replays", "## P0 verification");
const fixtures = new Set();
for (const line of milestones.split("\n").filter(line => line.startsWith("| ["))) {
    const [, name, rows, columns] = /\[([a-z0-9-]+)\]\(tests\/\1\.csv\) \| (\d+) × (\d+) \|/.exec(line) ?? [];
    assert.ok(name && !fixtures.has(name), `Malformed or duplicate fixture entry in ${line}`);
    fixtures.add(name);
    const csv = read(`rust/tests/${name}.csv`).trimEnd().split("\n");
    assert.equal(csv.length, Number(rows), `Row count for ${name}`);
    for (const row of csv) {
        const fields = row.split(",");
        assert.equal(fields.length, Number(columns), `Column count for ${name}`);
        assert.ok(fields.every(x => x.trim() && Number.isFinite(Number(x))), `Invalid data in ${name}`);
    }
    if (full) assert.ok(existsSync(file(`src/tests/rust/${name}.sh`)), `Missing generator for ${name}`);
    for (const ext of ["rs", "mjs"]) {
        const test = `tests/${name.replaceAll("-", "_")}.${ext}`;
        assert.ok(line.includes(`(${test})`) && read(`rust/${test}`).includes(`${name}.csv`),
            `Missing replay link or CSV reference in ${test}`);
    }
}
assert.ok(fixtures.size > 0);
const summary = [
    "<!-- inventory:start -->",
    "| Priority | Partial | Missing | Complete |",
    "| --- | ---: | ---: | ---: |",
    ...totals.map(t => `| ${t.priority} | ${t.partial} | ${t.missing} | ${t.complete} |`),
    "",
    `The inventory has ${areas.size} rows, including ${external} external dependency group${external === 1 ? "" : "s"} outside these totals.`,
    "",
].join("\n");
const current = section("<!-- inventory:start -->", "<!-- inventory:end -->");
if (process.argv[2] === "--write") writeFileSync(file("rust/PARITY.md"), report.replace(current, summary));
else assert.equal(current, summary, "Refresh the inventory with node rust/check-parity.mjs --write");
console.log(`Checked ${areas.size} inventory rows and ${fixtures.size} paired reference fixtures.`);

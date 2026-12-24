// node rust/npm/assemble.mjs OUT
// Called by `sh rust/package.sh --runtime`: turns the runtime folder into the npm package @danielsimonjr/chronojs.
// The version comes from the [package] table of rust/Cargo.toml and from nowhere else.
import { execFileSync } from "node:child_process";
import { copyFileSync, readFileSync, writeFileSync } from "node:fs";
import { fileURLToPath } from "node:url";
import { join } from "node:path";
import { ENTRIES, declarations } from "./types.mjs";

const out = process.argv[2];
if (!out || process.argv.length > 3) {
    console.error("Usage: node rust/npm/assemble.mjs OUTPUT_DIRECTORY");
    process.exit(2);
}
const here = new URL(".", import.meta.url);
const cargo = readFileSync(new URL("../Cargo.toml", here), "utf8");
const version = cargo.split(/^\[/m).find(t => t.startsWith("package]"))?.match(/^version = "([^"]+)"$/m)?.[1];
if (!version) throw new Error("rust/Cargo.toml has no [package] version");

const template = JSON.parse(readFileSync(new URL("package.template.json", here), "utf8"));
if ("version" in template) throw new Error("package.template.json must not hold a version");
const { name, ...rest } = template;
writeFileSync(join(out, "package.json"), JSON.stringify({ name, version, ...rest }, null, 2) + "\n");
for (const file of ["index.mjs", "load.mjs"]) copyFileSync(new URL(file, here), join(out, file));
for (const [, entryFile, moduleFile] of ENTRIES) writeFileSync(join(out, entryFile), await declarations(entryFile, moduleFile));
copyFileSync(new URL("load.d.ts", here), join(out, "load.d.ts"));

// The README states the totals of the audits at the time of packing, as node rust/check-parity.mjs prints them.
let report;
try {
    report = execFileSync(process.execPath, [fileURLToPath(new URL("../check-parity.mjs", here))],
        { encoding: "utf8", cwd: fileURLToPath(new URL("../../", here)) });
} catch (error) {
    report = String(error.stdout ?? "");
}
const totals = /Audit entries: (\d+) open, (\d+) not applicable, (\d+) closed \(([\d.]+)% of the applicable closed\)/.exec(report);
if (!totals) throw new Error("node rust/check-parity.mjs printed no audit totals");
const [, open, na, closed, percent] = totals;
const readme = readFileSync(new URL("README.md", here), "utf8").replaceAll("{{OPEN}}", open).replaceAll("{{NA}}", na)
    .replaceAll("{{CLOSED}}", closed).replaceAll("{{PERCENT}}", `${percent}%`);
writeFileSync(join(out, "README.md"), readme);
copyFileSync(new URL("CHANGELOG.md", here), join(out, "CHANGELOG.md"));

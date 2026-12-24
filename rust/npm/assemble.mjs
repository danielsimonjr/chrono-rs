// node rust/npm/assemble.mjs OUT
// Called by `sh rust/package.sh --runtime`: turns the runtime folder into the npm package @danielsimonjr/chronojs.
// The version comes from the [package] table of rust/Cargo.toml and from nowhere else.
import { copyFileSync, readFileSync, writeFileSync } from "node:fs";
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

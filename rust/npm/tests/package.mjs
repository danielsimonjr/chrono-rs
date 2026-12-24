// node rust/npm/tests/package.mjs RUNTIME_DIR
// Checks the package.json that `sh rust/package.sh --runtime` writes into the runtime folder.
import assert from "node:assert/strict";
import { existsSync, readFileSync } from "node:fs";
import { join } from "node:path";

const dir = process.argv[2];
assert.ok(dir, "Usage: node rust/npm/tests/package.mjs RUNTIME_DIR");
const cargo = readFileSync(new URL("../../Cargo.toml", import.meta.url), "utf8");
// The version of the [package] table of the crate is the only source of the package version.
const crateVersion = cargo.split(/^\[/m).find(t => t.startsWith("package]"))?.match(/^version = "([^"]+)"$/m)?.[1];
assert.ok(crateVersion, "rust/Cargo.toml has no [package] version");

const manifestPath = join(dir, "package.json");
assert.ok(existsSync(manifestPath), `${manifestPath} is missing: run sh rust/package.sh --runtime`);
const pkg = JSON.parse(readFileSync(manifestPath, "utf8"));
assert.equal(pkg.version, crateVersion, "package.json and rust/Cargo.toml name different versions");
assert.equal(pkg.name, "@danielsimonjr/chronojs");
assert.equal(pkg.type, "module");
assert.equal(pkg.license, "Apache-2.0 AND BSD-3-Clause AND MIT AND MPL-2.0 AND Zlib");
assert.deepEqual(pkg.publishConfig, { access: "public" });
assert.equal(pkg.repository?.type, "git");
assert.equal(pkg.repository?.url, "git+https://github.com/danielsimonjr/chrono-rs.git");
assert.equal(pkg.repository?.directory, "rust/npm");
assert.equal(pkg.engines?.node, ">=20");
assert.equal(pkg.sideEffects, false);
assert.equal(pkg.main, undefined, "exports is the only entry map");

// The public entry points; every other file of the folder is internal.
const entries = {
    ".": ["index.d.ts", "index.mjs"],
    "./net": ["chrono-net.d.ts", "chrono-net.mjs"],
    "./render": ["render.d.ts", "render.mjs"],
    "./render-gpu": ["render-gpu.d.ts", "render-gpu.mjs"],
    "./controls": ["controls.d.ts", "controls.mjs"],
    "./ray-tracer": ["ray-tracer.d.ts", "ray-tracer.mjs"],
    "./sph-gpu": ["sph-gpu.d.ts", "sph-gpu.mjs"],
    "./scm-gpu": ["scm-gpu.d.ts", "scm-gpu.mjs"],
};
const expected = Object.fromEntries(Object.entries(entries)
    .map(([key, [types, code]]) => [key, { types: `./${types}`, default: `./${code}` }]));
expected["./chrono_rs.wasm"] = "./chrono_rs.wasm";
expected["./package.json"] = "./package.json";
assert.deepEqual(pkg.exports, expected);
assert.equal(pkg.types, "./index.d.ts");
for (const value of Object.values(pkg.exports)) {
    for (const file of typeof value === "string" ? [value] : Object.values(value)) {
        assert.ok(existsSync(join(dir, file)), `exports names ${file}, which the folder lacks`);
    }
}
assert.deepEqual(pkg.files, ["*.mjs", "*.d.ts", "chrono_rs.wasm", "LICENSE", "README.md", "CHANGELOG.md"]);
assert.equal(pkg.scripts, undefined, "the package runs no install scripts");
assert.equal(pkg.dependencies, undefined, "the package has no dependencies");
console.log(`package.json ${pkg.name}@${pkg.version} passed.`);

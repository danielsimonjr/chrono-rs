// node rust/npm/tests/readme.mjs RUNTIME_DIR, or node tests/readme.mjs @danielsimonjr/chronojs beside node_modules.
// The packed README states the audit totals of rust/check-parity.mjs, names the package an independent port, and
// its Node.js example runs against the package and prints the motion of an independent integration.
import assert from "node:assert/strict";
import { execFileSync } from "node:child_process";
import { existsSync, mkdtempSync, readFileSync, writeFileSync } from "node:fs";
import { tmpdir } from "node:os";
import { join } from "node:path";
import { fileURLToPath, pathToFileURL } from "node:url";
import { PACKAGE, packageDir } from "./common.mjs";

const arg = process.argv[2];
const dir = packageDir(arg);
const readme = readFileSync(join(dir, "README.md"), "utf8");
assert.ok(!readme.includes("{{"), "the README keeps a placeholder");
assert.match(readme, /It is not a release of Project Chrono/);
assert.match(readme, /rust\/PARITY\.md\]\(https:\/\/github\.com\/danielsimonjr\/chrono-rs\/blob\/main\/rust\/PARITY\.md\)/);
const stated = /list (\d+) closed entries and (\d+) open entries; (\d+) more have no meaning outside C\+\+\. The closed entries are ([\d.]+)% of the applicable ones\./.exec(readme);
assert.ok(stated, "the README states the audit totals");
const [closed, open, na] = stated.slice(1, 4).map(Number);
assert.ok(open > 0 && closed > 0 && Math.abs(100 * closed / (closed + open) - Number(stated[4])) < 0.051);
const changelog = readFileSync(join(dir, "CHANGELOG.md"), "utf8");
const version = JSON.parse(readFileSync(join(dir, "package.json"), "utf8")).version;
assert.ok(changelog.includes(`## ${version}`), `CHANGELOG.md has no section for ${version}`);
// 0.x while audit rows are open.
if (open > 0) assert.match(version, /^0\./, "the version stays at 0.x while audit entries are open");

// In the source tree the totals are those of the checker now.
const checker = new URL("../../check-parity.mjs", import.meta.url);
if (existsSync(checker) && arg !== PACKAGE) {
    let report;
    try {
        report = execFileSync(process.execPath, [fileURLToPath(checker)], { encoding: "utf8", cwd: fileURLToPath(new URL("../../../", import.meta.url)) });
    } catch (error) {
        report = String(error.stdout);
    }
    const now = /Audit entries: (\d+) open, (\d+) not applicable, (\d+) closed/.exec(report);
    assert.deepEqual([open, na, closed], now.slice(1).map(Number), "the README totals differ from check-parity.mjs");
}

// Run the Node.js example as written; only a folder argument replaces the package name by the folder.
const section = readme.split(/^## First simulation in Node\.js *$/m)[1]?.split(/^## /m, 1)[0];
let code = section?.match(/^```js *\n([\s\S]*?)^``` *$/m)?.[1];
assert.ok(code?.includes(`from "${PACKAGE}"`), "the Node.js example imports the package by name");
let file;
if (arg === PACKAGE) {
    file = join(process.cwd(), "readme-node-example.mjs");
} else {
    code = code.replaceAll(`"${PACKAGE}"`, JSON.stringify(pathToFileURL(join(dir, "index.mjs")).href));
    file = join(mkdtempSync(join(tmpdir(), "chronojs-readme-")), "example.mjs");
}
writeFileSync(file, code);
const output = execFileSync(process.execPath, [file], { encoding: "utf8" });
const numbers = output.match(/-?\d+(?:\.\d+)?(?:e[-+]?\d+)?/g).map(Number);
assert.equal(numbers.length, 4, output);
let y = -1, v = 0;
for (let i = 0; i < 1000; i++) {
    v += 0.001 * (-9.81 - 50 * (y + 1) - 2 * v);
    y += 0.001 * v;
}
assert.ok(Math.abs(numbers[0] - 1) < 1e-12);
assert.deepEqual([numbers[1], numbers[3]], [0, 0]);
assert.ok(Math.abs(numbers[2] - y) < 1e-12, `${numbers[2]} against ${y}`);
console.log(`README of ${PACKAGE}@${version} passed (${open} open audit entries).`);

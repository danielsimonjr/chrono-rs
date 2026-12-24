// node rust/npm/tests/types.mjs RUNTIME_DIR, or node tests/types.mjs @danielsimonjr/chronojs beside node_modules.
// Every export of every public entry point has a declaration in the .d.ts file of that entry, and every
// declaration names an export. The WebAssembly exports stay internal: no entry point exports a module instance.
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import { join } from "node:path";
import { importEntry, packageDir } from "./common.mjs";

const arg = process.argv[2];
const dir = packageDir(arg);
const pkg = JSON.parse(readFileSync(join(dir, "package.json"), "utf8"));

function declared(file, seen = new Set()) {
    if (seen.has(file)) return new Set();
    seen.add(file);
    const text = readFileSync(join(dir, file), "utf8");
    const names = new Set([...text.matchAll(/^export declare (?:async )?(?:function|const|class|let) ([A-Za-z_$][\w$]*)/gm)]
        .map(m => m[1]));
    for (const [, from] of text.matchAll(/^export \* from "\.\/([\w-]+)\.js";$/gm)) {
        for (const name of declared(`${from}.d.ts`, seen)) names.add(name);
    }
    return names;
}

let total = 0;
const typed = Object.entries(pkg.exports).filter(([, target]) => typeof target === "object");
assert.ok(typed.length >= 8, "every public JavaScript entry point names its types");
for (const [subpath, target] of typed) {
    assert.deepEqual(Object.keys(target), ["types", "default"], `${subpath}: types must come first`);
    const module = await importEntry(arg, subpath);
    const exported = new Set(Object.keys(module));
    const names = declared(target.types.slice(2));
    const missing = [...exported].filter(n => !names.has(n));
    const extra = [...names].filter(n => !exported.has(n));
    assert.deepEqual(missing, [], `${subpath}: exports without a declaration in ${target.types}`);
    assert.deepEqual(extra, [], `${subpath}: declarations of ${target.types} without an export`);
    for (const name of exported) {
        assert.ok(!(module[name] instanceof WebAssembly.Instance) && !(module[name] instanceof WebAssembly.Memory),
            `${subpath}: ${name} exposes the WebAssembly instance`);
    }
    total += exported.size;
}
console.log(`Declarations of ${total} public exports in ${typed.length} entry points passed.`);

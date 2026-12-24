// node rust/npm/tests/licenses.mjs RUNTIME_DIR, or node tests/licenses.mjs @danielsimonjr/chronojs beside node_modules.
// Every packed file has a known license source (rust/npm/licenses.tsv), the license expression of package.json is
// the union of those licenses, and LICENSE carries every notice. From the source tree it also checks that each
// third-party notice of rust/src belongs to a source of the table, so a new notice cannot ship unlisted.
import assert from "node:assert/strict";
import { existsSync, readdirSync, readFileSync, statSync } from "node:fs";
import { join, relative } from "node:path";
import { packageDir } from "./common.mjs";

const dir = packageDir(process.argv[2]);
const pkg = JSON.parse(readFileSync(join(dir, "package.json"), "utf8"));

// The table travels with the tests: tarball.sh copies it beside them.
const tableUrl = [new URL("../licenses.tsv", import.meta.url), new URL("licenses.tsv", import.meta.url)].find(existsSync);
assert.ok(tableUrl, "licenses.tsv not found");
const rows = readFileSync(tableUrl, "utf8").split("\n").filter(l => l && !l.startsWith("#")).slice(1)
    .map(l => l.split("\t")).map(([pattern, sources, licenses]) => ({ pattern, sources, licenses }));
assert.ok(rows.every(r => r.pattern && r.sources && r.licenses), "every row has three columns");
const match = (pattern, name) => new RegExp(`^${pattern.replace(/[.+?^${}()|[\]\\]/g, "\\$&").replaceAll("*", "[^/]*")}$`).test(name);

function walk(base) {
    return readdirSync(base).flatMap(name => {
        const path = join(base, name);
        return statSync(path).isDirectory() ? walk(path) : [relative(dir, path).replaceAll("\\", "/")];
    });
}
const files = process.argv[3] ? JSON.parse(readFileSync(process.argv[3], "utf8")) : walk(dir);
assert.ok(files.includes("chrono_rs.wasm") && files.includes("LICENSE"));
const ids = new Set();
for (const file of files) {
    // The first pattern that matches decides, as the table is ordered from specific to general.
    const first = rows.find(r => match(r.pattern, file));
    assert.ok(first, `${file} has no license source in rust/npm/licenses.tsv`);
    for (const row of rows.filter(r => r.pattern === first.pattern)) {
        for (const id of row.licenses.split(" AND ")) ids.add(id.trim());
    }
}
const expression = new Set(pkg.license.split(" AND "));
assert.deepEqual([...expression].sort(), [...ids].sort(), "package.json license and the packed sources differ");
for (const id of ids) assert.match(id, /^(Apache-2\.0|BSD-3-Clause|MIT|Zlib|MPL-2\.0)$/, `${id} is not a known permissive or file-level license`);

const notices = readFileSync(join(dir, "LICENSE"), "utf8");
for (const text of ["Copyright (c) 2016, Project Chrono Development Team", "Daniel Fiser", "Simocean Ltd.",
    "Syoyo Fujita", "Erwin Coumans", "Stan Melax", "Russell L. Smith", "Ricardo Padrela", "Christer Ericson",
    "Khaled Mamou", "John W. Ratcliff", "Julio Jerez, Newton Game Dynamics", "Marcin Kalicinski", "Sean Barrett",
    "FlatBuffers", "Apache License", "Mozilla Public License Version 2.0", "1998-2003 by the University of Florida"]) {
    assert.ok(notices.includes(text), `LICENSE lacks the notice of ${text}`);
}

// Source tree only: every copyright holder in rust/src and rust/web is one that a row of the table covers.
const src = new URL("../../src/", import.meta.url);
if (existsSync(src) && existsSync(new URL("../../web/chrono.mjs", import.meta.url))) {
    const known = {
        "projectchrono.org": "rust/src", "Project Chrono": "rust/src", "Daniel Fiser": "libccd",
        "Simocean": "SEA-Stack", "Syoyo Fujita": "tinyobjloader", "Erwin Coumans": "Bullet", "Stan Melax": "Stan Melax",
        "Russell L. Smith": "ODE", "Ricardo Padrela": "Bullet", "Elsevier": "Bullet", "Desire Nuentsa": "Eigen",
        "Gael Guennebaud": "Eigen", "University of Florida": "COLAMD",
    };
    const unknown = [];
    const scan = base => {
        for (const name of readdirSync(base)) {
            const path = join(base, name);
            if (statSync(path).isDirectory()) { scan(path); continue; }
            if (!/\.(rs|mjs|wgsl)$/.test(name)) continue;
            readFileSync(path, "utf8").split("\n").forEach((line, i) => {
                if (!/Copyright\s*(\([cC]\)|\d)|\([cC]\) ?\d{4}|SPDX-License-Identifier/.test(line)) return;
                const holder = Object.keys(known).find(k => line.includes(k));
                if (!holder) unknown.push(`${relative(process.cwd(), path)}:${i + 1}: ${line.trim()}`);
                else assert.ok(rows.some(r => r.sources.includes(known[holder])), `no row names ${known[holder]}`);
            });
        }
    };
    for (const part of ["../../src/", "../../web/", "../../gpu/shaders/"]) {
        const url = new URL(part, import.meta.url);
        if (existsSync(url)) scan(url.pathname);
    }
    assert.deepEqual(unknown, [], "notices of an unknown source: add the license to rust/npm/licenses.tsv and package.sh");
}
console.log(`Licenses of ${files.length} packed files passed: ${pkg.license}.`);

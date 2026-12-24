// Shared by the package tests: an argument is either the runtime folder or the package name, which is then
// resolved from the current folder as an installed dependency (node_modules), never from the source tree.
import { existsSync, readFileSync, statSync } from "node:fs";
import { createRequire } from "node:module";
import { dirname, join, resolve } from "node:path";
import { pathToFileURL } from "node:url";

export const PACKAGE = "@danielsimonjr/chronojs";

/** The folder of the package: the argument itself, or the installed copy of PACKAGE below the current folder. */
export function packageDir(arg) {
    if (!arg) throw new Error(`Give the runtime folder or ${PACKAGE}`);
    if (arg === PACKAGE) {
        const require = createRequire(join(process.cwd(), "resolve.cjs"));
        const dir = dirname(require.resolve(`${PACKAGE}/package.json`));
        if (!dir.split(/[\\/]/).includes("node_modules")) throw new Error(`${PACKAGE} resolved outside node_modules: ${dir}`);
        return dir;
    }
    const dir = resolve(arg);
    if (!existsSync(dir) || !statSync(dir).isDirectory()) throw new Error(`${dir} is not a folder`);
    return dir;
}

/**
 * Imports one public entry point ("." or a subpath such as "./net"). For the installed package Node.js resolves the
 * bare specifier through the exports map; run the test from a copy beside node_modules. For a folder the exports
 * map of its package.json is read the same way.
 */
export async function importEntry(arg, subpath = ".") {
    if (arg === PACKAGE) return import(subpath === "." ? PACKAGE : PACKAGE + subpath.slice(1));
    const dir = packageDir(arg);
    const pkg = JSON.parse(readFileSync(join(dir, "package.json"), "utf8"));
    const target = pkg.exports[subpath];
    const file = typeof target === "string" ? target : target.default;
    return import(pathToFileURL(join(dir, file)));
}

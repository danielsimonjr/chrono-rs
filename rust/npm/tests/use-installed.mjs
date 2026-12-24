// node --import rust/npm/tests/use-installed.mjs SUITE.mjs WASM, with CHRONOJS_APP set to a folder whose
// node_modules holds the installed package. Imports of rust/web modules by a test suite then resolve to the
// public entry points of the installed package; any other module of rust/web stops the run.
import { register } from "node:module";
import { pathToFileURL } from "node:url";

const app = process.env.CHRONOJS_APP;
if (!app) throw new Error("Set CHRONOJS_APP to the folder that holds node_modules/@danielsimonjr/chronojs");
register(new URL("./installed-hooks.mjs", import.meta.url), {
    data: { app: pathToFileURL(app.endsWith("/") ? app : app + "/").href, web: new URL("../../web/", import.meta.url).href },
});

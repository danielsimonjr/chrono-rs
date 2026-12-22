// Copy each shaders/<name>.wgsl into the browser module web/<name>-shader.mjs.
// Run with --write after a shader changes. Without it, fail on a stale copy.
import { readdirSync, readFileSync, writeFileSync } from "node:fs";

const shaders = new URL("shaders/", import.meta.url), web = new URL("../web/", import.meta.url);
const read = url => readFileSync(url, "utf8").replaceAll("\r\n", "\n");
const names = readdirSync(shaders).filter(file => file.endsWith(".wgsl")).map(file => file.slice(0, -5));
const modules = readdirSync(web).filter(file => file.endsWith("-shader.mjs"));
const stale = modules.filter(file => !names.includes(file.slice(0, -11)));
for (const name of names) {
    const file = `${name}-shader.mjs`;
    const text = read(new URL(`${name}.wgsl`, shaders)).replace(/[`\\]|\$\{/g, "\\$&");
    const code = `// Generated from rust/gpu/shaders/${name}.wgsl by rust/gpu/shaders.mjs. Do not edit.\n`
        + `export const shader = /* wgsl */ \`\n${text}\`;\n`;
    if (modules.includes(file) && read(new URL(file, web)) === code) continue;
    if (process.argv[2] === "--write") writeFileSync(new URL(file, web), code);
    else stale.push(file);
}
if (stale.length) {
    console.error(`Stale in rust/web: ${stale.join(", ")}. Run node rust/gpu/shaders.mjs --write.`);
    process.exitCode = 1;
}

// node rust/npm/types.mjs OUT
// Writes one .d.ts file for each public entry point of the package into OUT. The declarations are generated from
// the exports of the modules themselves, so a new export is declared in the next package without a manual step.
// Parameter names, optional parameters, the option keys of destructured parameters and the primitive types of
// their defaults come from the source; other values are `any`. The leading `//` comment of each exported function
// becomes its documentation. The hand-written declarations of load.d.ts and overrides.d.ts.txt win over the generated
// ones, and the test rust/npm/tests/types.mjs fails when a public export has no declaration.
import { readFileSync, writeFileSync } from "node:fs";
import { join } from "node:path";
import { pathToFileURL } from "node:url";

const here = new URL(".", import.meta.url);
const web = new URL("../web/", here);

/** The public entry points: the exports map key, the declaration file and the source module of rust/web. */
export const ENTRIES = [
    [".", "index.d.ts", "chrono.mjs"],
    ["./net", "chrono-net.d.ts", "chrono-net.mjs"],
    ["./render", "render.d.ts", "render.mjs"],
    ["./render-gpu", "render-gpu.d.ts", "render-gpu.mjs"],
    ["./controls", "controls.d.ts", "controls.mjs"],
    ["./ray-tracer", "ray-tracer.d.ts", "ray-tracer.mjs"],
    ["./sph-gpu", "sph-gpu.d.ts", "sph-gpu.mjs"],
    ["./scm-gpu", "scm-gpu.d.ts", "scm-gpu.mjs"],
];

/** Splits text at the top-level occurrences of one character, outside brackets, strings and comments. */
function splitTop(text, separator) {
    const parts = [];
    let depth = 0, start = 0;
    for (let i = 0; i < text.length; i++) {
        const c = text[i];
        if (c === '"' || c === "'" || c === "`") {
            for (i++; i < text.length && text[i] !== c; i++) if (text[i] === "\\") i++;
        } else if (c === "/" && text[i + 1] === "/") {
            while (i < text.length && text[i] !== "\n") i++;
        } else if (c === "/" && text[i + 1] === "*") {
            i = text.indexOf("*/", i + 2) + 1;
        } else if ("([{".includes(c)) depth++;
        else if (")]}".includes(c)) depth--;
        else if (c === separator && depth === 0) {
            parts.push(text.slice(start, i));
            start = i + 1;
        }
    }
    parts.push(text.slice(start));
    return parts.map(p => p.trim()).filter(p => p.length > 0);
}

/** Removes the comments of a code fragment, outside strings. */
function stripComments(text) {
    let out = "";
    for (let i = 0; i < text.length; i++) {
        const c = text[i];
        if (c === '"' || c === "'" || c === "`") {
            const start = i;
            for (i++; i < text.length && text[i] !== c; i++) if (text[i] === "\\") i++;
            out += text.slice(start, i + 1);
        } else if (c === "/" && text[i + 1] === "/") {
            while (i < text.length && text[i] !== "\n") i++;
        } else if (c === "/" && text[i + 1] === "*") {
            i = text.indexOf("*/", i + 2) + 1;
        } else out += c;
    }
    return out.trim();
}

/** Splits `head = default` at the first top-level `=` that is not part of `=>`, `==` or `<=`. */
function splitDefault(text) {
    let depth = 0;
    for (let i = 0; i < text.length; i++) {
        const c = text[i];
        if (c === '"' || c === "'" || c === "`") {
            for (i++; i < text.length && text[i] !== c; i++) if (text[i] === "\\") i++;
        } else if ("([{".includes(c)) depth++;
        else if (")]}".includes(c)) depth--;
        else if (c === "=" && depth === 0 && text[i + 1] !== ">" && text[i + 1] !== "=" && !"=!<>".includes(text[i - 1])) {
            return [text.slice(0, i).trim(), text.slice(i + 1).trim()];
        }
    }
    return [text.trim(), undefined];
}

/** The text between the parenthesis that follows `from` and its partner. */
function balanced(text, from) {
    const open = text.indexOf("(", from);
    let depth = 0;
    for (let i = open; i < text.length; i++) {
        const c = text[i];
        if (c === '"' || c === "'" || c === "`") {
            for (i++; i < text.length && text[i] !== c; i++) if (text[i] === "\\") i++;
        } else if (c === "(") depth++;
        else if (c === ")" && --depth === 0) return text.slice(open + 1, i);
    }
    throw new Error("Unbalanced parameter list");
}

function defaultType(value) {
    const v = value.trim();
    if (/^-?[\d.][\d._eE+-]*$/.test(v) || /^0x[\da-f]+$/i.test(v) || /^-?Infinity$|^NaN$/.test(v)) return "number";
    if (/^1\s*<<\s*\d+$/.test(v) || /^Math\./.test(v)) return "number";
    if (/^(["'`]).*\1$/s.test(v)) return "string";
    if (v === "true" || v === "false") return "boolean";
    if (v.startsWith("[")) return "any[]";
    if (/^\(?\s*[\w,\s]*\)?\s*=>/.test(v) || v.startsWith("function")) return "(...args: any[]) => any";
    return "any";
}

const IDENT = /^[A-Za-z_$][\w$]*$/;

function propertyName(key) {
    return IDENT.test(key) ? key : JSON.stringify(key);
}

/** The type of a destructured object parameter. */
function objectPattern(pattern) {
    const fields = splitTop(pattern.slice(1, -1), ",").map(stripComments).filter(Boolean).map(entry => {
        if (entry.startsWith("...")) return "[key: string]: any;";
        const [head, value] = splitDefault(entry);
        const colon = head.indexOf(":");
        const key = colon < 0 ? head : head.slice(0, colon).trim();
        const target = colon < 0 ? "" : head.slice(colon + 1).trim();
        let type = value !== undefined ? defaultType(value) : "any";
        if (target.startsWith("{")) type = objectPattern(target);
        else if (target.startsWith("[")) type = "any[]";
        return `${propertyName(key)}${value !== undefined ? "?" : ""}: ${type};`;
    });
    return fields.length ? `{ ${fields.join(" ")} }` : "Record<string, any>";
}

function parameters(list) {
    const params = splitTop(list, ",").map(stripComments).filter(Boolean);
    const taken = new Set(params.map(p => splitDefault(p)[0]).filter(h => IDENT.test(h)));
    // A destructured parameter is called options, or optionsN when that name is taken.
    const nameFor = index => {
        let name = "options";
        if (taken.has(name)) name = `options${index}`;
        taken.add(name);
        return name;
    };
    return params.map((param, index) => {
        if (param.startsWith("...")) return `...${param.slice(3).trim()}: any[]`;
        const [head, value] = splitDefault(param);
        const optional = value !== undefined;
        if (head.startsWith("{")) return `${nameFor(index)}${optional ? "?" : ""}: ${objectPattern(head)}`;
        if (head.startsWith("[")) return `arg${index}${optional ? "?" : ""}: any[]`;
        const type = index === 0 && head === "source" ? "ChronoSource" : optional ? defaultType(value) : "any";
        return `${head}${optional ? "?" : ""}: ${type}`;
    }).join(", ");
}

/** The `//` lines right above the export of `name` in the source text, as a JSDoc block. */
function docOf(source, name) {
    const match = new RegExp(`^export (?:async )?(?:function|class|const) ${name.replace(/\$/g, "\\$")}\\b`, "m").exec(source);
    if (!match) return "";
    const before = source.slice(0, match.index).split("\n");
    before.pop();
    const lines = [];
    while (before.length && /^\s*\/\/(?!\/)/.test(before.at(-1))) lines.unshift(before.pop().replace(/^\s*\/\/ ?/, ""));
    if (!lines.length) return "";
    return "/**\n" + lines.map(l => ` * ${l.replaceAll("*/", "* /")}`).join("\n") + "\n */\n";
}

function valueType(value, depth = 0) {
    if (value === null) return "null";
    if (Array.isArray(value)) {
        const types = [...new Set(value.map(v => valueType(v, depth + 1)))];
        const element = types.length === 1 ? types[0] : types.length ? `(${types.join(" | ")})` : "any";
        return `${Object.isFrozen(value) ? "readonly " : ""}${element}[]`;
    }
    if (typeof value === "object") {
        if (depth > 2) return "Record<string, any>";
        const ro = Object.isFrozen(value) ? "readonly " : "";
        return `{ ${Object.entries(value).map(([k, v]) => `${ro}${propertyName(k)}: ${valueType(v, depth + 1)};`).join(" ")} }`;
    }
    if (typeof value === "function") return "(...args: any[]) => any";
    return typeof value;
}

function declareFunction(name, fn) {
    const text = fn.toString();
    const isAsync = text.startsWith("async");
    const params = parameters(balanced(text, text.indexOf(name)));
    return `export declare function ${name}(${params}): ${isAsync ? "Promise<any>" : "any"};`;
}

function declareClass(name, cls) {
    const text = cls.toString();
    const ctor = /\bconstructor\s*\(/.exec(text);
    const members = [];
    if (ctor) members.push(`    constructor(${parameters(balanced(text, ctor.index))});`);
    for (const key of Object.getOwnPropertyNames(cls.prototype)) {
        if (key === "constructor") continue;
        const desc = Object.getOwnPropertyDescriptor(cls.prototype, key);
        if (typeof desc.value === "function") members.push(`    ${propertyName(key)}(...args: any[]): any;`);
        else members.push(`    ${desc.set ? "" : "readonly "}${propertyName(key)}: any;`);
    }
    for (const key of Object.getOwnPropertyNames(cls)) {
        if (["length", "name", "prototype"].includes(key)) continue;
        members.push(`    static ${propertyName(key)}: any;`);
    }
    members.push("    [key: string]: any;");
    return `export declare class ${name} {\n${members.join("\n")}\n}`;
}

/** Hand-written declarations, by entry file: blocks of overrides.d.ts.txt start with `// file NAME`. */
function overrides() {
    const text = readFileSync(new URL("overrides.d.ts.txt", here), "utf8");
    const result = new Map();
    for (const block of text.split(/^\/\/ file /m).slice(1)) {
        const [file, ...rest] = block.split("\n");
        const body = rest.join("\n").trim();
        const names = [...body.matchAll(/^export declare (?:function|const|class) ([A-Za-z_$][\w$]*)/gm)].map(m => m[1]);
        result.set(file.trim(), { body, names: new Set(names) });
    }
    return result;
}

/** The declaration text of one entry point and the names it declares. */
export async function declarations(entryFile, moduleFile) {
    const source = readFileSync(new URL(moduleFile, web), "utf8");
    const module = await import(pathToFileURL(new URL(moduleFile, web).pathname).href);
    const custom = overrides().get(entryFile) ?? { body: "", names: new Set() };
    const parts = [
        `// Generated by rust/npm/types.mjs from rust/web/${moduleFile}. Do not edit; change the source or\n` +
        "// rust/npm/overrides.d.ts.txt.",
    ];
    if (entryFile === "index.d.ts") parts.push('export * from "./load.js";', 'import type { ChronoSource } from "./load.js";');
    else if (/\bsource\b/.test(source)) parts.push('import type { ChronoSource } from "./load.js";');
    for (const name of custom.names) {
        if (!(name in module)) throw new Error(`overrides.d.ts.txt declares ${name}, which ${moduleFile} does not export`);
    }
    if (custom.body) parts.push(custom.body);
    for (const name of Object.keys(module).sort()) {
        if (custom.names.has(name)) continue;
        const value = module[name];
        let decl;
        if (typeof value === "function" && /^class\b/.test(value.toString())) decl = declareClass(name, value);
        else if (typeof value === "function") decl = declareFunction(name, value);
        else decl = `export declare const ${name}: ${valueType(value)};`;
        parts.push(docOf(source, name) + decl);
    }
    return parts.join("\n\n") + "\n";
}

if (import.meta.url === pathToFileURL(process.argv[1]).href) {
    const out = process.argv[2];
    if (!out || process.argv.length > 3) {
        console.error("Usage: node rust/npm/types.mjs OUTPUT_DIRECTORY");
        process.exit(2);
    }
    for (const [, entryFile, moduleFile] of ENTRIES) writeFileSync(join(out, entryFile), await declarations(entryFile, moduleFile));
    writeFileSync(join(out, "load.d.ts"), readFileSync(new URL("load.d.ts", here)));
}

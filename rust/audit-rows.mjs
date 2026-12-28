// Check that the rows of the declaration audits name things that exist:
// the Rust item in the named file, the JavaScript function of rust/web and
// a test that names the item. Text checks only: a passing row still needs a
// reading of the C++ declaration, the Rust item and the test.
//
// The Rust column names a file and an item: `rust/src/math.rs Frame::new`.
// The item is a type or function defined in the tree of that file (the file
// and its submodules) and a member defined there or beside an impl of the
// type. The JavaScript column starts with an export of rust/web, or with a
// placeholder receiver such as `world.` whose method rust/web defines. Each
// test of the evidence column names the item: the member, or the type too
// for a generic member such as `new`, or the type of an operator trait.
// Evidence that starts with `missing` claims no test, and a test path
// followed by `(not named)` states that the test does not name the item: it
// runs the item at most through other calls, which the row does not prove.

// Operators and derived traits: a test uses them through syntax.
const traitNames = new Set(("Add Sub Mul Div Neg Rem Not BitAnd BitOr BitXor AddAssign SubAssign MulAssign " +
    "DivAssign BitAndAssign BitOrAssign BitXorAssign Index IndexMut PartialEq Eq PartialOrd Ord Clone Copy " +
    "Default Debug Display From Into Hash Drop Iterator IntoIterator Deref DerefMut AsRef AsMut FromStr TryFrom " +
    "Sum Product").split(" "));
// Methods that a derived or implemented standard trait provides.
const derivedMethods = { clone: ["Clone"], default: ["Default"], eq: ["PartialEq"], ne: ["PartialEq"],
    fmt: ["Debug", "Display"], hash: ["Hash"], partial_cmp: ["PartialOrd"], cmp: ["Ord"], from: ["From"],
    into: ["From", "Into"], to_string: ["Display"], from_str: ["FromStr"] };
// Ownership words that stand for a C++ destructor, copy or move.
const ownership = new Set(["drop", "derived", "derive", "clone", "moved", "borrowed", "value"]);
// Members too generic to show that a test reaches one particular type.
const generic = new Set("new default clone from into eq fmt len get set update reset value values index step".split(" "));
// Built-in JavaScript names that a JavaScript column can use.
const builtins = new Set(("structuredClone Math Array Object Number JSON Float64Array Uint32Array Int32Array BigInt " +
    "String slice array literal").split(" "));

export const notNamed = /(rust\/(?:gpu\/)?tests\/[\w/-]+\.(?:rs|mjs)) \(not named\)/g;

const word = (text, name) => new RegExp(`(?<![\\w$])${name.replace(/\$/g, "\\$")}(?![\\w$])`).test(text);

// Names that a Rust file defines, with the types that it has impl blocks for.
export function rustDefinitions(text) {
    const names = new Set(), impls = new Set();
    const add = (set, re) => { for (const m of text.matchAll(re)) set.add(m[1]); };
    add(names, /\bfn\s+(?:r#)?([A-Za-z_]\w*)/g);
    add(names, /\b(?:struct|enum|const|static|type|trait|mod|union)\s+(?!fn\b|unsafe\b|extern\b)(?:r#)?([A-Za-z_]\w*)/g);
    add(names, /macro_rules!\s*([A-Za-z_]\w*)/g);
    // Fields of a struct and named arguments: `pub name: Type`.
    add(names, /^\s*(?:pub(?:\([^)]*\))?\s+)?([a-z_]\w*)\s*:(?!:)/gm);
    // Enum variants: `Name,`, `Name(..)`, `Name { .. }` and `Name = 3`.
    add(names, /^\s*([A-Z]\w*)\s*(?:[,({]|=(?!=)|$)/gm);
    for (const m of text.matchAll(/\bpub(?:\([^)]*\))?\s+use\s+([^;]+);/g)) {
        for (const w of m[1].matchAll(/(?:as\s+)?([A-Za-z_]\w*)\s*(?=[,}]|$)/g)) names.add(w[1]);
    }
    for (const m of text.matchAll(/#\[derive\(([^)]*)\)\]/g)) for (const w of m[1].matchAll(/(\w+)/g)) names.add(w[1]);
    for (const m of text.matchAll(/\bimpl\b(?:\s*<[^{;]*?>)?\s+([^{;]+?)\s*(?:where\b[^{]*)?\{/g)) {
        const parts = m[1].split(/\s+for\s+/);
        const target = /([A-Za-z_]\w*)\s*(?:<.*)?$/.exec(parts.at(-1).trim())?.[1];
        if (target) impls.add(target);
        // The trait of `impl Trait for Type` counts as defined beside the type.
        const trait = parts.length === 2 && /([A-Za-z_]\w*)\s*(?:<[^]*)?$/.exec(parts[0].trim())?.[1];
        if (trait) names.add(trait);
    }
    // A local macro that defines functions or impl blocks: its invocations
    // name the generated members and types.
    if (/macro_rules!/.test(text) && /\b(?:fn|impl)\b[^\n]*\$/.test(text)) {
        for (const m of text.matchAll(/\b(\w+)!\s*[({[]([^]*?)[)}\]]\s*;/g)) {
            if (m[1] === "macro_rules") continue;
            for (const w of m[2].matchAll(/\b([A-Za-z_]\w*)\b/g)) { names.add(w[1]); impls.add(w[1]); }
        }
    }
    return { names, impls };
}

// Names that a JavaScript file defines as a function, method or property.
export function jsDefinitions(text) {
    const names = new Set(), exported = new Set();
    const add = (set, re) => { for (const m of text.matchAll(re)) set.add(m[1]); };
    add(exported, /export\s+(?:async\s+)?(?:function\*?|const|let|class)\s+([A-Za-z_$][\w$]*)/g);
    for (const m of text.matchAll(/export\s*\{([^}]*)\}/g)) {
        for (const w of m[1].split(",")) exported.add(w.trim().split(/\s+as\s+/).at(-1));
    }
    add(names, /\bfunction\*?\s+([A-Za-z_$][\w$]*)/g);
    add(names, /\b(?:const|let|var|class)\s+([A-Za-z_$][\w$]*)/g);
    // Methods, getters and properties of object literals and classes.
    add(names, /(?:^|[{,(]|\s)(?:async\s+|get\s+|set\s+|static\s+)*([A-Za-z_$][\w$]*)\s*\([^()]*(?:\([^()]*\)[^()]*)*\)\s*\{/g);
    add(names, /(?:^|[{,]|\s)([A-Za-z_$][\w$]*)\s*:(?!:)/gm);
    add(names, /\.([A-Za-z_$][\w$]*)\s*=(?!=)/g);
    add(names, /["']([A-Za-z_$][\w$]*)["']\s*:/g);
    // Shorthand properties: `{ a, b }` returned from a factory.
    for (const m of text.matchAll(/return\s*\{([^{}]*)\}/g)) {
        for (const w of m[1].split(",")) if (/^\s*[A-Za-z_$][\w$]*\s*$/.test(w)) names.add(w.trim());
    }
    for (const n of exported) names.add(n);
    return { names, exported };
}

// The items that one Rust column claims: [file, [head, ..., member], text].
export function rustClaims(field) {
    if (field.startsWith("missing")) return [];
    // The historical sensor audits join paths with "and". A conjunction
    // between two module paths is not the first module's symbol.
    const refs = field.replace(/\.rs\s+(?:and|or)\s+(?=rust\/src\/)/g, ".rs, ");
    return [...refs.matchAll(/(rust\/src\/[\w/]+\.rs)(?:\s+(?:r#)?([A-Za-z_]\w*(?:(?:::|\.)[A-Za-z_]\w*)*))?/g)]
        .map(([, file, chain]) => [file, chain ? chain.split(/::|\./) : []]);
}

// Classify the declaration once, even if a field cites several modules.
// Auxiliary references outside rust/src (for example the GPU crate) are
// checked for file existence, but the core symbol index does not cover them.
export function rustReferenceKind(field) {
    if (field.startsWith("missing")) return undefined;
    const claims = rustClaims(field);
    if (!claims.length) return "external";
    const named = claims.filter(([, parts]) => parts.length).length;
    return named === claims.length ? "named" : named ? "mixed" : "moduleOnly";
}

// The rationale applies to all bare paths in the same field. The declaration
// can represent a namespace or export convention with no single Rust symbol.
export function moduleRationale(field) {
    const reason = / — module-wide: (.+)$/u.exec(field)?.[1].trim();
    return reason && /[A-Za-z]/.test(reason) ? reason : undefined;
}

// `createSystem world.setFixed` names a factory, a placeholder receiver and
// the member: [createSystem, world, setFixed].
export function jsClaim(field) {
    if (field.startsWith("missing")) return undefined;
    const m = /^([A-Za-z_$][\w$]*(?:\.[A-Za-z_$][\w$]*)*)(?:\s+([a-z_$][\w$]*(?:\.[A-Za-z_$][\w$]*)+))?/.exec(field);
    if (!m) return undefined;
    const parts = m[1].split(".");
    return /^create[A-Z]/.test(parts[0]) && parts.length === 1 && m[2] ? [...parts, ...m[2].split(".")] : parts;
}

// Rust and JavaScript files that a test includes: `#[path] mod`, `mod x;`
// and relative imports.
function included(path, read) {
    const text = read(path);
    if (text === undefined) return undefined;
    const dir = path.slice(0, path.lastIndexOf("/") + 1);
    const parts = [text];
    if (path.endsWith(".rs")) {
        for (const m of text.matchAll(/(?:#\[path\s*=\s*"([^"]+)"\]\s*)?\bmod\s+(\w+)\s*;/g)) {
            const candidates = m[1] ? [dir + m[1]] : [`${dir}${m[2]}.rs`, `${dir}${m[2]}/mod.rs`, `${dir}common/${m[2]}.rs`];
            for (const c of candidates) {
                const t = read(c);
                if (t !== undefined) { parts.push(t); break; }
            }
        }
    } else {
        for (const m of text.matchAll(/from\s+["'](\.\/[^"']+)["']/g)) {
            const t = read(dir + m[1].slice(2));
            if (t !== undefined) parts.push(t);
        }
    }
    return parts.join("\n");
}

// rows: [source, line, name, rust, js, evidence]. rust: Map of rust/src
// paths to text. web: Map of rust/web paths to text. read(path): the text of
// a test file or undefined.
export function auditFindings(rows, rust, web, read) {
    const files = [...rust.keys()];
    const definitions = new Map([...rust].map(([p, t]) => [p, rustDefinitions(t)]));
    const tree = path => {
        const base = path.endsWith("/mod.rs") ? path.slice(0, -6) : path.replace(/\.rs$/, "/");
        return files.filter(p => p === path || p.startsWith(base));
    };
    const trees = new Map();
    const treeOf = path => trees.get(path) ?? trees.set(path, tree(path)).get(path);
    const defines = (list, name) => list.some(p => definitions.get(p).names.has(name));
    const implFiles = new Map();
    const implsOf = type => implFiles.get(type) ??
        implFiles.set(type, files.filter(p => definitions.get(p).impls.has(type) || definitions.get(p).names.has(type))).get(type);
    const js = { names: new Set(), exported: new Set() };
    for (const text of web.values()) {
        const d = jsDefinitions(text);
        d.names.forEach(n => js.names.add(n));
        d.exported.forEach(n => js.exported.add(n));
    }
    // Names built from strings, such as constant tables, count as words.
    const webText = [...web.values()].join("\n");
    const tests = new Map();
    const testText = path => tests.has(path) ? tests.get(path) : tests.set(path, included(path, read)).get(path);
    const findings = [];
    for (const row of rows) {
        const [source, line, name, rustField, jsField, evidence] = row;
        const flag = (kind, detail) => findings.push({ source, line, name, kind, detail });
        const items = [];
        for (const [file, parts] of rustClaims(rustField)) {
            if (!rust.has(file)) { flag("rust-file", file); continue; }
            if (!parts.length) {
                if (!moduleRationale(rustField)) flag("rust-module", file);
                continue;
            }
            const [head] = parts, member = parts.at(-1);
            const stem = file.replace(/(?:\/mod)?\.rs$/, "").split("/").at(-1);
            const local = treeOf(file);
            if (!defines(local, head) && !local.some(p => definitions.get(p).impls.has(head)) &&
                !traitNames.has(head) && !ownership.has(head) && head !== stem) {
                if (parts.length === 1 && /^[a-z]/.test(head) && !defines(files, head)) flag("rust-prose", `${file} ${head}`);
                else flag(defines(files, head) ? "rust-elsewhere" : "rust-item", `${file} ${parts.join("::")}`);
                continue;
            }
            const derived = derivedMethods[member];
            if (parts.length > 1 && !traitNames.has(member) && !defines(local, member) &&
                !(derived && derived.some(trait => defines(local, trait))) &&
                !defines(implsOf(parts.at(-2)), member)) {
                flag(defines(files, member) ? "rust-member-elsewhere" : "rust-member", `${file} ${parts.join("::")}`);
                continue;
            }
            items.push(parts);
        }
        // A destructor has no counterpart beyond ownership: prose is fine there.
        const jsParts = name.startsWith("~") ? undefined : jsClaim(jsField);
        if (jsParts && !builtins.has(jsParts[0])) {
            const [head] = jsParts, member = jsParts.at(-1);
            if ((/^create[A-Z]/.test(head) || /^[A-Z]/.test(head)) && !js.exported.has(head)) flag("js-export", head);
            else if (jsParts.length === 1 ? !js.names.has(head) : !js.names.has(member) && !word(webText, member)) {
                flag("js-name", jsParts.join("."));
            }
        }
        if (evidence.startsWith("missing")) continue;
        const unnamed = new Set([...evidence.matchAll(notNamed)].map(m => m[1]));
        for (const t of new Set(evidence.match(/rust\/(?:gpu\/)?(?:tests|src)\/[\w/-]+\.(?:rs|mjs)/g) ?? [])) {
            const text = testText(t);
            if (text === undefined) { flag("test-file", t); continue; }
            if (!/^rust\/(?:gpu\/)?tests\//.test(t) || unnamed.has(t)) continue;
            if (t.endsWith(".rs") && items.length && !items.some(parts => {
                const head = parts[0], member = parts.at(-1);
                // A trait alone, such as Display, is used through syntax.
                if (parts.length === 1 && traitNames.has(head)) return true;
                if (parts.length === 1 || traitNames.has(member)) return word(text, head) || ownership.has(head);
                if (generic.has(member)) return word(text, parts.at(-2)) && word(text, member);
                return word(text, member);
            })) flag("test-unnamed", `${t} ${items.map(p => p.join("::")).join(" ")}`);
            // The member itself, or for a generic member also the factory.
            const jsMember = jsParts?.at(-1);
            if (t.endsWith(".mjs") && jsParts && !builtins.has(jsParts[0]) &&
                !(word(text, jsMember) && (!generic.has(jsMember) || jsParts.length === 1 || word(text, jsParts[0])))) {
                flag("test-unnamed", `${t} ${jsParts.join(".")}`);
            }
        }
    }
    return findings;
}

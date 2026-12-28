// Inventory rows, file rows and declaration audits of rust/PARITY.md.
import assert from "node:assert/strict";
import { moduleRationale, rustReferenceKind } from "./audit-rows.mjs";

// Quote every field of a table for spreadsheets.
export function csv(rows, header) {
    return [header, ...rows].map(row => row.map(value =>
        '"' + value.replaceAll('"', '""') + '"').join(",")).join("\r\n") + "\r\n";
}

// Route a versioned library path to a work queue. A queue assignment makes
// no claim about the completeness of an implementation or a regression.
export function sourceArea(path) {
    const [src, root, folder, child] = path.split("/");
    assert.ok(src === "src" && folder, `Invalid library path ${path}`);
    if (root === "chrono") {
        switch (folder) {
        case "ChCorePCH.h": case "core": case "functions": return "core, functions";
        case "gpu": case "multicore_math": return "gpu, multicore_math";
        case "input_output": case "serialization": return "input_output, serialization";
        case "collision": return "collision, physics contact";
        case "physics":
            if (/^Ch(?:Shaft|Hydraulic)/.test(child)) return "physics, shafts and hydraulics";
            if (/^Ch(?:Contact|Collision|Proximity)/.test(child)) return "collision, physics contact";
            return "physics, bodies and joints";
        case "fea":
            return /Material|Thermal|Plastic|Field|Diffusion|Poisson|Continuum|Electro|multiphysics/i.test(child)
                ? "fea, materials and fields" : "fea, structures";
        default: return folder;
        }
    }
    if (root === "chrono_vehicle") {
        if (folder === "fmi") return "chrono_fmi, chrono_vehicle/fmi";
        if (folder === "cosim") return "chrono_vehicle/cosim";
        if (folder === "tracked_vehicle") return "chrono_vehicle, tracked assembly";
        if (folder === "terrain" || folder.startsWith("ChTerrain") ||
            (folder === "wheeled_vehicle" && (child === "tire" || child?.startsWith("ChTire"))))
            return "chrono_vehicle, tires and terrain";
        return "chrono_vehicle, wheeled assembly and driver";
    }
    if (root === "chrono_models") return folder === "robot" ? "chrono_models/robot" : "chrono_models/vehicle";
    if (root === "chrono_fsi") return folder === "tdpf" ? "chrono_fsi/tdpf" : "chrono_fsi/sph";
    if (root === "chrono_fmi") return "chrono_fmi, chrono_vehicle/fmi";
    if (root === "chrono_postprocess" || root === "importer_blender") return "chrono_postprocess, importer_blender";
    return root;
}

// Declaration-bearing headers, inline implementations and CUDA sources.
// Interface and shader files have separate owners in --files. SWIG extensions
// with dedicated audits are registered explicitly.
export const declarationSource = name => /\.(?:h|hh|hpp|hxx|inl|ipp|tpp|tcc|cuh?)$/.test(name);

// The audit of a header is rust/audits/<name>.tsv. When another header of src/ has the same
// name, it is rust/audits/<folder>.<name>.tsv, with a folder of this path that no other header
// of that name has. A missing or ambiguous audit is an error.
function auditFile(path, headerPaths, files) {
    const parts = path.split("/");
    const name = parts.at(-1);
    const others = (headerPaths?.get(name) ?? []).filter(p => p !== path).map(p => p.split("/").slice(0, -1));
    const folders = parts.slice(1, -1).filter(f => !others.some(o => o.includes(f)));
    // Without src/ the other headers are unknown: accept the one audit present.
    const candidates = !headerPaths ? [`${name}.tsv`, ...folders.map(f => `${f}.${name}.tsv`)]
        : others.length ? folders.map(f => `${f}.${name}.tsv`) : [`${name}.tsv`];
    const found = [...new Set(candidates)].filter(f => files.has(f));
    assert.ok(found.length === 1, `${found.length ? "Ambiguous" : "Missing"} audit for ${path}: ` +
        `expected one of ${candidates.join(", ") || "(no distinguishing folder)"}`);
    return `rust/audits/${found[0]}`;
}
// An absent source tree is expected in the standalone package. The full
// checkout also checks for new unregistered files in partial areas.
export function auditRegistry(paths, headerPaths, files) {
    const registry = new Map();
    const seen = new Set();
    for (const path of paths) {
        assert.ok(!registry.has(path), `Repeated audit for ${path}`);
        if (headerPaths && declarationSource(path))
            assert.ok(headerPaths.get(path.split("/").at(-1))?.includes(path), `Stale audit for ${path}`);
        const audit = auditFile(path, headerPaths, files);
        assert.ok(!seen.has(audit), `Shared audit ${audit} for ${path}`);
        seen.add(audit);
        registry.set(path, audit);
    }
    if (headerPaths) {
        for (const group of headerPaths.values()) {
            for (const path of group) {
                if (!path.startsWith("src/chrono") || path.startsWith("src/chrono_thirdparty/")) continue;
                if (path.startsWith("src/chrono/collision/bullet/") && path.endsWith(".h")) continue;
                assert.ok(registry.has(path), `Add an audit for ${path}`);
            }
        }
    }
    return registry;
}

// Count only source, interface and header files. Do not descend into a
// locally installed submodule or count generated build products.
const source = /\.(?:cpp|cxx|cc|c|mm|h|hpp|hh|hxx|inl|ipp|tpp|tcc|cuh?|i|h\.in|lex|idl|fbs|rgen|rchit|rmiss|rahit)$/;

export function fileRows(paths, inventory, maps, audits) {
    const rows = [];
    const seen = new Set();
    for (const path of paths.filter(path => source.test(path)).sort()) {
        const area = sourceArea(path);
        const queue = inventory.get(area);
        assert.ok(queue, `No PARITY.md work queue for ${path}`);
        assert.ok(!seen.has(path), `Duplicate file ${path}`);
        seen.add(path);
        const [status, priority = ""] = queue.status.split(" ");
        const references = maps.get(path) ?? [];
        const modules = new Set(references.map(r => r.rust));
        const tests = references.map(r => r.name);
        rows.push([path, priority, status, queue.track, area, [...modules].join(" "), tests.join(" "),
            audits.get(path)?.file ?? "", String(audits.get(path)?.count ?? 0)]);
    }
    for (const path of [...maps.keys(), ...audits.keys()]) {
        assert.ok(seen.has(path), `Mapped source is absent from Git index: ${path}`);
    }
    return rows;
}

// Audits include constructors, operators, aliases and constants. Ensure
// each reference still points at its declaration and to existing evidence.
// A cell that starts with `missing` is open: the port lacks the entry. The
// cell `missing — n/a: REASON` marks an entry without meaning outside C++,
// such as a destructor or a handle of a replaced back-end; the reason names
// why, and the item of the port that does the work where there is one.
// Every other cell names the Rust item, JavaScript item or test: closed.
export const naPrefix = "missing — n/a:";
const rejectedReasons = /^(?:not ported|no port|no getter)(?![\w-])/i;
export function cellState(field) {
    if (/^n\/a\b/i.test(field.trim())) assert.fail(`Write "${naPrefix} REASON" instead of ${field}`);
    if (!field.startsWith("missing")) return "closed";
    if (!/^missing\W*n\/a\b/i.test(field)) return "open";
    assert.ok(field.startsWith(naPrefix), `Write "${naPrefix} REASON" instead of ${field}`);
    const reason = field.slice(naPrefix.length).trim();
    assert.ok(/[A-Za-z]/.test(reason), `Give a reason after n/a in ${field}`);
    assert.ok(!rejectedReasons.test(reason), `"${reason}" is no reason for n/a: port the entry in ${field}`);
    return "na";
}

// Columns of an audit row and the findings of auditFindings that reopen them.
export const columns = ["rust", "js", "tests"];
export const findingColumn = kind => kind.startsWith("rust") ? "rust" : kind.startsWith("js") ? "js" : "tests";

// States of the three columns of a row [name, line, rust, js, evidence].
// A column with a finding is open: it names an absent item or a test that
// does not name the item. A test column is closed only by a test that names
// the item, not by one marked `(not named)`.
export function entryStates(row, flagged = new Set()) {
    return columns.map((column, i) => {
        const field = row[2 + i];
        const state = cellState(field);
        if (state !== "closed") return state;
        if (flagged.has(column)) return "open";
        if (column === "tests") {
            const paths = field.match(/rust\/(?:tests|src|gpu)\/[\w/-]+\.(?:rs|mjs)/g) ?? [];
            const unnamed = [...field.matchAll(/(rust\/(?:tests|src|gpu)\/[\w/-]+\.(?:rs|mjs)) \(not named\)/g)].map(m => m[1]);
            if (!paths.some(p => !unnamed.includes(p))) return "open";
        }
        return "closed";
    });
}

// A row is open when a column is open, not applicable when every column is,
// and closed otherwise.
export function rowState(states) {
    return states.includes("open") ? "open" : states.every(s => s === "na") ? "na" : "closed";
}

// The Rust and evidence cells of a closed entry cite existing files; a not
// applicable reason may cite files too, and they must exist.
function checkCells(fields, exists) {
    const [name] = fields;
    fields.slice(2).forEach((field, i) => {
        const state = cellState(field);
        const paths = field.match(/rust\/(?:src|tests|gpu|web)\/[\w/.-]+\.(?:rs|mjs|cjs|wgsl)/g) ?? [];
        // The JavaScript column names functions; a reason may cite files.
        if (state === "closed" && i !== 1) {
            assert.ok(paths.length && paths.every(exists), `Check paths for ${name} in ${field}`);
        } else {
            assert.ok(paths.every(exists), `Check paths for ${name} in ${field}`);
        }
    });
}

// A folder audit covers the headers of a folder of embedded third-party code
// with one entry for each class that Chrono reaches. Its columns are name,
// source, rust, js and evidence; the source is `relative/path.h:LINE` inside
// the folder. read(path) gives a header of the folder in a full checkout.
// Each entry comes back as [name, source, rust, js, evidence].
export function folderRows(text, folder, read, exists) {
    const [columns, ...rows] = text.trimEnd().split(/\r?\n/);
    assert.equal(columns, "name\tsource\trust\tjs\tevidence");
    const seen = new Set();
    const entries = [];
    for (const row of rows) {
        const fields = row.split("\t");
        const [name, source] = fields;
        assert.ok(fields.length === 5 && fields.every(s => s.trim()), `Incomplete entry ${row}`);
        assert.ok(/[A-Za-z_]/.test(name) && !seen.has(name), `Expected a new named class in ${row}`);
        seen.add(name);
        const m = /^([\w/.-]+\.h):([1-9]\d*)$/.exec(source);
        assert.ok(m && !m[1].includes(".."), `Expected relative/path.h:LINE in ${row}`);
        if (read) {
            const lines = read(`${folder}/${m[1]}`)?.split(/\r?\n/);
            assert.ok(lines, `No header ${folder}/${m[1]} for ${name}`);
            assert.ok(lines[Number(m[2]) - 1]?.includes(name.split("(")[0]), `Check class ${name} on ${source}`);
        }
        checkCells(fields, exists);
        entries.push(fields);
    }
    assert.ok(entries.length, "Empty folder audit");
    return entries;
}

export function declarationRows(text, header, exists) {
    const [columns, ...rows] = text.trimEnd().split(/\r?\n/);
    assert.equal(columns, "name\tline\trust\tjs\tevidence");
    const lines = header?.split(/\r?\n/);
    const seen = new Set();
    const declarations = [];
    for (const row of rows) {
        const fields = row.split("\t");
        const [name, line, rust, , evidence] = fields;
        assert.ok(fields.length === 5 && fields.every(s => s.trim()), `Incomplete entry ${row}`);
        assert.ok(/[A-Za-z_]/.test(name), `Expected a named declaration in ${row}`);
        assert.ok(/^[1-9]\d*$/.test(line) && !seen.has(line), `Invalid or repeated declaration line ${line}`);
        seen.add(line);
        declarations.push(fields);
        if (lines) {
            const symbol = name.split("(")[0];
            assert.ok(lines[Number(line) - 1]?.includes(symbol), `Check declaration ${name} on line ${line}`);
        }
        checkCells(fields, exists);
    }
    assert.ok(seen.size, "Empty declaration audit");
    return declarations;
}

// Counts of open, not applicable and closed entries: for the rows and for
// each column, by header, by C++ folder and in total. flags maps
// `source:line` to the columns that a finding of auditFindings reopens.
const zero = () => ({ open: 0, na: 0, closed: 0 });
const tally = () => ({
    entries: 0, row: zero(), rust: zero(), js: zero(), tests: zero(),
    references: { named: 0, moduleOnly: 0, mixed: 0, external: 0 },
});
export function auditCounts(audits, flags = new Map()) {
    const headers = new Map(), folders = new Map(), total = tally();
    for (const [path, { rows }] of [...audits].sort(([a], [b]) => a < b ? -1 : a > b ? 1 : 0)) {
        const folder = path.slice(0, path.lastIndexOf("/"));
        const header = tally();
        if (!folders.has(folder)) folders.set(folder, { headers: 0, ...tally() });
        const group = folders.get(folder);
        group.headers++;
        for (const row of rows) {
            const states = entryStates(row, flags.get(`${path}:${row[1]}`));
            const kind = rustReferenceKind(row[2]);
            for (const t of [header, group, total]) {
                if (kind) t.references[kind]++;
                t.entries++;
                t.row[rowState(states)]++;
                columns.forEach((c, i) => t[c][states[i]]++);
            }
        }
        headers.set(path, header);
    }
    return { headers, folders, total };
}

// The share of closed entries among the applicable ones.
export function closedShare({ open, closed }) {
    if (!open && !closed) return "—";
    const share = 100 * closed / (open + closed);
    // An open declaration must never round up to a claim of complete coverage.
    const precision = open && share > 99 ? 2 : 1;
    for (let digits = precision; digits <= 3; digits++) {
        const rounded = share.toFixed(digits);
        if (!open || Number(rounded) < 100) return rounded + "%";
    }
    return "<100%";
}
const triple = c => `${c.open} / ${c.na} / ${c.closed}`;

function rustReferenceSummary(audits, headers, total) {
    const { named, moduleOnly, mixed, external } = total.references;
    const lines = [
        "## Rust references", "",
        "Each Rust cell with an implementation claim counts once. The categories describe",
        "the form of the evidence and do not change the coverage denominator. The checker",
        "validates names in `rust/src` and checks file existence for other crates.",
        "A reference to a whole module needs a reason after ` — module-wide: `.",
        "A missing reason or an invalid name reopens the Rust column.", "",
        "| Named items only | Modules only | Mixed items and modules | Outside rust/src |",
        "| ---: | ---: | ---: | ---: |",
        `| ${named} | ${moduleOnly} | ${mixed} | ${external} |`,
    ];
    if (moduleOnly || mixed) {
        lines.push("", "| Source | Line | Reference | Rationale |", "| --- | --- | --- | --- |");
        for (const [path, header] of headers) {
            if (!header.references.moduleOnly && !header.references.mixed) continue;
            const audit = audits.get(path);
            const file = audit.file.split("/").at(-1);
            for (const [, line, field] of audit.rows) {
                const kind = rustReferenceKind(field);
                if (kind !== "moduleOnly" && kind !== "mixed") continue;
                const reason = (moduleRationale(field) ?? "**Missing rationale**").replaceAll("|", "\\|");
                lines.push(`| [${path}](${file}) | ${line} | ${kind === "mixed" ? "Mixed" : "Modules only"} | ${reason} |`);
            }
        }
    }
    return lines.join("\n");
}

export function reviewSummary(audits, flags = new Map()) {
    const { headers, folders, total } = auditCounts(audits, flags);
    const lines = [
        "# C++ declaration reviews",
        "",
        "These counts cover only the entries in the linked audits. A header may",
        "declare more than one class. The thermal review covers the scalar element",
        "ChElementTetraCorot_4_P. A shared operation or a partial counterpart may",
        "stand in for several overloads. Read the evidence column for limitations.",
        "",
        "Each entry has three columns: the Rust item, the JavaScript item and the",
        "test. A column is **open** when its cell starts with `missing`, names an",
        "absent item, or (for the test) names only tests marked `(not named)` or",
        "tests that never name the item. It is **not applicable** (n/a) when the",
        "cell reads `missing — n/a: REASON`: the entry has no meaning outside C++,",
        "such as a destructor or the handle of a replaced back-end. Otherwise it",
        "is **closed**. An entry is open when one of its columns is open, n/a when",
        "all three are, and closed otherwise. The column cells give open / n/a /",
        "closed; the shares give the closed entries of the applicable ones.",
        "`node rust/check-parity.mjs --open [FOLDER]` lists the open entries, and",
        "`node rust/check-parity.mjs --rows` lists the entries that name an absent",
        "item or a test that never names the item.",
        "",
        coverage(audits), "", rustReferenceSummary(audits, headers, total), "", "## Open entries by C++ folder",
        "",
        "| C++ folder | Audits | Entries | Open | N/A | Closed | Closed of applicable |",
        "| --- | ---: | ---: | ---: | ---: | ---: | ---: |",
    ];
    for (const [folder, t] of folders) {
        lines.push(`| ${folder} | ${t.headers} | ${t.entries} | ${t.row.open} | ${t.row.na} | ${t.row.closed} | ${closedShare(t.row)} |`);
    }
    lines.push(`| **All folders** | ${headers.size} | ${total.entries} | ${total.row.open} | ${total.row.na} | ` +
        `${total.row.closed} | ${closedShare(total.row)} |`, "",
        "## Entries by source", "",
        "| Source | Entries | Open | N/A | Closed | Rust open / n/a / closed | JavaScript open / n/a / closed | " +
        "Tests open / n/a / closed | Rust closed | JavaScript closed | Tests closed |",
        "| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |");
    const cells = t => [t.entries, t.row.open, t.row.na, t.row.closed, ...columns.map(c => triple(t[c])),
        ...columns.map(c => closedShare(t[c]))].join(" | ");
    for (const [path, t] of headers) {
        lines.push(`| [${path.split("/").at(-1)}](${audits.get(path).file.split("/").at(-1)}) | ${cells(t)} |`);
    }
    lines.push(`| **All reviewed declarations** | ${cells(total)} |`, "",
        "Run `node rust/check-parity.mjs --declarations > declarations.csv` to",
        "export all entries. Update the TSV files and run `node rust/check-parity.mjs --write`",
        "to regenerate this report. See [maintaining the inventory](../PARITY.md#maintaining-the-inventory)",
        "for the file and area tracking rules.", "");
    return lines.join("\n");
}

function coverage(audits) {
    const paths = [...audits.keys()];
    const cuda = paths.filter(p => /\.cuh?$/.test(p)).length;
    const folders = paths.filter(p => p.endsWith("/(folder)")).length;
    const headers = paths.filter(p => declarationSource(p)).length - cuda;
    const other = paths.length - headers - cuda - folders;
    return `Individual audits cover ${headers} headers and ${cuda} CUDA files. ` +
        `Other source audits: ${other}. Embedded library folder audits: ${folders}.`;
}

// Derive the headline and detailed table from the same row counts. A tiny
// remaining gap must stay visible in both places.
export function auditProgress({ row, rust, js, references }) {
    const format = n => n.toLocaleString("en-US");
    return ["<!-- progress:start -->",
        `**Declaration coverage is ${closedShare(row)}** (${format(row.closed)} of ${format(row.closed + row.open)} applicable entries).`,
        `Rust covers **${closedShare(rust)}** of its applicable items and JavaScript covers **${closedShare(js)}**.`,
        `The audit has ${format(row.open)} open and ${format(row.na)} inapplicable entries.`,
        ...(references ? [`[Rust references](audits/README.md#rust-references) include ${format(references.moduleOnly)} module-only and ` +
            `${format(references.mixed)} mixed entries. Each declaration counts once.`] : []),
        "<!-- progress:end -->"].join("\n");
}

// The audit totals of rust/PARITY.md.
export function auditTotals(audits, flags = new Map()) {
    const { headers, total } = auditCounts(audits, flags);
    const line = (label, c) => `| ${label} | ${c.open} | ${c.na} | ${c.closed} | ${closedShare(c)} |`;
    return ["<!-- audits:start -->",
        "| Declaration audits | Open | Not applicable | Closed | Closed of applicable |",
        "| --- | ---: | ---: | ---: | ---: |",
        line("Entries", total.row), line("Rust items", total.rust),
        line("JavaScript items", total.js), line("Tests", total.tests), "",
        `The ${headers.size} audits have ${total.entries} entries.`, coverage(audits),
        "<!-- audits:end -->"].join("\n");
}

// An area of the inventory reads Complete exactly when each of its headers
// has an audit without an open entry. headers lists the header paths of the
// area routing; counts comes from auditCounts.
export function checkCompleteAreas(inventory, headers, counts) {
    const byArea = new Map();
    for (const path of headers) {
        const area = sourceArea(path);
        byArea.set(area, [...(byArea.get(area) ?? []), path]);
    }
    for (const [area, { status }] of inventory) {
        if (status === "External") continue;
        const paths = byArea.get(area) ?? [];
        const unaudited = paths.filter(p => !counts.headers.has(p));
        const open = paths.filter(p => counts.headers.get(p)?.row.open);
        const done = paths.length > 0 && !unaudited.length && !open.length;
        if (status.startsWith("Complete ")) {
            assert.ok(done, `Area ${area} reads Complete with ${unaudited.length ? `no audit for ${unaudited[0]}` :
                open.length ? `open entries in ${open[0]}` : "no headers"}`);
        } else {
            assert.ok(!done, `Area ${area} has no open entry in its ${paths.length} headers: mark it Complete`);
        }
    }
}

// The open entries of the audits under a C++ folder (all when omitted), by
// folder, header and name, with the open columns of each; then the open
// entries of each folder. A folder matches on whole path segments.
export function openListing(audits, flags = new Map(), folder = "") {
    const base = folder.replace(/\/+$/, "");
    const inside = path => !base || path.startsWith(base + "/");
    const lines = [], perFolder = new Map();
    for (const [path, { rows }] of [...audits].sort(([a], [b]) => a < b ? -1 : a > b ? 1 : 0)) {
        if (!inside(path)) continue;
        const dir = path.slice(0, path.lastIndexOf("/"));
        const open = rows.map(row => [row, entryStates(row, flags.get(`${path}:${row[1]}`))])
            .filter(([, states]) => rowState(states) === "open");
        const counts = perFolder.get(dir) ?? { headers: 0, open: 0, entries: 0 };
        counts.entries += rows.length;
        perFolder.set(dir, counts);
        if (!open.length) continue;
        counts.headers++;
        counts.open += open.length;
        lines.push(`${path} (${open.length} of ${rows.length} open)`);
        for (const [[name, line], states] of open) {
            lines.push(`  ${line}\t${name}\topen: ${columns.filter((_, i) => states[i] === "open").join(" ")}`);
        }
    }
    assert.ok(perFolder.size, `No audited header under ${folder}`);
    lines.push("", "| C++ folder | Headers with open entries | Open entries | Entries |", "| --- | ---: | ---: | ---: |");
    let open = 0, entries = 0;
    for (const [dir, c] of perFolder) {
        lines.push(`| ${dir} | ${c.headers} | ${c.open} | ${c.entries} |`);
        open += c.open;
        entries += c.entries;
    }
    lines.push(`| **All** | ${[...perFolder.values()].reduce((n, c) => n + c.headers, 0)} | ${open} | ${entries} |`);
    return lines;
}

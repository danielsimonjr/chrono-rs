// Inventory rows, file rows and declaration audits of rust/PARITY.md.
import assert from "node:assert/strict";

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

// Count only source, interface and header files. Do not descend into a
// locally installed submodule or count generated build products.
const source = /\.(?:cpp|cxx|cc|c|mm|h|hpp|hh|hxx|inl|ipp|cuh?|i|h\.in)$/;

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
        for (const field of [rust, evidence]) {
            if (field.startsWith("missing")) continue;
            const paths = field.match(/rust\/(?:src|tests)\/[\w/]+\.(?:rs|mjs)/g);
            assert.ok(paths && paths.every(exists), `Check paths for ${name} in ${field}`);
        }
    }
    assert.ok(seen.size, "Empty declaration audit");
    return declarations;
}

// An implementation may share a value representation with another overload.
// Count gaps and missing evidence explicitly, without scoring parity.
export function reviewSummary(audits) {
    const lines = [
        "# C++ declaration reviews",
        "",
        "These counts cover only the entries in the linked audits. A header may",
        "declare more than one class. The thermal review covers the scalar element",
        "ChElementTetraCorot_4_P. A shared operation or a partial counterpart may",
        "stand in for several overloads. Read the evidence column for limitations.",
        "",
        "Each gap column counts entries marked `missing` in that field. They overlap.",
        "A gap can describe a C++ storage or lifetime interface. An entry without",
        "test evidence can still have an implementation. The last column counts",
        "entries whose test is marked `(not named)`: the test does not name the",
        "item, so it proves the item at most through other calls.",
        "`node rust/check-parity.mjs --rows` lists the entries that name an absent",
        "item or a test that never names the item.",
        "",
        "| Header | Reviewed | Rust gaps | JavaScript gaps | No test evidence | Test does not name it |",
        "| --- | ---: | ---: | ---: | ---: | ---: |",
    ];
    const total = [0, 0, 0, 0, 0];
    for (const [path, { file, rows }] of [...audits].sort(([a], [b]) => a < b ? -1 : a > b ? 1 : 0)) {
        const counts = [rows.length, ...[2, 3, 4].map(i => rows.filter(r => r[i].startsWith("missing")).length),
            rows.filter(r => !r[4].startsWith("missing") && r[4].includes(" (not named)")).length];
        counts.forEach((n, i) => total[i] += n);
        lines.push(`| [${path.split("/").at(-1)}](${file.split("/").at(-1)}) | ${counts.join(" | ")} |`);
    }
    lines.push(`| **All reviewed declarations** | ${total.join(" | ")} |`, "",
        "Run `node rust/check-parity.mjs --declarations > declarations.csv` to",
        "export all entries. Update the TSV files and run `node rust/check-parity.mjs --write`",
        "to regenerate this report. See [maintaining the inventory](../PARITY.md#maintaining-the-inventory)",
        "for the file and area tracking rules.", "");
    return lines.join("\n");
}

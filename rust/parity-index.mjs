// Join the compact file index to the authoritative area status in PARITY.md.
import assert from "node:assert/strict";

function target(cell, pattern, exists, area, expectedLabel) {
    if (cell === "—") return "";
    const match = /^\[([^\]]+)\]\(([^)]+)\)$/.exec(cell);
    assert.ok(match && pattern.test(match[2]), `Invalid source link for ${area} in ${cell}`);
    const [, label, link] = match;
    const path = link.startsWith("../") ? link.slice(3) : "rust/" + link;
    assert.ok(!path.split("/").includes("..") && exists(path), `Missing file for ${area} at ${path}`);
    assert.equal(label, expectedLabel ?? path.split("/").at(-1), `Incorrect label for ${path}`);
    return path;
}

export function sourceIndex(text, inventory, exists) {
    let track;
    const rows = new Map();
    const lines = text.split("\n").map(line => {
        if (line.startsWith("## ")) track = line.slice(3);
        if (!line.startsWith("| ") || !track || line.startsWith("| Area ") || line.startsWith("| ---")) return line;
        const cells = line.split("|").slice(1, -1).map(cell => cell.trim().split("<br>"));
        assert.ok(cells.length === 4 && cells.every(pair => pair.length === 2),
            `Malformed index entry in ${line}`);
        const [[area], [cpp, rust], [native, wasm], [next, check]] = cells;
        const item = inventory.get(area);
        assert.ok(item && item.track === track && !rows.has(area), `Unexpected or repeated area ${area} in ${track}`);
        const [status, priority = ""] = item.status.split(" ");
        const implemented = status === "Partial" || status === "Complete";
        const resolve = (cell, pattern, label) => target(cell, pattern, exists, area, label);
        const source = resolve(cpp, /^\.\.\/src\/[\w./+-]+$/);
        const implementation = resolve(rust, /^src\/[\w/]+\.rs$/);
        const nativeTest = resolve(native, /^(?:src|tests|examples)\/[\w/]+\.rs$/, "Native");
        const wasmTest = resolve(wasm, /^(?:tests|web)\/[\w/-]+\.[cm]js$/, "Wasm");
        const reference = resolve(next, /^(?:\.\.\/src\/[\w./+-]+|check-portable\.sh)$/);
        assert.ok(source && reference && check.trim(), `Missing source or proposed check for ${area}`);
        assert.equal(Boolean(implementation), implemented, `Check Rust coverage for ${area}`);
        if (!implemented) assert.ok(!nativeTest && !wasmTest, `Unexpected tests for ${area}`);
        rows.set(area, [priority, status, track, area, source, implementation, nativeTest, wasmTest, reference, check]);
        return line.replace(/<br>[^|]*\|/, `<br>${item.status} |`);
    });
    for (const area of inventory.keys()) assert.ok(rows.has(area), `Missing source index entry for ${area}`);
    return { text: lines.join("\n"), rows: [...rows.values()] };
}

export function csv(rows) {
    const header = ["Priority", "Status", "Track", "Area", "C++ source", "Rust source",
        "Native test", "Wasm test", "Next reference", "Proposed check"];
    return [header, ...rows].map(row => row.map(value =>
        '"' + value.replaceAll('"', '""') + '"').join(",")).join("\r\n") + "\r\n";
}

// The tables of vehicle-record.csv and tracked-record.csv (src/tests/rust/vehicle-record.h): rows of case, table, key and
// JSON value, and the leaves of a JSON document.
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";

// The C++ log prints violations with six significant digits.
const LOG_DIGITS = 1e-5;

export function leaves(path, value, out = []) {
    if (value !== null && typeof value === "object" && Object.keys(value).length > 0)
        for (const [k, v] of Object.entries(value)) leaves(`${path}/${k}`, v, out);
    else out.push([path, value]);
    return out;
}

// The largest difference of two leaves, at most `tolerance`; other values are equal.
export function difference(path, value, want, tolerance) {
    if (typeof want !== "number") {
        assert.deepEqual(value, want, path);
        return 0;
    }
    assert.ok(Math.abs(value - want) <= tolerance, `${path}: ${value} ${want}`);
    return Math.abs(value - want);
}

// Whether the violations agree with the numbers of a line of the C++ log.
export function logged(violations, line) {
    const want = line.trim().split(/\s+/).map(Number);
    return violations.length === want.length &&
        violations.every((v, i) => Math.abs(v - want[i]) <= LOG_DIGITS * Math.abs(want[i]));
}

export function readTable(url) {
    const table = readFileSync(url, "utf8").trim().split("\n").map(line => {
        const [, c, name, key, value] = /^(\d),(\w+),([^,]*),(.*)$/.exec(line);
        return { c: Number(c), name, key, value };
    });
    const rows = (c, name) => table.filter(r => r.c === c && r.name === name);
    return {
        rows,
        // The document of the table `in`.
        input(c) {     const root = {};
            for (const { key, value } of rows(c, "in")) {
                const path = key.slice(1).split("/");
                let at = root;
                path.forEach((k, i) => {
                    if (i === path.length - 1) at[k] = JSON.parse(value);
                    else at = at[k] ??= /^\d+$/.test(path[i + 1]) ? [] : {};
                });
            }
            return root;
        },
        // Every leaf of `value` against the table `out`, in order. Returns the largest difference of a number.
        compare(c, value, tolerance) {
            const found = leaves("", value), expected = rows(c, "out");
            assert.equal(found.length, expected.length);
            return Math.max(...found.map(([path, v], i) => {
                assert.equal(path, expected[i].key);
                return difference(path, v, JSON.parse(expected[i].value), tolerance);
            }));
        },
    };
}

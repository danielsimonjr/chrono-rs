#!/usr/bin/env bash
# Usage: bash archive-anchor.sh BUILD OUT [chrono_rs.wasm | JSON_DIRECTORY]
# Same 19 columns as archive-angle.sh, from C++ JSON reloaded before stepping.
set -euo pipefail
source "$(dirname "$0")/archive-angle.sh" "$@"
for id in {0..3}; do
    "$tmp/reference" anchor "$id" "$tmp/archive.json"
    sed 's/[[:blank:]]*$//' "$tmp/archive.json" > "$out/archive-anchor-$id.json"
    "$tmp/reference" run "$id" "$out/archive-anchor-$id.json"
done > "$out/cpp.csv"
awk -F, 'NF != 19 || tolower($0) ~ /nan|inf/ { exit 1 } END { if (NR != 120) exit 1 }' "$out/cpp.csv"
if [[ -n ${3:-} ]]; then
    if [[ -d $3 ]]; then
        rewritten=$(realpath "$3")
    else
        rewritten="$out/roundtrip"
        mkdir -p "$rewritten"
        node "$(dirname "$0")/../../../rust/tests/archive_anchor.mjs" "$3" "$out" "$rewritten"
    fi
    for id in {0..3}; do
        "$tmp/reference" run "$id" "$rewritten/archive-anchor-$id.json"
    done > "$out/roundtrip.csv"
    cmp "$out/cpp.csv" "$out/roundtrip.csv"
fi

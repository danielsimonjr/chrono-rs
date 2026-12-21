#!/usr/bin/env bash
# Usage: bash archive-restart.sh BUILD OUT [chrono_rs.wasm | JSON_DIRECTORY]
# Warm up each archive-angle system for 112 steps. Output ChArchiveOutJSON
# checkpoints archive-restart-{0..3}.json and uninterrupted steps 113..124
# in cpp.csv, with the same 19 columns as archive-angle.sh. Compare loading
# the raw C++ documents before and after correcting the speed offset.
set -euo pipefail
# Reuse the compiler, C++ scene definitions and temporary directory.
source "$(dirname "$0")/archive-angle.sh" "$@"
for id in {0..3}; do
    "$tmp/reference" save "$id" "$tmp/archive.json"
    sed 's/[[:blank:]]*$//' "$tmp/archive.json" > "$out/archive-angle-$id.json"
    "$tmp/reference" checkpoint "$id" "$out/archive-angle-$id.json" "$tmp/save.json"
    sed 's/[[:blank:]]*$//' "$tmp/save.json" > "$out/archive-restart-$id.json"
done > "$out/cpp.csv"

compare_resume() {
    local mode=$1
    # Only the second rotor of scene 2 is speed-driven. On a raw reload
    # its drift correction generates a spurious impulse. Its torque is
    # repeated on every body row. Check all angle motors normally.
    awk -F, -v mode="$mode" '
        NF != 19 || tolower($0) ~ /nan|inf/ { exit 1 }
        NR == FNR {
            if (mode != "again" || $2 > 118) {
                ++n
                for (i = 1; i <= NF; ++i) ref[n,i] = $i
            }
            next
        }
        {
            for (i = 1; i <= NF; ++i) {
                d = $i - ref[FNR,i]
                if (d < 0) d = -d
                if (mode == "raw" && $1 == 2 && (i == 19 || ($3 == 2 && i >= 5 && i <= 17))) {
                    if ($2 == 113 && i == 19) drift = d
                    continue
                }
                if (d > peak) peak = d
                if (d > 1e-10) {
                    print "C++ " mode " mismatch at row " FNR ", field " i ": " $i " vs " ref[FNR,i]
                    exit 1
                }
            }
        }
        END {
            if (n != (mode == "again" ? 60 : 120) || FNR != n) exit 1
            if (mode == "raw") {
                if (drift < 1) exit 1
                printf "C++ raw reload speed motor torque discrepancy %.8g N m\n", drift
            }
            printf "%s maximum checked error %.8g\n", mode, peak
        }
    ' "$out/cpp.csv" "$out/$mode.csv"
}

replay() {
    local id
    for id in {0..3}; do
        "$tmp/reference" "$1" "$id" "$2/archive-$3-$id.json"
    done > "$out/$1.csv"
    compare_resume "$1"
}
replay raw "$out" restart
replay corrected "$out" restart

if [[ -n ${3:-} ]]; then
    if [[ -d $3 ]]; then
        rewritten=$(realpath "$3")
    else
        rewritten="$out/roundtrip"
        mkdir -p "$rewritten"
        node "$(dirname "$0")/../../../rust/tests/archive_restart.mjs" "$3" "$out" "$rewritten"
    fi
    # Independently rewritten imports, saves from t=0 and second-generation saves.
    replay restart "$rewritten" restart
    replay live "$rewritten" live
    replay again "$rewritten" again
fi

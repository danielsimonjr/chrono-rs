#!/usr/bin/env bash
# Usage: bash archive-restart.sh BUILD OUT [chrono_rs.wasm | JSON_DIRECTORY]
# Warm up each archive-angle system for 112 steps. Output ChArchiveOutJSON
# checkpoints archive-restart-{0..3}.json and uninterrupted steps 113..124
# in cpp.csv, with the same 19 columns as archive-angle.sh. Compare loading
# the raw C++ documents before and after correcting the speed offset.
set -euo pipefail
if [[ ${1:-} == --anchors ]]; then
    shift
    mode=anchor
    model=archive-anchor
    snapshot=archive-anchor-restart
    test=archive_anchor_restart
else
    mode=save
    model=archive-angle
    snapshot=archive-restart
    test=archive_restart
fi
# Reuse the compiler, C++ scene definitions and temporary directory.
source "$(dirname "$0")/archive-angle.sh" "$@"
for id in {0..3}; do
    "$tmp/reference" "$mode" "$id" "$tmp/archive.json"
    sed 's/[[:blank:]]*$//' "$tmp/archive.json" > "$out/$model-$id.json"
    "$tmp/reference" checkpoint "$id" "$out/$model-$id.json" "$tmp/save.json"
    sed 's/[[:blank:]]*$//' "$tmp/save.json" > "$out/$snapshot-$id.json"
done > "$out/cpp.csv"

compare_resume() {
    local mode=$1
    # Scene 2 always has a speed motor. In the displaced profile scene 1
    # also uses speed, with the moving body first. Both lose their auxiliary
    # angle on a raw C++ reload. Check the other bodies and torques normally.
    awk -F, -v mode="$mode" -v model="$model" '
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
                if (mode == "raw" && model == "archive-anchor" && $1 == 1 &&
                        (i == 18 || ($3 == 0 && i >= 5 && i <= 17))) {
                    if ($2 == 113 && i == 18) tilted = d
                    continue
                }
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
                if (model == "archive-anchor") {
                    if (tilted < 1) exit 1
                    printf "C++ raw reload tilted motor torque discrepancy %.8g N m\n", tilted
                }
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
        "$tmp/reference" "$1" "$id" "$2/$3-$id.json"
    done > "$out/$1.csv"
    compare_resume "$1"
}
replay raw "$out" "$snapshot"
replay corrected "$out" "$snapshot"

if [[ -n ${3:-} ]]; then
    if [[ -d $3 ]]; then
        rewritten=$(realpath "$3")
    else
        rewritten="$out/roundtrip"
        mkdir -p "$rewritten"
        node "$(dirname "$0")/../../../rust/tests/$test.mjs" "$3" "$out" "$rewritten"
    fi
    # Independently rewritten imports, saves from t=0 and second-generation saves.
    replay restart "$rewritten" archive-restart
    replay live "$rewritten" archive-live
    replay again "$rewritten" archive-again
fi

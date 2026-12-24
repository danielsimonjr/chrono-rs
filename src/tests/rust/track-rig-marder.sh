#!/usr/bin/env bash
# Usage: bash track-rig-marder.sh BUILD OUT [ITERATIONS]
# (shared Chrono_core and Chrono_vehicle)
# The rig of track-rig-dynamics.sh on the Marder left assembly (assembly_sp_joints_shafts_0.json: 77 single-pin
# shoes, six suspensions, three rollers and a TrackBrakeShafts, whose shaft and open clutch add two rows). Three
# steps of 2 ms from Initialize with the contacts of each step and 30 iterations of ChSolverBB. The data driver
# reads the M113 table with its fifth post repeated for the sixth: the table must have one column per post.
# The records are those of track-rig-dynamics.sh.
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
repo=$(cd "$here/../../.." && pwd)
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
awk 'NF == 7 { print $1, $2, $3, $4, $5, $6, $6, $7 }' "$repo/data/vehicle/M113/test_rig/TTR_inputs.dat" > "$out/inputs.dat"
STEPS=3 CONTACT_STEPS="0 1 2" INPUTS="$out/inputs.dat" \
    ASSEMBLY=Marder/track_assembly/assembly_sp_joints_shafts_0.json \
    bash "$here/track-rig-dynamics.sh" "$1" "$2" "${3:-30}"

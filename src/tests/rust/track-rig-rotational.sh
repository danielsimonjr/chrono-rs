#!/usr/bin/env bash
# Usage: bash track-rig-rotational.sh BUILD OUT [ITERATIONS]
# (shared Chrono_core and Chrono_vehicle)
# The rig of track-rig-dynamics.sh on rust/tests/track-rig-rotational.json: the M113 single-pin left assembly
# with its five suspensions replaced by rotational damper suspensions (track-rig-rotational-suspension.json,
# RotationalDamperSuspension: the arm, torsion spring and preload of the M113 translational suspension, no
# spring damping, and a ChLinkRSDA shock of 5e3 N m s/rad about the arm axis on the suspensions with a
# shock). Three steps of 2 ms from Initialize with the contacts of each step. The records are those of
# track-rig-dynamics.sh.
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
repo=$(cd "$here/../../.." && pwd)
STEPS=3 CONTACT_STEPS="0 1 2" ASSEMBLY="$repo/rust/tests/track-rig-rotational.json" \
    bash "$here/track-rig-dynamics.sh" "$@"

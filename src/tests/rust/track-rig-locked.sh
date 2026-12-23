#!/usr/bin/env bash
# Usage: bash track-rig-locked.sh BUILD OUT [ITERATIONS]
# (shared Chrono_core and Chrono_vehicle)
# The rig of track-rig-dynamics.sh on rust/tests/track-rig-locked.json: the M113 single-pin left assembly with
# the arm of its third suspension locked ("Lock Arm": the ChJoint of type LOCK, a ChLinkLockLock at the chassis
# pin, in place of the revolute; the torsion spring stays). Three steps of 2 ms from Initialize with the
# contacts of each step. The records are those of track-rig-dynamics.sh.
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
repo=$(cd "$here/../../.." && pwd)
STEPS=3 CONTACT_STEPS="0 1 2" ASSEMBLY="$repo/rust/tests/track-rig-locked.json" \
    bash "$here/track-rig-dynamics.sh" "$@"

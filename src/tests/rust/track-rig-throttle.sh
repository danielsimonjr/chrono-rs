#!/usr/bin/env bash
# Usage: bash track-rig-throttle.sh BUILD OUT [ITERATIONS]
# (shared Chrono_core and Chrono_vehicle)
# The rig of track-rig-dynamics.sh on the M113 single-pin left assembly without the displacement delay
# (DELAY=0) and with the driver table rust/tests/track-rig-throttle.dat (throttle 0.6 to 1, posts 1, 3 and 4
# moving), so that the axle load (throttle times the maximum torque of 5000 N m) and the post setpoints act from
# the first step on. Three steps of 2 ms from Initialize with the contacts of each step. The records are those
# of track-rig-dynamics.sh.
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
repo=$(cd "$here/../../.." && pwd)
DELAY=0 INPUTS="$repo/rust/tests/track-rig-throttle.dat" STEPS=3 CONTACT_STEPS="0 1 2" \
    bash "$here/track-rig-dynamics.sh" "$@"

#!/usr/bin/env bash
# Usage: bash track-rig-rollers.sh BUILD OUT [ITERATIONS]
# (shared Chrono_core and Chrono_vehicle)
# The rig of track-rig-dynamics.sh on rust/tests/track-rig-rollers.json: the M113 single-pin left assembly
# with two Marder rollers (Marder/roller/roller.json, the width and gap of the M113 road wheel) on the chassis
# (ChTrackAssembly.h:57, :81, :138), midway between road wheels 2 and 3 and between 4 and 5, 2 mm into the
# upper run of the chain. Three steps of 2 ms from Initialize with the contacts of each step. The records are
# those of track-rig-dynamics.sh.
#
# The Marder assemblies have rollers too, but their chain starts with the last road wheel 7.8 cm inside a
# shoe. On that state ChSolverBB stops with an error of 0.41 after 20,000 iterations, the compiled NSC rig
# with steps of 2 ms diverges within 30 steps, and one unit in the last place on one arm moves the compiled
# step 0 by 8.2e-7 m/s and step 2 by 0.53 m/s.
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
repo=$(cd "$here/../../.." && pwd)
STEPS=3 CONTACT_STEPS="0 1 2" ASSEMBLY="$repo/rust/tests/track-rig-rollers.json" \
    bash "$here/track-rig-dynamics.sh" "$@"

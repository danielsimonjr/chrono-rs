#!/usr/bin/env bash
# Usage: bash track-rig-distance.sh BUILD OUT [ITERATIONS]
# (shared Chrono_core and Chrono_vehicle)
# The rig of track-rig-dynamics.sh on the M113_RS single-pin left assembly with a distance idler
# (M113_TrackAssemblySinglePin_Distance_Left.json, ChDistanceIdler: the carrier on a revolute to the chassis
# and a ChLinkLockLinActuator from the last suspension arm to the carrier, ramping the distance of its points
# to 0.35 m in 0.3 s). Three steps of 2 ms from Initialize with the contacts of each step. The records are
# those of track-rig-dynamics.sh; record 2 holds the marker distance of the actuator, its rate and the X force
# of the reaction on marker 2. ChDistanceIdler::Construct leaves the actuator offset at its default of 0.1 m.
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
STEPS=3 CONTACT_STEPS="0 1 2" ASSEMBLY=M113_RS/track_assembly/M113_TrackAssemblySinglePin_Distance_Left.json \
    bash "$here/track-rig-dynamics.sh" "$@"

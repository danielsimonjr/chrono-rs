#!/usr/bin/env bash
# Usage: bash track-rig-double.sh BUILD OUT [ITERATIONS]
# (shared Chrono_core and Chrono_vehicle)
# The rig of track-rig-dynamics.sh on the M113 double-pin left assembly
# (M113_TrackAssemblyDoublePin_Left.json: 63 shoes with one connector each, a spherical and a universal joint on
# shoe 0, revolutes on the others, and a ChLinkRSDA of 1000 N m/rad and 10 N m s/rad at every pin). Three steps
# of 2 ms from Initialize with the contacts of each step (sprocket against connectors, and Bullet contacts of the
# shoes), and the inertia properties of every part. The records are those of track-rig-dynamics.sh.
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
LEGACY_DOUBLE_PIN=1 STEPS=3 CONTACT_STEPS="0 1 2" INERTIA=1 ASSEMBLY=M113/track_assembly/M113_TrackAssemblyDoublePin_Left.json \
    bash "$here/track-rig-dynamics.sh" "$1" "$2" "${3:-60}"

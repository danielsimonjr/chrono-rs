#!/usr/bin/env bash
# Usage: bash track-rig-double-two.sh BUILD OUT
# (shared Chrono_core and Chrono_vehicle)
# The rig of track-rig-dynamics.sh on rust/tests/track-rig-double-two.json: the M113 double-pin left assembly with
# two connectors per shoe (track-rig-double-two-shoe.json), a ChLoadBodyBodyBushingGeneric at each of its 252 pins
# and a ChLinkRSDA beside each. ChSolverBB, which ChTrackTestRig keeps, throws for the stiffness matrices of the
# bushings, so ChSolverSparseLU solves the steps, without a collision system. Four steps of 2 ms from Initialize,
# the inertia properties of every part and the tension of every shoe. The records are those of
# track-rig-dynamics.sh.
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
repo=$(cd "$here/../../.." && pwd)
STEPS=4 INERTIA=1 TENSION=1 SOLVER=lu COLLISION=0 ASSEMBLY="$repo/rust/tests/track-rig-double-two.json" \
    bash "$here/track-rig-dynamics.sh" "$@"

#!/usr/bin/env bash
# Usage: bash track-rig-band.sh BUILD OUT
# (shared Chrono_core and Chrono_vehicle)
# The rig of track-rig-dynamics.sh on the M113 band bushing left assembly (M113_TrackAssemblyBandBushing_Left.json:
# 105 shoes, each a tread body and one web segment joined by a ChLoadBodyBodyBushingGeneric at each pin). ChSolverBB
# throws for the stiffness matrices of the bushings, so ChSolverSparseLU solves the steps, without a collision
# system. The first tread (body 14) and the web segment of shoe 51 (body 117) start with a velocity, so that the belt
# whips and its bushings carry load. Four steps of 2 ms from Initialize, the inertia properties of every part and the tension of every shoe.
# The records are those of track-rig-dynamics.sh.
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
KICK="14 0.5 0.2 -1 1 -20 0.5 117 -0.3 0.1 2 -2 15 1" \
    STEPS=4 INERTIA=1 TENSION=1 SOLVER=lu COLLISION=0 \
    ASSEMBLY=M113/track_assembly/M113_TrackAssemblyBandBushing_Left.json \
    bash "$here/track-rig-dynamics.sh" "$@"

#!/usr/bin/env bash
# Usage: bash track-rig-moving.sh BUILD OUT [ITERATIONS]
# (shared Chrono_core and Chrono_vehicle)
# The rig of track-rig-dynamics.sh advanced four steps of 2 ms, with the contacts of every step: the state
# after Initialize, then the bodies, the inputs and the contacts of steps 0 to 3. Shoes bounce in step 3,
# so the minimum bounce speed (0.15 m/s, set by track-rig-dynamics.sh) decides it. Steps 1 and 2 start
# from a moving state (sprocket, wheels, idler carrier and shoes in motion, posts on the ride-height ramp,
# shoes that bounce on the wheels), so the damping, restitution, gyroscopic and joint-orientation terms
# take part. The records are those of track-rig-dynamics.sh.
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
STEPS=4 CONTACT_STEPS="0 1 2 3" bash "$here/track-rig-dynamics.sh" "$@"

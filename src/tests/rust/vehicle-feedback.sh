#!/usr/bin/env bash
# Usage: bash vehicle-feedback.sh BUILD OUT (shared Chrono_core).
# The reduced HMMWV with Fiala tires follows a short two-sided bend via
# ChPathSteeringControllerPID. The speed, acceleration, angle and steering
# rate filters follow demo_VEH_Controller_DLC at the bench timestep.
# OUT/cpp.csv, 640 x 35, no header:
# step, post time, current input, next input, lateral error, derivative,
# integral, raw next signal, sentinel XYZ, target XYZ, speed, lateral
# acceleration at REF - half wheelbase, running speed, filtered acceleration,
# steering wheel degrees and degrees/s, post rack displacement, post yaw,
# post yaw rate, and pre-step tire forces XYZ in FL FR RL RR order.
set -euo pipefail
exec bash "$(dirname "$0")/vehicle-steering.sh" "${1:?Provide Chrono_core build}" "${2:?Provide output directory}" --feedback

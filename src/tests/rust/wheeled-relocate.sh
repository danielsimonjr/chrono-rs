#!/usr/bin/env bash
# Usage: bash wheeled-relocate.sh BUILD OUT (shared Chrono_core and Chrono_vehicle)
# ChVehicle::Relocate on the JSON HMMWV of wheeled-sync.sh (HMMWV_Vehicle_4WD.json, HMMWV_EngineShafts.json and
# HMMWV_AutomaticTransmissionShafts.json in a ChPowertrainAssembly, HMMWV_TMeasyTire.json, a flat RigidTerrain patch,
# the ChVehicle default solver), stepped by WheeledVehicle::Synchronize and Advance in steps of 1 ms from rest at
# (0, 0, 0.5) for 1.5 s with throttle 0.5 and steering 0.3 from 0.3 s (time t in s, read as ChSystem::GetChTime gives
# it). At the first step with t >= 0.8, before Synchronize, Relocate((10, -5), 1) puts the reference frame at x 10 m,
# y -5 m with yaw 1 rad and turns every vehicle body and its velocities with it.
# The solver takes 4096 sweeps from 0.3 s to 0.4 s, where the steering jumps, and its default of 150 otherwise.
# OUT/relocate.csv, headerless, 17 significant digits, one row every 20 steps, at step 0 and right after the
# relocation (step -1):
#   step, time, chassis reference position xyz, reference quaternion e0 e1 e2 e3, GetSpeed, spindle omegas FL FR RL
#   RR, chassis COM velocity xyz in world axes.
# BUILD OUT --windows [149 150 151 4096] writes constant-sweep runs with step 800 recorded before
# relocation and step -1 after. The 150 and 4096 runs include full restart, constraint and tire data.
# BUILD OUT --refresh 4096 explicitly updates links after Synchronize and before the first solve after the move.
# See rust/tests/wheeled-windows.md for column definitions.
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
if (($# == 2)); then set -- "$@" mixed; fi
exec bash "$here/wheeled-sync.sh" "$@"

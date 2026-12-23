#!/usr/bin/env bash
# Usage: bash track-rig-inertia.sh BUILD OUT [ITERATIONS]
# (shared Chrono_core and Chrono_vehicle)
# ChPart::GetMass, GetTransform, GetCOMFrame and GetInertia of every part of the track assembly of the rig of
# track-rig-dynamics.sh after Initialize (INERTIA=1), for four assemblies: 0 the M113 single-pin left assembly,
# 1 the M113_RS assembly with a distance idler, 2 rust/tests/track-rig-rotational.json (rotational damper
# suspensions) and 3 rust/tests/track-rig-rollers.json (two rollers).
# Headerless cpp.csv: the assembly index, then the record 5 of track-rig-dynamics.sh without its kind and step:
#   case, part kind, index, mass, transform position xyz and rotation wxyz, COM frame position xyz and rotation
#   wxyz, inertia (row-major 3x3).
# Part kinds: 0 sprocket, 1 brake, 2 idler, 3 idler wheel, 4 suspension, 5 road wheel, 6 roller, 7 shoe,
# 8 track assembly.
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
repo=$(cd "$here/../../.." && pwd)
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
shift 2
assemblies=(M113/track_assembly/M113_TrackAssemblySinglePin_Left.json
    M113_RS/track_assembly/M113_TrackAssemblySinglePin_Distance_Left.json
    "$repo/rust/tests/track-rig-rotational.json" "$repo/rust/tests/track-rig-rollers.json")
: > "$out/cpp.csv"
for i in "${!assemblies[@]}"; do
    INERTIA=1 STEPS=0 ASSEMBLY="${assemblies[$i]}" bash "$here/track-rig-dynamics.sh" "$build" "$out/case$i" "$@"
    grep '^5,' "$out/case$i/cpp.csv" | cut -d, -f3- | sed "s/^/$i,/" >> "$out/cpp.csv"
done

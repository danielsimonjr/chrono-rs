#!/usr/bin/env bash
# ParseJSON of chrono_dem/utils/ChDemJsonParser.h on the five settings files of data/dem and four more files:
# comments and members of the wrong type, every enumeration name, an unknown name, and a negative psi_T.
# Run: dem-json.sh BUILD OUT   (BUILD is unused; the header needs only rapidjson and ChDemDefines.h)
# One row per file, from a value-initialized ChDemSimulationParameters:
#   file, return value, sphere_radius, sphere_density, box_X, box_Y, box_Z, time_integrator, step_size, time_end,
#   grav_X, grav_Y, grav_Z, normalStiff S2S S2W S2M, normalDamp S2S S2W S2M, tangentDamp S2S S2W S2M,
#   tangentStiff S2S S2W S2M, friction_mode, static_friction S2S S2W S2M, rolling_mode, rolling_friction S2S S2W S2M,
#   cohesion_ratio, adhesion_ratio_s2w, adhesion_ratio_s2m, verbose, run_mode, psi_T, psi_L, psi_R,
#   length of output_dir, length of checkpoint_file, write_mode
# Enumerations are their C++ values. A false return keeps the members that the C++ wrote before the bad one.
set -euo pipefail
root=$(cd "$(dirname "$0")/../../.." && pwd)
out=${2:?Provide the output directory}
mkdir -p "$out"
tmp=$(mktemp -d "${TMPDIR:-/tmp}/dem-json.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cp "$root"/data/dem/{ballCosim,fixedTerrain,mixer,movingBoundary,repose}.json "$tmp/"
cat > "$tmp/edge.json" <<'JSON'
{
  // A comment, then members of the wrong type that ParseJSON skips.
  "sphere_radius": "1", "box_X": [1], "psi_T": 2.5, "psi_L": 3000000000, "cohesion_ratio": null,
  /* block */ "sphere_density": 0.1, "grav_Z": -9.81, "psi_R": 0.3333333333333333,
  "time_integrator": "chung", "friction_mode": "single_step", "rolling_mode": "schwartz",
  "run_mode": "one_step", "write_mode": "hdf5", "output_dir": "out", "checkpoint_file": "c.dat",
  "normalStiffS2M": 1.2345678901234567e9, "tangentDampS2W": 0.1, "verbose": 7
}
JSON
cat > "$tmp/modes.json" <<'JSON'
{"time_integrator": "centered_difference", "friction_mode": "frictionless", "rolling_mode": "no_resistance",
 "run_mode": "frictionless", "write_mode": "none", "psi_T": 16, "psi_L": 0, "verbose": -1, "step_size": 2e-6}
JSON
cat > "$tmp/unknown.json" <<'JSON'
{"sphere_radius": 2, "time_integrator": "extended_taylor", "friction_mode": "two_step", "step_size": 1}
JSON
cat > "$tmp/negative.json" <<'JSON'
{"sphere_radius": 3, "psi_T": -1, "write_mode": "binary", "time_integrator": "forward_euler"}
JSON
cat > "$tmp/main.cpp" <<'CPP'
#include <cstdio>
#include "chrono_dem/utils/ChDemJsonParser.h"
using namespace chrono::dem;
int main(int argc, char** argv) {
    const char* files[] = {"ballCosim", "fixedTerrain", "mixer", "movingBoundary", "repose",
                           "edge", "modes", "unknown", "negative"};
    FILE* out = std::fopen(argv[2], "w");
    for (int i = 0; i < 9; i++) {
        ChDemSimulationParameters p{};
        std::streambuf* old = std::cout.rdbuf(nullptr);
        bool ok = ParseJSON(std::string(argv[1]) + "/" + files[i] + ".json", p, false);
        std::cout.rdbuf(old);
        double v[] = {double(ok), p.sphere_radius, p.sphere_density, p.box_X, p.box_Y, p.box_Z,
                      double(int(p.time_integrator)), p.step_size, p.time_end, p.grav_X, p.grav_Y, p.grav_Z,
                      p.normalStiffS2S, p.normalStiffS2W, p.normalStiffS2M, p.normalDampS2S, p.normalDampS2W,
                      p.normalDampS2M, p.tangentDampS2S, p.tangentDampS2W, p.tangentDampS2M, p.tangentStiffS2S,
                      p.tangentStiffS2W, p.tangentStiffS2M, double(int(p.friction_mode)), p.static_friction_coeffS2S,
                      p.static_friction_coeffS2W, p.static_friction_coeffS2M, double(int(p.rolling_mode)),
                      p.rolling_friction_coeffS2S, p.rolling_friction_coeffS2W, p.rolling_friction_coeffS2M,
                      p.cohesion_ratio, p.adhesion_ratio_s2w, p.adhesion_ratio_s2m, double(int(p.verbose)),
                      double(int(p.run_mode)), double(p.psi_T), double(p.psi_L), p.psi_R,
                      double(p.output_dir.size()), double(p.checkpoint_file.size()), double(int(p.write_mode))};
        std::fprintf(out, "%d", i);
        for (double x : v) std::fprintf(out, ",%.17g", x);
        std::fprintf(out, "\n");
    }
    std::fclose(out);
}
CPP
"${CXX:-g++}" -std=c++17 -O2 -g0 -DNDEBUG -I"$root/src" "$tmp/main.cpp" -o "$tmp/main"
"$tmp/main" "$tmp" "$out/dem-json.csv"

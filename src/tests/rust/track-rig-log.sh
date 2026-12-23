#!/usr/bin/env bash
# Usage: bash track-rig-log.sh BUILD OUT
# (shared Chrono_core and Chrono_vehicle)
# The log of the real ChTrackTestRigDataDriver: the M113 driver table (data/vehicle/M113/test_rig/TTR_inputs.dat)
# for five posts with a delay of 0.02 s, LogInit, then Synchronize and Log at times before the delay, on the
# table, at a value with seven or more significant digits and after the last row. OUT/log.txt is the file that
# LogInit and Log write: the header, then per time the time, each displacement and the throttle in the default
# C++ stream format. The members are protected and private: -fno-access-control reads them.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
here=$(cd "$(dirname "$0")" && pwd)
repo=$(cd "$here/../../.." && pwd)
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
abi=${CH_REF_ABI_FLAGS:-}
cat > "$out/log.cpp" <<'CPP'
#include <cstdlib>
#include <vector>
#include "chrono_vehicle/tracked_vehicle/test_rig/ChTrackTestRigDataDriver.h"

using namespace chrono::vehicle;

int main(int argc, char** argv) {
    ChTrackTestRigDataDriver driver(argv[1]);
    driver.SetTimeDelay(0.02);
    driver.Initialize(5, std::vector<double>{0, -0.7, -1.3, -2.0, -2.6});
    driver.LogInit(argv[2]);
    for (double t : {0.0, 0.01, 0.02, 0.0213, 0.05, 0.1234567, 0.4, 1.0, 2.5, 5.0, 5.02, 7.0}) {
        driver.Synchronize(t);
        driver.Log(t);
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG $abi -fno-access-control -I"$root/src" -I"$build" -isystem "$eigen" "$out/log.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o "$out/log"
"$out/log" "$repo/data/vehicle/M113/test_rig/TTR_inputs.dat" "$out/log.txt"

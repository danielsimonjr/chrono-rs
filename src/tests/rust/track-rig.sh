#!/usr/bin/env bash
# Usage: bash track-rig.sh BUILD OUT (shared Chrono_core and Chrono_vehicle)
# Run the real ChTrackTestRigDataDriver and ChTrackTestRigRoadDriver on the M113 and M113_RS rig files.
# Each row is one call of Synchronize on a driver, in call order. A driver lives from its first row to its last.
# Headerless cpp.csv:
#   data driver: 0, file, posts, delay, then the driver numbers.
#   road driver: 1, file, posts, speed, delay, then the driver numbers.
#   driver numbers: time, started flag, ended flag, throttle, the displacement of each post, the speed of each post.
# The two drivers declare Initialize and Synchronize private. The friend class ChTrackTestRig of the base class
# reaches them through a reference to the base class; this file defines a class of that name with the
# same three static calls that ChTrackTestRig makes.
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
cat > "$out/rig.cpp" <<'CPP'
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/tracked_vehicle/test_rig/ChTrackTestRigDataDriver.h"
#include "chrono_vehicle/tracked_vehicle/test_rig/ChTrackTestRigRoadDriver.h"

namespace chrono {
namespace vehicle {
class ChTrackTestRig {
  public:
    static void Init(ChTrackTestRigDriver& d, size_t n, const std::vector<double>& l) { d.Initialize(n, l); }
    static void Sync(ChTrackTestRigDriver& d, double t) { d.Synchronize(t); }
    static void Delay(ChTrackTestRigDriver& d, double s) { d.SetTimeDelay(s); }
};
}  // namespace vehicle
}  // namespace chrono

using namespace chrono;
using namespace chrono::vehicle;

static std::ofstream csv;

static void Row(ChTrackTestRigDriver& d, size_t posts, double time) {
    ChTrackTestRig::Sync(d, time);
    csv << ',' << time << ',' << int(d.Started()) << ',' << int(d.Ended()) << ',' << d.GetThrottle();
    for (size_t i = 0; i < posts; i++) csv << ',' << d.GetDisplacement(int(i));
    for (size_t i = 0; i < posts; i++) csv << ',' << d.GetDisplacementSpeed(int(i));
    csv << '\n';
}

static size_t Posts(const std::string& path) {
    std::ifstream f(path);
    std::string line;
    std::getline(f, line);
    std::istringstream s(line);
    double v;
    size_t n = 0;
    while (s >> v) n++;
    return n;
}

int main(int argc, char** argv) {
    if (argc < 3) throw std::runtime_error("usage: rig CSV DATA_ROOT");
    csv.open(argv[1]);
    csv << std::setprecision(17);
    SetVehicleDataPath(std::string(argv[2]) + "/vehicle/");
    const std::vector<std::string> inputs = {"M113/test_rig/TTR_inputs.dat", "M113/test_rig/TTR_inputs2.dat",
                                             "M113_RS/test_rig/TTR_inputs.dat", "M113_RS/test_rig/TTR_inputs2.dat"};
    const std::vector<std::string> roads = {"M113/test_rig/TTR_road.dat", "M113_RS/test_rig/TTR_road.dat"};
    // Times in call order. The last time goes back to a time before the end: the flag stays set.
    const std::vector<double> data_times = {-0.5, 0.0, 0.05, 0.1, 0.105263, 0.3, 0.7, 1.234, 1.9, 2.0, 3.0,
                                            4.0, 4.9, 4.99, 5.0, 5.01, 5.5, 10.0, 0.3, 0.0};
    const std::vector<double> road_times = {-1, 0, 0.5, 1, 1.4, 1.5, 2, 2.5, 3, 3.5, 4, 5, 6, 8, 12, 0.5};
    const std::vector<double> locations = {0.655, 1.322, 1.989, 2.656, 3.322};
    for (size_t f = 0; f < inputs.size(); f++) {
        const std::string path = GetVehicleDataFile(inputs[f]);
        const size_t posts = Posts(path) - 2;
        for (double delay : {0.0, 0.5}) {
            ChTrackTestRigDataDriver d(path);
            ChTrackTestRig::Init(d, posts, std::vector<double>(posts, 0.0));
            ChTrackTestRig::Delay(d, delay);
            for (double t : data_times) {
                csv << 0 << ',' << f << ',' << posts << ',' << delay;
                Row(d, posts, t);
            }
        }
    }
    for (size_t f = 0; f < roads.size(); f++) {
        const std::string path = GetVehicleDataFile(roads[f]);
        for (double speed : {1.0, 2.5, -1.0}) {
            for (double delay : {0.0, 1.0}) {
                ChTrackTestRigRoadDriver d(path, speed);
                ChTrackTestRig::Init(d, locations.size(), locations);
                ChTrackTestRig::Delay(d, delay);
                for (double t : road_times) {
                    csv << 1 << ',' << f << ',' << locations.size() << ',' << speed << ',' << delay;
                    Row(d, locations.size(), t);
                }
            }
        }
    }
}
CPP
mkdir -p "$out/chrono_vehicle"
sed '/^@CHRONO_/d' "$root/src/chrono_vehicle/ChConfigVehicle.h.in" > "$out/chrono_vehicle/ChConfigVehicle.h"
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG $abi -ffunction-sections -fdata-sections -I"$root/src" -I"$here" \
    -I"$root/src/chrono/collision/bullet" -I"$build" -I"$out" -isystem "$eigen" "$out/rig.cpp" \
    "$root/src/chrono_vehicle/ChWorldFrame.cpp" -Wl,--gc-sections -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o "$out/rig"
"$out/rig" "$out/cpp.csv" "$repo/data" > "$out/log.txt"

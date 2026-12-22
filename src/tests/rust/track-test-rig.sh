#!/usr/bin/env bash
# Usage: bash track-test-rig.sh BUILD OUT (shared Chrono_core and Chrono_vehicle)
# Build the real ChTrackTestRig from M113 track assembly files and advance it, with its full dynamics, for a
# number of steps. Members that the rig keeps private are read with -fno-access-control.
# Headerless cpp.csv, one record per line, the kind first:
#   0, case, file, create track flag, driver (0 data, 1 interactive, 2 road), ride height, limit, delay, max torque,
#      step, road speed, post count, displacement offset, ride height of post 0, post radius, then per post the position xyz
#      and the driver location.
#   1, case, step, time before the step, throttle input, axle load, then per post the displacement input, the
#      actuator setpoint and its rate (GetDer of the setpoint function).
# Cases: 0 single-pin left with a track, data driver, ride height and delay; 1 double-pin right without a track,
# interactive driver, no ride height and no delay; 2 single-pin right without a track, interactive driver with a
# throttle during the delay; 3 M113_RS single-pin left with the distance idler, whose sprocket is behind the idler, with a track and the
# road driver.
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
#include <string>
#include <vector>
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/tracked_vehicle/test_rig/ChTrackTestRig.h"
#include "chrono_vehicle/tracked_vehicle/test_rig/ChTrackTestRigDataDriver.h"
#include "chrono_vehicle/tracked_vehicle/test_rig/ChTrackTestRigInteractiveDriver.h"
#include "chrono_vehicle/tracked_vehicle/test_rig/ChTrackTestRigRoadDriver.h"

using namespace chrono;
using namespace chrono::vehicle;

struct Case {
    std::string file;
    bool track;
    int driver;
    double ride, limit, delay, torque, step, speed;
    int steps;
};

int main(int argc, char** argv) {
    std::ofstream csv(argv[1]);
    csv << std::setprecision(17);
    SetVehicleDataPath(std::string(argv[2]) + "/vehicle/");
    const std::vector<Case> cases = {
        {"M113/track_assembly/M113_TrackAssemblySinglePin_Left.json", true, 0, 0.55, 0.15, 0.02, 5000, 2e-3, 0, 16},
        {"M113/track_assembly/M113_TrackAssemblyDoublePin_Right.json", false, 1, -1, 0.1, 0, 3000, 1e-3, 0, 6},
        {"M113/track_assembly/M113_TrackAssemblySinglePin_Right.json", false, 1, 0.6, 0.2, 0.01, 4000, 2.5e-3, 0, 8},
        {"M113_RS/track_assembly/M113_TrackAssemblySinglePin_Distance_Left.json", true, 2, 0.5, 0.1, 0.004, 2000, 2e-3, 300, 12},
    };
    for (size_t k = 0; k < cases.size(); k++) {
        const auto& c = cases[k];
        ChTrackTestRig rig(GetVehicleDataFile(c.file), c.track, ChContactMethod::NSC);
        std::shared_ptr<ChTrackTestRigDriver> driver;
        std::shared_ptr<ChTrackTestRigInteractiveDriver> keys;
        if (c.driver == 0) {
            driver = chrono_types::make_shared<ChTrackTestRigDataDriver>(GetVehicleDataFile("M113/test_rig/TTR_inputs.dat"));
        } else if (c.driver == 1) {
            keys = chrono_types::make_shared<ChTrackTestRigInteractiveDriver>();
            driver = keys;
        } else {
            driver = chrono_types::make_shared<ChTrackTestRigRoadDriver>(
                GetVehicleDataFile("M113_RS/test_rig/TTR_road.dat"), c.speed);
        }
        rig.SetDriver(driver);
        rig.SetInitialRideHeight(c.ride);
        rig.SetDisplacementLimit(c.limit);
        rig.SetDisplacementDelay(c.delay);
        rig.SetMaxTorque(c.torque);
        rig.Initialize();
        if (keys) {
            for (int i = 0; i < 10; i++) keys->IncreaseThrottle();
            for (int i = 0; i < 25; i++) keys->IncreasePost();
            keys->NextPost();
            for (int i = 0; i < 40; i++) keys->DecreasePost();
        }
        const size_t n = rig.m_post.size();
        csv << 0 << ',' << k << ',' << k << ',' << int(c.track) << ',' << c.driver << ',' << c.ride << ',' << c.limit
            << ',' << c.delay << ',' << c.torque << ',' << c.step << ',' << c.speed << ',' << n << ',' << rig.m_displ_offset << ','
            << rig.GetRideHeight() << ',' << rig.m_post_radius;
        for (size_t i = 0; i < n; i++) {
            const auto p = rig.m_post[i]->GetPos();
            csv << ',' << p.x() << ',' << p.y() << ',' << p.z() << ',' << driver->m_locations[i];
        }
        csv << '\n';
        for (int s = 0; s < c.steps; s++) {
            const double time = rig.GetChTime();
            rig.Advance(c.step);
            csv << 1 << ',' << k << ',' << s << ',' << time << ',' << rig.GetThrottleInput() << ','
                << rig.GetTrackAssembly()->GetSprocket()->GetAxle()->GetAppliedLoad();
            for (size_t i = 0; i < n; i++)
                csv << ',' << rig.GetDisplacementInput(int(i)) << ',' << rig.GetActuatorDisp(int(i)) << ','
                    << rig.m_post_linact[i]->GetMotionFunction()->GetDer(rig.GetChTime());
            csv << std::endl;
        }
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG $abi -fno-access-control -I"$root/src" -I"$here" -I"$build" \
    -I"$root/src/chrono/collision/bullet" -isystem "$eigen" "$out/rig.cpp" -L"$build/lib" \
    -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o "$out/rig"
"$out/rig" "$out/cpp.csv" "$repo/data" > "$out/log.txt"

#!/usr/bin/env bash
# Usage: bash suspension-test-rig.sh BUILD OUT (shared Chrono_core and Chrono_vehicle)
# Build the real ChSuspensionTestRigPlatform and ChSuspensionTestRigPushrod from the rig files of data/vehicle, with
# the tires of demo_VEH_SuspensionTestRig, and advance each with its full dynamics. Members that the rig keeps private
# are read with -fno-access-control.
# Headerless cpp.csv, one record per line, the kind first:
#   0, case, rig (0 platform, 1 pushrod), axles, delay, limit, ride height, then per axle the offset, the tire radius,
#      the left and right spindle xyz, the left and right post xyz (platform) or rod xyz (pushrod), and the ride
#      height (GetRideHeight) at the start.
#   1, case, step, time before the step, then the driver steering before the step and per axle its left and right
#      displacement inputs and rates before the step, per axle the left and right spindle z and post (rod) z before the
#      step; then after the step the steering passed to the vehicle, per axle the left and right inputs kept by the
#      rig, and per axle GetActuatorDisp left and right, the rate of each setpoint (GetDer), the left and right spindle
#      z, GetWheelTravel left and right, the left and right post (platform) or spindle (pushrod) z, GetRideHeight, the
#      tire radius (GetRadius of wheel 0: the effective radius of a TMeasy tire), and the terrain height under the left
#      and right spindle.
# Cases: 0 HMMWV front platform, 1 HMMWV front pushrod, 2 MTV rear (two axles) platform, 3 generic front pushrod
# with an interactive driver and a key script, 4 UAZ front platform without a ride height (zero delay).
# Rows: every step up to 0.02 s, every step from 0.49 to 0.52 s, otherwise every 25th step.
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
#include <cmath>
#include <fstream>
#include <iomanip>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>
#include "chrono/core/ChDataPath.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/utils/ChVehicleUtilsJSON.h"
#include "chrono_vehicle/wheeled_vehicle/test_rig/ChSuspensionTestRig.h"
#include "chrono_vehicle/wheeled_vehicle/test_rig/ChSuspensionTestRigDataDriver.h"
#include "chrono_vehicle/wheeled_vehicle/test_rig/ChSuspensionTestRigInteractiveDriver.h"

using namespace chrono;
using namespace chrono::vehicle;

static std::ofstream csv;

struct Case {
    std::string rig;
    bool pushrod;
    std::string tire;
    std::string driver;  // empty: interactive
    double ride_height;  // > -2: overrides the file
    double end;
};

static void V(const ChVector3d& v) { csv << ',' << v.x() << ',' << v.y() << ',' << v.z(); }

int main(int argc, char** argv) {
    if (argc < 3)
        throw std::runtime_error("usage: rig CSV DATA_ROOT");
    csv.open(argv[1]);
    csv << std::setprecision(17);
    SetChronoDataPath(std::string(argv[2]) + "/");
    SetVehicleDataPath(std::string(argv[2]) + "/vehicle/");
    const std::vector<Case> cases = {
        {"hmmwv/suspensionTest/HMMWV_ST_front.json", false, "hmmwv/tire/HMMWV_TMeasyTire.json",
         "hmmwv/suspensionTest/ST_inputs.dat", -3, 1.6},
        {"hmmwv/suspensionTest/HMMWV_ST_front.json", true, "hmmwv/tire/HMMWV_TMeasyTire.json",
         "hmmwv/suspensionTest/ST_inputs.dat", -3, 1.6},
        {"mtv/suspensionTest/MTV_ST_rear.json", false, "mtv/tire/FMTV_TMeasyTire.json",
         "mtv/suspensionTest/ST_inputs.dat", -3, 1.6},
        {"generic/suspensionTest/STR_example.json", true, "generic/tire/FialaTire.json", "", -3, 0.8},
        {"uaz/suspensionTest/UAZ_ST_front.json", false, "uaz/tire/UAZBUS_TMeasyTireFront.json",
         "uaz/suspensionTest/ST_inputs.dat", -1, 1.3}};
    const double step = 1e-3;
    for (size_t c = 0; c < cases.size(); c++) {
        const auto& k = cases[c];
        std::shared_ptr<ChSuspensionTestRig> rig;
        if (k.pushrod)
            rig = std::make_shared<ChSuspensionTestRigPushrod>(GetVehicleDataFile(k.rig));
        else
            rig = std::make_shared<ChSuspensionTestRigPlatform>(GetVehicleDataFile(k.rig));
        if (k.ride_height > -2)
            rig->SetInitialRideHeight(k.ride_height);
        for (auto ia : rig->m_axle_index) {
            for (auto& wheel : rig->GetVehicle().GetAxle(ia)->GetWheels()) {
                if (!wheel->GetTire())
                    rig->GetVehicle().InitializeTire(ReadTireJSON(GetVehicleDataFile(k.tire)), wheel,
                                                     VisualizationType::NONE);
            }
        }
        std::shared_ptr<ChSuspensionTestRigInteractiveDriver> keys;
        if (k.driver.empty()) {
            keys = std::make_shared<ChSuspensionTestRigInteractiveDriver>();
            keys->SetSteeringDelta(1.0 / 50);
            keys->SetDisplacementDelta(1.0 / 250);
            rig->SetDriver(keys);
        } else {
            rig->SetDriver(std::make_shared<ChSuspensionTestRigDataDriver>(GetVehicleDataFile(k.driver)));
        }
        rig->Initialize();
        auto& driver = *rig->m_driver;
        const int n = rig->m_naxles;
        auto susp = [&](int ia) { return rig->GetVehicle().GetAxle(rig->m_axle_index[ia])->m_suspension; };
        auto post = [&](int ia, int side) -> ChVector3d {
            if (auto p = std::dynamic_pointer_cast<ChSuspensionTestRigPlatform>(rig))
                return side == 0 ? p->m_post_L[ia]->GetPos() : p->m_post_R[ia]->GetPos();
            auto r = std::dynamic_pointer_cast<ChSuspensionTestRigPushrod>(rig);
            return side == 0 ? r->m_rod_L[ia]->GetPos() : r->m_rod_R[ia]->GetPos();
        };
        auto actuator = [&](int ia, int side) {
            if (auto p = std::dynamic_pointer_cast<ChSuspensionTestRigPlatform>(rig))
                return side == 0 ? p->m_linact_L[ia] : p->m_linact_R[ia];
            auto r = std::dynamic_pointer_cast<ChSuspensionTestRigPushrod>(rig);
            return side == 0 ? r->m_linact_L[ia] : r->m_linact_R[ia];
        };
        csv << 0 << ',' << c << ',' << int(k.pushrod) << ',' << n << ',' << driver.m_delay << ','
            << rig->m_displ_limit << ',' << rig->m_ride_height;
        for (int ia = 0; ia < n; ia++) {
            csv << ',' << rig->m_displ_offset[ia] << ','
                << rig->GetVehicle().GetAxle(rig->m_axle_index[ia])->m_wheels[0]->GetTire()->GetRadius();
            V(susp(ia)->GetSpindlePos(LEFT));
            V(susp(ia)->GetSpindlePos(RIGHT));
            V(post(ia, 0));
            V(post(ia, 1));
            csv << ',' << rig->GetRideHeight(ia);
        }
        csv << '\n';
        const int steps = int(std::lround(k.end / step));
        for (int s = 0; s < steps; s++) {
            const double time = rig->GetVehicle().GetChTime();
            if (keys) {
                // A key script: steer and move the posts of the active axle after the delay.
                if (s % 7 == 0)
                    keys->IncrementSteering();
                if (s % 3 == 0)
                    keys->IncrementLeft();
                if (s % 5 == 0)
                    keys->DecrementRight();
            }
            const bool row = time < 0.02 || (time > 0.49 && time < 0.52) || s % 25 == 0;
            if (row) {
                csv << 1 << ',' << c << ',' << s << ',' << time << ',' << driver.GetSteering();
                for (int ia = 0; ia < n; ia++)
                    csv << ',' << driver.GetDisplacementLeft()[ia] << ',' << driver.GetDisplacementRight()[ia]
                        << ',' << driver.GetDisplacementSpeedLeft()[ia] << ','
                        << driver.GetDisplacementSpeedRight()[ia];
                for (int ia = 0; ia < n; ia++)
                    csv << ',' << susp(ia)->GetSpindlePos(LEFT).z() << ',' << susp(ia)->GetSpindlePos(RIGHT).z()
                        << ',' << post(ia, 0).z() << ',' << post(ia, 1).z();
            }
            rig->Advance(step);
            if (!row)
                continue;
            csv << ',' << rig->m_steering_input;
            for (int ia = 0; ia < n; ia++)
                csv << ',' << rig->m_left_inputs[ia] << ',' << rig->m_right_inputs[ia];
            for (int ia = 0; ia < n; ia++) {
                csv << ',' << rig->GetActuatorDisp(ia, LEFT) << ',' << rig->GetActuatorDisp(ia, RIGHT) << ','
                    << -actuator(ia, 0)->GetMotionFunction()->GetDer(0) << ','
                    << -actuator(ia, 1)->GetMotionFunction()->GetDer(0) << ','
                    << susp(ia)->GetSpindlePos(LEFT).z() << ',' << susp(ia)->GetSpindlePos(RIGHT).z() << ','
                    << rig->GetWheelTravel(ia, LEFT) << ',' << rig->GetWheelTravel(ia, RIGHT);
                const double zl = k.pushrod ? susp(ia)->GetSpindlePos(LEFT).z() : post(ia, 0).z();
                const double zr = k.pushrod ? susp(ia)->GetSpindlePos(RIGHT).z() : post(ia, 1).z();
                csv << ',' << zl << ',' << zr << ',' << rig->GetRideHeight(ia) << ','
                    << rig->GetVehicle().GetAxle(rig->m_axle_index[ia])->m_wheels[0]->GetTire()->GetRadius() << ','
                    << rig->m_terrain->GetHeight(susp(ia)->GetSpindlePos(LEFT)) << ','
                    << rig->m_terrain->GetHeight(susp(ia)->GetSpindlePos(RIGHT));
            }
            csv << '\n';
        }
    }
}
CPP
mkdir -p "$out/chrono_vehicle"
sed '/^@CHRONO_/d' "$root/src/chrono_vehicle/ChConfigVehicle.h.in" > "$out/chrono_vehicle/ChConfigVehicle.h"
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -fno-access-control $abi -ffunction-sections -fdata-sections \
    -I"$root/src" -I"$here" -I"$root/src/chrono/collision/bullet" -I"$build" -I"$out" -isystem "$eigen" "$out/rig.cpp" \
    -Wl,--gc-sections -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o "$out/rig"
"$out/rig" "$out/cpp.csv" "$repo/data" > "$out/log.txt"

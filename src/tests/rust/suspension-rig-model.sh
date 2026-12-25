#!/usr/bin/env bash
# Usage: bash suspension-rig-model.sh BUILD OUT (shared Chrono_core and Chrono_vehicle)
# Build the real ChSuspensionTestRigPushrod and ChSuspensionTestRigPlatform from
# data/vehicle/hmmwv/suspensionTest/HMMWV_ST_front.json with the TMeasy tires of demo_VEH_SuspensionTestRig, and advance
# them in steps of 1 ms with the data driver rust/tests/suspension_rig_dynamics.dat (steering and both sides). The vehicle
# system uses the sparse QR solver and the linearized implicit Euler stepper. ChSuspensionTestRig.cpp is compiled into the
# program, so that case 3 can derive from its TestRigTerrain. Private members are read with -fno-access-control.
# Cases:
#   0 pushrod without a ride height, 200 steps
#   1 platform without a ride height, 200 steps
#   2 platform with the ride height 0.5 m of the file, 600 steps (the rig moves for 0.5 s before the driver acts)
#   3 platform with the displacement limit -0.15 m and a terrain whose GetPoint lies on the post, 200 steps: the documented
#     rig with the limit 0.15 m (a positive input moves the post up, the tires stand on the posts)
# The compiled TestRigTerrain does not override ChTerrain::GetPoint, so in cases 0 to 2 the tires find the plane z = 0.
# Headerless cpp.csv, one record per line, the kind first:
#   0, case, delay, displacement offset, number of suspension force items, then for left and right the spindle position xyz
#      and the post position xyz (zero for the pushrod) after Initialize.
#   1, case, step (every step, every 20th in case 2), time before the step, steering passed to the vehicle, GetRideHeight,
#      then for left and right: GetActuatorDisp, GetActuatorForce, post height and vertical speed (zero for the
#      pushrod), spindle position xyz, rotation wxyz, linear velocity xyz, GetWheelTravel, the forces of
#      ReportSuspensionForce (spring then shock), and the force of the tire accumulator of the step in world axes.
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
cat > "$out/dyn.cpp" <<'CPP'
#include <fstream>
#include <iomanip>
#include <memory>
#include <stdexcept>
#include <string>
#include "chrono/core/ChDataPath.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono_vehicle/wheeled_vehicle/test_rig/ChSuspensionTestRig.cpp"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/wheeled_vehicle/test_rig/ChSuspensionTestRigDataDriver.h"

using namespace chrono;
using namespace chrono::vehicle;

// The terrain of the rig with the contact point on the post.
class PostTerrain : public TestRigTerrain {
  public:
    using TestRigTerrain::TestRigTerrain;
    virtual ChVector3d GetPoint(const ChVector3d& loc) const override {
        return ChVector3d(loc.x(), loc.y(), GetHeight(loc));
    }
};

static std::ofstream csv;
static void V(const ChVector3d& v) { csv << ',' << v.x() << ',' << v.y() << ',' << v.z(); }
static void Q(const ChQuaternion<>& q) { csv << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3(); }

int main(int argc, char** argv) {
    if (argc < 4)
        throw std::runtime_error("usage: dyn CSV DATA_ROOT DRIVER");
    csv.open(argv[1]);
    csv << std::setprecision(17);
    SetChronoDataPath(std::string(argv[2]) + "/");
    SetVehicleDataPath(std::string(argv[2]) + "/vehicle/");
    const std::string file = GetVehicleDataFile("hmmwv/suspensionTest/HMMWV_ST_front.json");
    for (int c = 0; c < 4; c++) {
        std::shared_ptr<ChSuspensionTestRig> rig;
        ChSuspensionTestRigPlatform* platform = nullptr;
        if (c == 0) {
            rig = std::make_shared<ChSuspensionTestRigPushrod>(file);
        } else {
            auto p = std::make_shared<ChSuspensionTestRigPlatform>(file);
            platform = p.get();
            rig = p;
        }
        if (c != 2)
            rig->SetInitialRideHeight(-1);
        if (c == 3)
            rig->SetDisplacementLimit(-0.15);
        for (auto& wheel : rig->GetVehicle().GetAxle(0)->GetWheels())
            rig->GetVehicle().InitializeTire(ReadTireJSON(GetVehicleDataFile("hmmwv/tire/HMMWV_TMeasyTire.json")), wheel,
                                             VisualizationType::NONE);
        rig->SetDriver(std::make_shared<ChSuspensionTestRigDataDriver>(argv[3]));
        rig->Initialize();
        if (c == 3)
            rig->m_terrain.reset(new PostTerrain(1, {rig->GetSpindlePos(0, LEFT).x()}));
        auto sys = rig->GetVehicle().GetSystem();
        sys->SetSolver(std::make_shared<ChSolverSparseQR>());
        sys->SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
        auto susp = rig->GetVehicle().GetAxle(0)->m_suspension;
        auto post = [&](int side) { return side == 0 ? platform->m_post_L[0] : platform->m_post_R[0]; };
        csv << 0 << ',' << c << ',' << rig->m_driver->m_delay << ',' << rig->m_displ_offset[0] << ','
            << susp->ReportSuspensionForce(LEFT).size();
        for (int side = 0; side < 2; side++) {
            V(susp->GetSpindle(side == 0 ? LEFT : RIGHT)->GetPos());
            V(platform ? post(side)->GetPos() : VNULL);
        }
        csv << '\n';
        const int steps = c == 2 ? 600 : 200;
        for (int s = 0; s < steps; s++) {
            const double time = rig->GetVehicle().GetChTime();
            rig->Advance(1e-3);
            if (c == 2 && s % 20 != 19)
                continue;
            csv << 1 << ',' << c << ',' << s << ',' << time << ',' << rig->m_steering_input << ',' << rig->GetRideHeight(0);
            for (int side = 0; side < 2; side++) {
                const auto vs = side == 0 ? LEFT : RIGHT;
                auto b = susp->GetSpindle(vs);
                csv << ',' << rig->GetActuatorDisp(0, vs) << ',' << rig->GetActuatorForce(0, vs);
                csv << ',' << (platform ? post(side)->GetPos().z() : 0) << ',' << (platform ? post(side)->GetPosDt().z() : 0);
                V(b->GetPos());
                Q(b->GetRot());
                V(b->GetPosDt());
                csv << ',' << rig->GetWheelTravel(0, vs);
                for (const auto& item : susp->ReportSuspensionForce(vs))
                    csv << ',' << item.force;
                V(b->GetAccumulatedForce(susp->m_spindle[side]->GetTireAccumulatorIndex()));
            }
            csv << '\n';
        }
    }
}
CPP
mkdir -p "$out/chrono_vehicle"
sed '/^@CHRONO_/d' "$root/src/chrono_vehicle/ChConfigVehicle.h.in" > "$out/chrono_vehicle/ChConfigVehicle.h"
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -fno-access-control $abi -ffunction-sections -fdata-sections \
    -I"$root/src" -I"$here" -I"$root/src/chrono/collision/bullet" -I"$build" -I"$out" -isystem "$eigen" "$out/dyn.cpp" \
    -Wl,--gc-sections -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o "$out/dyn"
"$out/dyn" "$out/cpp.csv" "$repo/data" "$repo/rust/tests/suspension_rig_dynamics.dat" > "$out/log.txt"

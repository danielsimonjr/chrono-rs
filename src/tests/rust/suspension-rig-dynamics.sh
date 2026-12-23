#!/usr/bin/env bash
# Usage: bash suspension-rig-dynamics.sh BUILD OUT (shared Chrono_core and Chrono_vehicle)
# Build the real ChSuspensionTestRigPushrod from data/vehicle/hmmwv/suspensionTest/HMMWV_ST_front.json without a ride
# height, with the TMeasy tires of demo_VEH_SuspensionTestRig, and advance it 200 steps of 1 ms with its full dynamics.
# Case 0 reads the data driver rust/tests/suspension_rig_dynamics_fixed.dat (no steering), case 1
# rust/tests/suspension_rig_dynamics.dat (steering). The vehicle system uses the sparse QR solver and the
# linearized implicit Euler stepper of axle-assembly.sh. Members that the rig keeps private are read with
# -fno-access-control.
# Headerless cpp.csv, one record per line, the kind first:
#   0, case, spindle mass, spindle inertia xx yy zz, number of suspension force items, then for left and right the spindle
#      position xyz and rotation wxyz at the start.
#   1, case, step, time before the step, steering passed to the vehicle, then for left and right: GetActuatorDisp,
#      GetActuatorForce, spindle position xyz, spindle rotation wxyz, spindle linear velocity xyz, GetWheelTravel, the
#      Z component of the spindle Y axis (the sine of the camber of the left wheel; minus it on the right), each
#      force of ReportSuspensionForce (spring then shock), and the tire load of the step on the spindle: the force of
#      the tire accumulator in world axes (at the spindle origin) and its torque in spindle axes.
# The rig has no terrain under the tires as documented (CalcTerrainHeight is -1000), but TestRigTerrain does not
# override ChTerrain::GetPoint, so the single-point disc collision (ChTire.cpp:216, :241) finds the plane z = 0
# and the TMeasy tires push the spindles up with about 3.3e5 N from step 1 on; GetActuatorForce holds that load.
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
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/utils/ChVehicleUtilsJSON.h"
#include "chrono_vehicle/wheeled_vehicle/test_rig/ChSuspensionTestRig.h"
#include "chrono_vehicle/wheeled_vehicle/test_rig/ChSuspensionTestRigDataDriver.h"

using namespace chrono;
using namespace chrono::vehicle;

static std::ofstream csv;
static void V(const ChVector3d& v) { csv << ',' << v.x() << ',' << v.y() << ',' << v.z(); }
static void Q(const ChQuaternion<>& q) { csv << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3(); }

int main(int argc, char** argv) {
    if (argc < 5)
        throw std::runtime_error("usage: dyn CSV DATA_ROOT DRIVER0 DRIVER1");
    csv.open(argv[1]);
    csv << std::setprecision(17);
    SetChronoDataPath(std::string(argv[2]) + "/");
    SetVehicleDataPath(std::string(argv[2]) + "/vehicle/");
    for (int c = 0; c < 2; c++) {
    auto rig = std::make_shared<ChSuspensionTestRigPushrod>(GetVehicleDataFile("hmmwv/suspensionTest/HMMWV_ST_front.json"));
    rig->SetInitialRideHeight(-1);
    for (auto& wheel : rig->GetVehicle().GetAxle(0)->GetWheels())
        rig->GetVehicle().InitializeTire(ReadTireJSON(GetVehicleDataFile("hmmwv/tire/HMMWV_TMeasyTire.json")), wheel,
                                         VisualizationType::NONE);
    rig->SetDriver(std::make_shared<ChSuspensionTestRigDataDriver>(argv[3 + c]));
    rig->Initialize();
    auto sys = rig->GetVehicle().GetSystem();
    sys->SetSolver(std::make_shared<ChSolverSparseQR>());
    sys->SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
    auto susp = rig->GetVehicle().GetAxle(0)->m_suspension;
    auto spindle = [&](int side) { return susp->GetSpindle(side == 0 ? LEFT : RIGHT); };
    csv << 0 << ',' << c << ',' << spindle(0)->GetMass();
    V(spindle(0)->GetInertiaXX());
    csv << ',' << susp->ReportSuspensionForce(LEFT).size();
    for (int side = 0; side < 2; side++) {
        V(spindle(side)->GetPos());
        Q(spindle(side)->GetRot());
    }
    csv << '\n';
    for (int s = 0; s < 200; s++) {
        const double time = rig->GetVehicle().GetChTime();
        rig->Advance(1e-3);
        csv << 1 << ',' << c << ',' << s << ',' << time << ',' << rig->m_steering_input;
        for (int side = 0; side < 2; side++) {
            const auto vs = side == 0 ? LEFT : RIGHT;
            auto b = spindle(side);
            csv << ',' << rig->GetActuatorDisp(0, vs) << ',' << rig->GetActuatorForce(0, vs);
            V(b->GetPos());
            Q(b->GetRot());
            V(b->GetPosDt());
            csv << ',' << rig->GetWheelTravel(0, vs) << ',' << b->GetRot().GetAxisY().z();
            for (const auto& item : susp->ReportSuspensionForce(vs))
                csv << ',' << item.force;
            const auto tire = susp->m_spindle[side]->GetTireAccumulatorIndex();
            V(b->GetAccumulatedForce(tire));
            V(b->GetAccumulatedTorque(tire));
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
"$out/dyn" "$out/cpp.csv" "$repo/data" "$repo/rust/tests/suspension_rig_dynamics_fixed.dat" \
    "$repo/rust/tests/suspension_rig_dynamics.dat" > "$out/log.txt"

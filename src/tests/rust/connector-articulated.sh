#!/usr/bin/env bash
# Usage: bash connector-articulated.sh BUILD OUT (shared Chrono_core and Chrono_vehicle)
# ChassisConnectorArticulated (ACV_Connector.json) between the front and rear chassis of data/vehicle/articulated_chassis,
# whose reference frame starts at (3, 4, -1) m, turned by 0.73 rad about Z and then by -0.28 rad about Y. Steps of 1 ms for
# 1 s with gravity (0, 0, -9.81), ChSolverBB with 1000 iterations and tolerance 0, ChTimestepperEulerImplicitLinearized.
# The steering input is 0.9 sin(4 t)^3 at the time t of the start of each step.
#   variant 0: the front chassis is fixed and the rear chassis hangs on the motor.
#   variant 1: both are free, and the front chassis starts at 5 m/s with the angular velocity (0.2, -0.3, 0.5) rad/s in its
#     axes; as compiled the rear chassis starts at rest (ChChassis.cpp:294-330), so the first row is step 1.
# OUT/connector-articulated.csv, headerless, 17 significant digits:
#   the first row: GetMaxSteeringAngle in rad;
#   then every 50 steps: variant, step, steering input of the last step, angle of the motor in rad, and for the front and the
#   rear body the position, rotation (e0 e1 e2 e3), velocity and angular velocity in world axes.
set -euo pipefail
build=$(realpath "${1:?Provide the shared Chrono build directory with Chrono_vehicle}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
here=$(cd "$(dirname "$0")" && pwd)
repo=$(cd "$here/../../.." && pwd)
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/connector-articulated.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/main.cpp" <<'CPP'
#include <cmath>
#include <cstdio>
#include <string>
#include "chrono/solver/ChIterativeSolverVI.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/chassis/ChassisConnectorArticulated.h"
#include "chrono_vehicle/chassis/RigidChassis.h"
#include "chrono_vehicle/wheeled_vehicle/vehicle/WheeledVehicle.h"

using namespace chrono;
using namespace chrono::vehicle;

struct Connector : public ChassisConnectorArticulated {
    using ChassisConnectorArticulated::ChassisConnectorArticulated;
    double Limit() const { return GetMaxSteeringAngle(); }
    double Angle() const { return m_motor->GetMotorAngle(); }
};

static void Print(const ChBody& b) {
    const auto p = b.GetPos(), v = b.GetPosDt(), w = b.GetAngVelParent();
    const auto q = b.GetRot();
    std::printf(",%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g", p.x(), p.y(), p.z(), q.e0(),
                q.e1(), q.e2(), q.e3(), v.x(), v.y(), v.z(), w.x(), w.y(), w.z());
}

static std::string File(const std::string& name) {
    return GetVehicleDataFile("articulated_chassis/ACV_" + name + ".json");
}

static void Run(int variant) {
    WheeledVehicle vehicle(File("Vehicle"), ChContactMethod::NSC);
    auto sys = vehicle.GetSystem();
    sys->SetGravitationalAcceleration(ChVector3d(0, 0, -9.81));
    sys->SetSolverType(ChSolver::Type::BARZILAIBORWEIN);
    auto solver = sys->GetSolver()->AsIterative();
    solver->SetMaxIterations(1000);
    solver->SetTolerance(0);
    auto front = chrono_types::make_shared<RigidChassis>(File("FrontChassis"));
    auto rear = chrono_types::make_shared<RigidChassisRear>(File("RearChassis"));
    Connector connector(File("Connector"));
    auto rot = QuatFromAngleZ(0.73) * QuatFromAngleY(-0.28);
    front->Initialize(&vehicle, ChCoordsys<>(ChVector3d(3, 4, -1), rot), variant == 0 ? 0 : 5, 0);
    front->GetBody()->SetFixed(variant == 0);
    if (variant == 1)
        front->GetBody()->SetAngVelLocal(ChVector3d(0.2, -0.3, 0.5));
    rear->Initialize(front, 0);
    connector.Initialize(front, rear);
    if (variant == 0)
        std::printf("%.17g\n", connector.Limit());
    for (int i = 0; i <= 1000; i++) {
        DriverInputs in = {0, 0, 0, 0};
        double t = 1e-3 * (i - 1);
        in.m_steering = i ? 0.9 * std::pow(std::sin(4 * t), 3) : 0;
        if (i) {
            connector.Synchronize(t, in);
            sys->DoStepDynamics(1e-3);
        }
        if (i == 1 || i % 50 == 0) {
            std::printf("%d,%d,%.17g,%.17g", variant, i, in.m_steering, connector.Angle());
            Print(*front->GetBody());
            Print(*rear->GetBody());
            std::printf("\n");
        }
    }
}

int main(int argc, char** argv) {
    SetVehicleDataPath(std::string(argv[1]) + "/data/vehicle/");
    Run(0);
    Run(1);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O1 -DNDEBUG -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" \
    -isystem "$eigen" "$tmp/main.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o "$tmp/connector"
"$tmp/connector" "$repo" | grep -v '^Loaded' > "$out/connector-articulated.csv"

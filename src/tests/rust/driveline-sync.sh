#!/usr/bin/env bash
# Usage: bash driveline-sync.sh BUILD OUT
# The run-time interface of the chrono_vehicle shaft drivelines on the bench of driveline-initial.sh (one to four generic
# RigidSuspension axles on a fixed chassis, wheels starting at left 3 + 2 i and right 5 + i rad/s on axle i, sparse QR
# solver, linearized implicit Euler, steps of 1 ms). Variants: 0 HMMWV_Driveline2WD.json, 1 HMMWV_Driveline4WD.json,
# 2 mrole_Driveline6WD, 3 mrole_Driveline8WD. Each variant takes 400 steps. Before each step Synchronize applies the
# driveshaft torque 300 N·m (steps 0-99), -200 N·m (100-199) and 400 N·m (200-399). Before step 100 the differential of
# the first driven axle and central differential 0 lock (LockAxleDifferential(0, true), LockCentralDifferential(0, true));
# before step 200 they release and LockAxleDifferential(-1, true) locks every axle; before step 300 Disconnect.
# Output OUT/driveline-sync.csv:
#   variant, GetTemplateName (first row of a variant), then every 20 steps
#   variant, step, GetNumDrivenAxles, GetOutputDriveshaftSpeed [rad/s], then per driven axle the left and right axle
#   speeds [rad/s] and GetSpindleTorque(axle, LEFT) and (axle, RIGHT) [N·m].
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono build directory with Chrono_vehicle}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/driveline-sync.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <string>
#include <vector>
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono_vehicle/ChChassis.h"
#include "chrono_vehicle/ChVehicle.h"
#include "chrono_vehicle/utils/ChVehicleUtilsJSON.h"
#include "chrono_vehicle/wheeled_vehicle/ChAxle.h"
#include "chrono_vehicle/wheeled_vehicle/driveline/ChShaftsDriveline2WD.h"
#include "chrono_vehicle/wheeled_vehicle/driveline/ChShaftsDriveline4WD.h"
#include "chrono_models/vehicle/mrole/driveline/mrole_Driveline6WD.h"
#include "chrono_models/vehicle/mrole/driveline/mrole_Driveline8WD.h"

using namespace chrono;
using namespace chrono::vehicle;

struct Bench : public ChVehicle {
    Bench(ChSystem* system) : ChVehicle("bench", system) {}
    std::string GetTemplateName() const override { return "Bench"; }
    void InitializeInertiaProperties() override {}
    void UpdateInertiaProperties() override {}
};

int main(int argc, char** argv) {
    std::ofstream csv(argv[1]);
    csv << std::setprecision(17);
    const std::string data = argv[2];
    for (int variant = 0; variant < 4; variant++) {
        auto& sys = *new ChSystemNSC;
        sys.SetGravitationalAcceleration(ChVector3d(0, 0, 0));
        sys.SetSolver(std::make_shared<ChSolverSparseQR>());
        sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
        auto& bench = *new Bench(&sys);
        auto chassis = ReadChassisJSON(data + "generic/chassis/Chassis.json");
        new std::shared_ptr<ChChassis>(chassis);
        chassis->Initialize(&bench, ChCoordsys<>(ChVector3d(0, 0, 0.5), QUNIT), 0.0);
        chassis->SetFixed(true);
        std::shared_ptr<ChDrivelineWV> line;
        switch (variant) {
            case 0: line = ReadDrivelineWVJSON(data + "hmmwv/driveline/HMMWV_Driveline2WD.json"); break;
            case 1: line = ReadDrivelineWVJSON(data + "hmmwv/driveline/HMMWV_Driveline4WD.json"); break;
            case 2: line = std::make_shared<mrole::mrole_Driveline6WD>("6WD"); break;
            default: line = std::make_shared<mrole::mrole_Driveline8WD>("8WD"); break;
        }
        new std::shared_ptr<ChDrivelineWV>(line);
        const int n = variant + 1;
        ChAxleList axles;
        std::vector<int> driven;
        for (int i = 0; i < n; i++) {
            auto axle = std::make_shared<ChAxle>();
            axle->m_suspension = ReadSuspensionJSON(data + "generic/suspension/RigidSuspension.json");
            axle->m_suspension->Initialize(chassis, nullptr, nullptr, ChVector3d(1.5 - 1.2 * i, 0, 0), 3.0 + 2 * i, 5.0 + i);
            axles.push_back(axle);
            driven.push_back(i);
        }
        line->Initialize(chassis, axles, driven);
        csv << variant << ',' << line->GetTemplateName() << '\n';
        DriverInputs inputs = {0, 0, 0, 0};
        for (int step = 0; step < 400; step++) {
            if (step == 100) {
                line->LockAxleDifferential(0, true);
                if (n > 1) line->LockCentralDifferential(0, true);
            }
            if (step == 200) {
                line->LockAxleDifferential(0, false);
                if (n > 1) line->LockCentralDifferential(0, false);
                line->LockAxleDifferential(-1, true);
            }
            if (step == 300) line->Disconnect();
            const double torque = step < 100 ? 300 : step < 200 ? -200 : 400;
            line->Synchronize(sys.GetChTime(), inputs, torque);
            sys.DoStepDynamics(1e-3);
            if ((step + 1) % 20) continue;
            csv << variant << ',' << step + 1 << ',' << line->GetNumDrivenAxles() << ',' << line->GetOutputDriveshaftSpeed();
            for (int i = 0; i < n; i++) {
                for (auto side : {LEFT, RIGHT}) csv << ',' << axles[i]->m_suspension->GetAxleSpeed(side);
                for (auto side : {LEFT, RIGHT}) csv << ',' << line->GetSpindleTorque(i, side);
            }
            csv << '\n';
        }
    }
}
CPP
models="$root/src/chrono_models/vehicle/mrole/driveline"
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -fno-access-control -DCH_API_COMPILE_MODELS \
    -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" -isystem "$eigen" \
    "$tmp/reference.cpp" "$root/src/chrono_vehicle/ChVehicle.cpp" "$models/mrole_Driveline6WD.cpp" "$models/mrole_Driveline8WD.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o "$tmp/reference"
"$tmp/reference" "$out/driveline-sync.csv" "$root/data/vehicle/"
